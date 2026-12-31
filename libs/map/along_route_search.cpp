#include "map/along_route_search.hpp"

#include "map/routing_manager.hpp"
#include "map/routing_mark.hpp"
#include "map/search_api.hpp"

#include "search/search_params.hpp"

#include "routing/checkpoints.hpp"
#include "routing/route.hpp"
#include "routing/router_delegate.hpp"
#include "routing/routing_callbacks.hpp"
#include "routing/routing_options.hpp"

#include "indexer/classificator.hpp"
#include "indexer/ftypes_matcher.hpp"

#include "platform/localization.hpp"

#include "geometry/mercator.hpp"

#include "base/logging.hpp"
#include "base/scope_guard.hpp"
#include "base/stl_helpers.hpp"
#include "base/thread_pool_delayed.hpp"
#include "base/timer.hpp"

#include <algorithm>
#include <future>
#include <numeric>
#include <utility>

namespace sar = search::along_route;

namespace
{
// A dual carriageway's two directions are usually 10-40 m apart. Checkpoints are moved this far
// towards the driving side, so that the router snaps them to the carriageway of the route, not to
// the other one.
double constexpr kCheckpointShiftM = 4.0;

sar::RoadClass GetRoadClass(routing::RouteSegment const & segment, ftypes::HighwayClass highwayClass)
{
  auto const roadTypes = segment.GetRoadTypes();
  if (roadTypes.Has(routing::RoutingOptions::Ferry) || highwayClass == ftypes::HighwayClass::Transported)
    return sar::RoadClass::Ferry;
  if (roadTypes.Has(routing::RoutingOptions::Motorway) || highwayClass == ftypes::HighwayClass::Motorway)
    return sar::RoadClass::Motorway;
  if (highwayClass == ftypes::HighwayClass::Trunk)
    return sar::RoadClass::Trunk;
  return sar::RoadClass::Other;
}

m2::PointD ShiftToDrivingSide(m2::PointD const & pt, m2::PointD const & direction, bool leftHandTraffic)
{
  double const len = direction.Length();
  if (len <= 0.0)
    return pt;
  // The right-hand normal of the direction; Mercator y grows northwards.
  m2::PointD normal(direction.y / len, -direction.x / len);
  if (leftHandTraffic)
    normal = -normal;
  return pt + normal * mercator::MetersToMercator(kCheckpointShiftM);
}

std::optional<double> RouteTimeS(routing::IRouter & router, std::vector<m2::PointD> points,
                                 m2::PointD const & startDirection, uint32_t timeoutS,
                                 AlongRouteCancellable & cancellable)
{
  routing::RouterDelegate delegate;
  delegate.SetTimeout(timeoutS);
  cancellable.SetRouterDelegate(&delegate);
  SCOPE_GUARD(unset, [&cancellable] { cancellable.SetRouterDelegate(nullptr); });
  if (cancellable.IsCancelled())
    return {};

  routing::RoutesResult result;
  auto const code = router.CalculateRoute(routing::Checkpoints(std::move(points)), startDirection, false /* adjust */,
                                          false /* needAlternatives */, delegate, result);
  if (code != routing::RouterResultCode::NoError || !result.IsValid())
    return {};
  return result.GetActive().GetTotalTimeSec();
}
}  // namespace

std::shared_ptr<sar::RouteSnapshot> MakeAlongRouteSnapshot(routing::RouteBase const & route, double fromDistM)
{
  auto snapshot = std::make_shared<sar::RouteSnapshot>();
  auto const & segments = route.GetRouteSegments();
  if (segments.empty())
    return snapshot;

  auto & points = snapshot->m_points;
  points.reserve(segments.size() + 1);
  route.ForEachPoint([&](geometry::PointWithAltitude const & p)
  {
    sar::RoutePoint rp;
    rp.m_point = p.GetPoint();
    points.push_back(rp);
  });
  CHECK_EQUAL(points.size(), segments.size() + 1, ());

  // Road names, and so the highway class, are kept on the first segment of each road only.
  auto highwayClass = ftypes::HighwayClass::Undefined;
  for (size_t i = 0; i < segments.size(); ++i)
  {
    auto const & s = segments[i];
    if (auto const c = s.GetRoadNameInfo().m_highwayClass; c != ftypes::HighwayClass::Undefined)
      highwayClass = c;
    auto & p = points[i + 1];
    p.m_distM = s.GetDistFromBeginningMeters();
    p.m_timeS = s.GetTimeFromBeginningSec();
    p.m_roadClass = GetRoadClass(s, highwayClass);
    // Keep distances and times non-decreasing for binary searches.
    p.m_distM = std::max(p.m_distM, points[i].m_distM);
    p.m_timeS = std::max(p.m_timeS, points[i].m_timeS);
  }
  snapshot->m_fromDistM = std::clamp(fromDistM, 0.0, points.back().m_distM);
  return snapshot;
}

size_t RefineAlongRouteDetours(routing::IRouter & router, sar::RouteCorridor const & corridor, double fromDistM,
                               std::vector<sar::Result> & results, sar::Params const & params,
                               AlongRouteRefineParams const & refineParams, AlongRouteCancellable & cancellable)
{
  std::vector<size_t> order(results.size());
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(),
                   [&](size_t a, size_t b) { return results[a].m_score < results[b].m_score; });
  if (order.size() > refineParams.m_topN)
    order.resize(refineParams.m_topN);

  size_t refined = 0;
  for (size_t const idx : order)
  {
    if (cancellable.IsCancelled())
      break;
    auto & r = results[idx];
    auto const leg = sar::GetDetourLeg(corridor, r, fromDistM, refineParams.m_beforeM, refineParams.m_afterM);
    m2::PointD const from = ShiftToDrivingSide(leg.m_from, leg.m_fromDirection, r.m_leftHandTraffic);
    m2::PointD const to = ShiftToDrivingSide(
        leg.m_to, corridor.GetDirectionAtDist(r.m_distAlongM + refineParams.m_afterM), r.m_leftHandTraffic);

    base::Timer timer;
    auto const direct = RouteTimeS(router, {from, to}, leg.m_fromDirection, refineParams.m_routeTimeoutS, cancellable);
    auto const via = direct ? RouteTimeS(router, {from, r.m_point, to}, leg.m_fromDirection,
                                         refineParams.m_routeTimeoutS, cancellable)
                            : std::nullopt;
    if (!direct || !via)
    {
      LOG(LDEBUG, ("Detour not routed:", r));
      continue;
    }
    // A route from A to B much slower than along the followed route means a checkpoint was
    // snapped to another road: the difference would not be the detour.
    if (*direct > 1.5 * leg.m_routeTimeS + 120.0)
    {
      LOG(LINFO, ("Detour not refined: A to B takes", *direct, "s, along the route", leg.m_routeTimeS, "s", r));
      continue;
    }

    r.m_detourS = std::max(0.0, *via - *direct);
    r.m_detourRefined = true;
    if (r.m_farCarriageway && r.m_detourS < refineParams.m_farCarriagewayMinDetourS)
      r.m_farCarriageway = false;
    ++refined;
    LOG(LDEBUG, ("Refined in", timer.ElapsedMilliseconds(), "ms:", r));
  }

  // Far-carriageway results stay, to be shown greyed out at the bottom.
  base::EraseIf(results, [&params](sar::Result const & r)
  { return r.m_detourRefined && !r.m_farCarriageway && r.m_detourS > params.m_maxDetourS; });
  sar::OrderResults(results, params);
  return refined;
}

// AlongRouteCancellable ---------------------------------------------------------------------------
void AlongRouteCancellable::Cancel()
{
  base::Cancellable::Cancel();
  std::lock_guard lock(m_delegateMutex);
  if (m_delegate)
    m_delegate->Cancel();
}

void AlongRouteCancellable::SetRouterDelegate(routing::RouterDelegate * delegate)
{
  std::lock_guard lock(m_delegateMutex);
  m_delegate = delegate;
}

// AlongRouteDetourRefiner -------------------------------------------------------------------------
struct AlongRouteDetourRefiner::Job
{
  AlongRouteCancellable m_cancellable;
};

AlongRouteDetourRefiner::AlongRouteDetourRefiner(std::chrono::seconds idleTimeout)
  : m_idleTimeout(idleTimeout)
  , m_thread(
        std::make_unique<base::DelayedThreadPool>(1 /* threadsCount */, base::DelayedThreadPool::Exit::SkipPending))
{}

AlongRouteDetourRefiner::~AlongRouteDetourRefiner()
{
  Cancel();
  // The router is made and used on the refiner thread: destroy it there too.
  std::promise<void> dropped;
  auto const pushed = m_thread->Push([this, &dropped]()
  {
    m_router.reset();
    dropped.set_value();
  });
  if (pushed.m_isSuccess)
    dropped.get_future().wait();
  m_thread->ShutdownAndJoin();
}

void AlongRouteDetourRefiner::Refine(RouterFactory factory, int routerKey,
                                     std::shared_ptr<sar::RouteCorridor const> corridor, double fromDistM,
                                     std::vector<sar::Result> results, sar::Params params,
                                     AlongRouteRefineParams refineParams, OnDone onDone)
{
  auto job = std::make_shared<Job>();
  uint64_t generation = 0;
  {
    std::lock_guard lock(m_mutex);
    if (m_currentJob)
      m_currentJob->m_cancellable.Cancel();
    m_currentJob = job;
    generation = ++m_generation;
  }

  m_thread->Push(
      [this, job, generation, factory = std::move(factory), routerKey, corridor = std::move(corridor), fromDistM,
       results = std::move(results), params = std::move(params), refineParams, onDone = std::move(onDone)]() mutable
  {
    size_t refined = 0;
    if (!job->m_cancellable.IsCancelled() && corridor)
    {
      base::Timer timer;
      if (!m_router || m_routerKey != routerKey)
      {
        m_router.reset();
        m_router = factory ? factory() : nullptr;
        m_routerKey = routerKey;
        LOG(LINFO, ("Detour router created in", timer.ElapsedMilliseconds(), "ms"));
      }

      if (m_router)
      {
        refined =
            RefineAlongRouteDetours(*m_router, *corridor, fromDistM, results, params, refineParams, job->m_cancellable);
        // Don't keep mwm handles: maps may be updated or deleted while the router is idle.
        m_router->ClearState();
      }
      LOG(LINFO, ("Refined", refined, "detours in", timer.ElapsedMilliseconds(), "ms"));

      // Release the router's graph caches when no request comes for a while.
      m_thread->PushDelayed(m_idleTimeout, [this, generation]() { DropIfIdle(generation); });
    }

    if (onDone)
      onDone(std::move(results), refined, job->m_cancellable.IsCancelled());
  });
}

void AlongRouteDetourRefiner::Cancel()
{
  std::lock_guard lock(m_mutex);
  if (m_currentJob)
    m_currentJob->m_cancellable.Cancel();
  m_currentJob.reset();
}

void AlongRouteDetourRefiner::DropRouter()
{
  // Not DropIfIdle(): a request which comes before this task runs must not keep the router (the maps may have
  // changed). The thread runs tasks in order: requests which come later make a new router.
  m_thread->Push([this]() { DropNow(); });
}

void AlongRouteDetourRefiner::DropIfIdle(uint64_t generation)
{
  {
    std::lock_guard lock(m_mutex);
    // A newer request has come: it uses the router, and drops it later itself.
    if (generation != m_generation)
      return;
  }
  if (m_router)
    LOG(LINFO, ("Dropping the idle detour router"));
  DropNow();
}

void AlongRouteDetourRefiner::DropNow()
{
  m_router.reset();
  m_routerKey = -1;
}

// AlongRouteSearch --------------------------------------------------------------------------------
namespace
{
class RoutingManagerRouteSource : public AlongRouteSearch::RouteSource
{
public:
  explicit RoutingManagerRouteSource(RoutingManager & routingManager) : m_routingManager(routingManager) {}

  std::shared_ptr<sar::RouteSnapshot const> GetRouteSnapshot() const override
  {
    return m_routingManager.GetRouteSnapshot();
  }
  AlongRouteSearch::RouterFactory GetDetourRouterFactory() const override
  {
    return m_routingManager.GetDetourRouterFactory();
  }
  int GetRouterKey() const override { return static_cast<int>(m_routingManager.GetCurrentRouterType()); }
  bool IsCarRoute() const override { return m_routingManager.GetCurrentRouterType() == routing::RouterType::Vehicle; }
  bool IsCurrentRoute(uint64_t routeId) const override
  {
    bool current = false;
    m_routingManager.RoutingSession().FollowedRouteCall([&](routing::Route const & route)
    { current = route.GetRouteId() == routeId; });
    return current;
  }
  std::optional<double> GetDistanceAlongRoute() const override
  {
    std::optional<double> dist;
    m_routingManager.RoutingSession().FollowedRouteCall([&](routing::Route const & route)
    { dist = route.GetCurrentDistanceFromBeginMeters(); });
    return dist;
  }
  bool AddStopWhileNavigating(RouteMarkData && mark) override
  {
    return m_routingManager.AddStopWhileNavigating(std::move(mark));
  }

private:
  RoutingManager & m_routingManager;
};

AlongRouteSearch::Status ToStatus(sar::Results::Status status)
{
  switch (status)
  {
  case sar::Results::Status::Ok: return AlongRouteSearch::Status::Ok;
  case sar::Results::Status::TimedOut: return AlongRouteSearch::Status::TimedOut;
  case sar::Results::Status::Cancelled: return AlongRouteSearch::Status::Cancelled;
  }
  UNREACHABLE();
}
}  // namespace

AlongRouteSearch::AlongRouteSearch(SearchAPI & searchAPI, RoutingManager & routingManager, RunOnGuiFn runOnGui)
  : AlongRouteSearch(searchAPI, std::make_unique<RoutingManagerRouteSource>(routingManager), std::move(runOnGui))
{}

AlongRouteSearch::AlongRouteSearch(SearchAPI & searchAPI, std::unique_ptr<RouteSource> routeSource, RunOnGuiFn runOnGui)
  : m_searchAPI(searchAPI)
  , m_routeSource(std::move(routeSource))
  , m_runOnGui(std::move(runOnGui))
  , m_lifetime(std::make_shared<int>(0))
{}

AlongRouteSearch::~AlongRouteSearch()
{
  m_searchAPI.CancelSearch(search::Mode::AlongRoute);
}

uint64_t AlongRouteSearch::Search(Request request)
{
  // Also when there is nothing to search along: the previous request must not go on refining for
  // a listener that was replaced.
  Cancel();
  if (!m_routeSource->IsCarRoute())
    return 0;
  auto snapshot = m_routeSource->GetRouteSnapshot();
  if (!snapshot || snapshot->m_points.size() < 2)
    return 0;

  uint64_t const requestId = ++m_lastRequestId;
  uint64_t const routeId = snapshot->m_routeId;
  m_onUpdate = std::move(request.m_onUpdate);
  m_onlyFinalUpdate = request.m_onlyFinalUpdate;

  auto params = std::make_shared<sar::Params>();
  sar::SetCategory(*params, request.m_category);
  params->m_fromDistM = snapshot->m_fromDistM;
  params->m_aheadM = request.m_aheadM;
  params->m_aheadS = request.m_aheadS;
  params->m_maxDetourS = request.m_maxDetourS;
  params->m_maxResults = request.m_maxResults;

  search::AlongRouteRequest searchRequest;
  searchRequest.m_snapshot = std::move(snapshot);
  searchRequest.m_params = params;
  std::weak_ptr<int> const lifetime = m_lifetime;
  // The search thread may finish after this object is gone: it uses only copies, and no callback
  // of the caller.
  searchRequest.m_onResults = [this, runOnGui = m_runOnGui, lifetime, requestId, routeId, params,
                               refine = request.m_refineDetours](sar::Results const & results)
  {
    // On the search thread.
    runOnGui([this, lifetime, requestId, routeId, params, refine, results]()
    {
      if (!lifetime.expired())
        OnSearchResults(requestId, routeId, results, params, refine);
    });
  };

  m_searchAPI.SearchAlongRoute(std::move(searchRequest));
  return requestId;
}

void AlongRouteSearch::OnSearchResults(uint64_t requestId, uint64_t routeId, sar::Results const & results,
                                       std::shared_ptr<sar::Params const> const & params, bool refineDetours)
{
  if (requestId != m_lastRequestId)
    return;

  Update update;
  update.m_requestId = requestId;
  update.m_routeId = routeId;
  update.m_fromDistM = results.m_fromDistM;
  update.m_status = ToStatus(results.m_status);
  if (!m_routeSource->IsCurrentRoute(routeId))
  {
    update.m_status = Status::RouteChanged;
    Deliver(std::move(update));
    return;
  }
  update.m_results = results.m_items;

  auto factory = m_routeSource->GetDetourRouterFactory();
  bool const refine = update.m_status != Status::Cancelled && refineDetours && factory && !results.m_items.empty() &&
                      results.m_corridor;
  update.m_refining = refine;
  auto const status = update.m_status;
  Deliver(std::move(update));
  // The listener may have called Cancel() or started a newer Search() while handling the update.
  if (!refine || requestId != m_lastRequestId)
    return;

  std::weak_ptr<int> const lifetime = m_lifetime;
  m_refiner.Refine(std::move(factory), m_routeSource->GetRouterKey(), results.m_corridor, results.m_fromDistM,
                   results.m_items, *params, AlongRouteRefineParams(),
                   [this, runOnGui = m_runOnGui, lifetime, requestId, routeId, status, fromDistM = results.m_fromDistM](
                       std::vector<sar::Result> && refined, size_t /* refinedCount */, bool /* cancelled */)
  {
    // On the refiner thread. A cancelled refinement of the current request (maps changed) still
    // ends the request, with the detours refined so far. Older requests are dropped on the GUI
    // thread.
    runOnGui([this, lifetime, requestId, routeId, status, fromDistM, refined = std::move(refined)]() mutable
    {
      if (lifetime.expired() || requestId != m_lastRequestId)
        return;
      Update update;
      update.m_requestId = requestId;
      update.m_routeId = routeId;
      update.m_fromDistM = fromDistM;
      update.m_status = m_routeSource->IsCurrentRoute(routeId) ? status : Status::RouteChanged;
      if (update.m_status != Status::RouteChanged)
        update.m_results = std::move(refined);
      Deliver(std::move(update));
    });
  });
}

void AlongRouteSearch::Deliver(Update && update)
{
  if (update.m_requestId != m_lastRequestId)
    return;
  bool const isFinal = !update.m_refining;
  // Take the listener out first: it may start a new search.
  OnUpdate listener = isFinal ? std::move(m_onUpdate) : m_onUpdate;
  if (isFinal)
    m_onUpdate = nullptr;
  if (listener && (isFinal || !m_onlyFinalUpdate))
    listener(update);
}

void AlongRouteSearch::Cancel()
{
  // Results of older requests are dropped on arrival.
  ++m_lastRequestId;
  m_onUpdate = nullptr;
  m_searchAPI.CancelSearch(search::Mode::AlongRoute);
  m_refiner.Cancel();
}

std::optional<double> AlongRouteSearch::GetDistanceAlongRoute() const
{
  return m_routeSource->GetDistanceAlongRoute();
}

bool AlongRouteSearch::AddStop(sar::Result const & result)
{
  RouteMarkData mark;
  mark.m_title = GetTitle(result);
  mark.m_pointType = RouteMarkType::Intermediate;
  mark.m_position = result.m_point;
  return m_routeSource->AddStopWhileNavigating(std::move(mark));
}

// static
std::string AlongRouteSearch::GetTitle(sar::Result const & result)
{
  if (!result.m_name.empty())
    return result.m_name;
  if (!result.m_brand.empty())
    return result.m_brand;
  if (result.m_type == 0)
    return {};
  return platform::GetLocalizedTypeName(classif().GetReadableObjectName(result.m_type));
}

void AlongRouteSearch::OnMemoryWarning()
{
  m_refiner.DropRouter();
}

void AlongRouteSearch::OnMapsChanged()
{
  m_refiner.Cancel();
  m_refiner.DropRouter();
}

std::string DebugPrint(AlongRouteSearch::Status status)
{
  switch (status)
  {
  case AlongRouteSearch::Status::Ok: return "Ok";
  case AlongRouteSearch::Status::TimedOut: return "TimedOut";
  case AlongRouteSearch::Status::Cancelled: return "Cancelled";
  case AlongRouteSearch::Status::RouteChanged: return "RouteChanged";
  }
  UNREACHABLE();
}
