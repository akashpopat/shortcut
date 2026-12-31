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

#include "indexer/ftypes_matcher.hpp"

#include "geometry/mercator.hpp"

#include "base/cancellable.hpp"
#include "base/logging.hpp"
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
                                 base::Cancellable const & cancellable)
{
  if (cancellable.IsCancelled())
    return {};
  routing::RouterDelegate delegate;
  delegate.SetTimeout(timeoutS);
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
                               AlongRouteRefineParams const & refineParams, base::Cancellable const & cancellable)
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

  sar::OrderResults(results, params);
  return refined;
}

// AlongRouteDetourRefiner -----------------------------------------------------------------------------------
struct AlongRouteDetourRefiner::Job
{
  base::Cancellable m_cancellable;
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
    if (job->m_cancellable.IsCancelled() || !corridor)
      return;

    base::Timer timer;
    if (!m_router || m_routerKey != routerKey)
    {
      m_router.reset();
      m_router = factory ? factory() : nullptr;
      m_routerKey = routerKey;
      LOG(LINFO, ("Detour router created in", timer.ElapsedMilliseconds(), "ms"));
    }

    size_t refined = 0;
    if (m_router)
      refined =
          RefineAlongRouteDetours(*m_router, *corridor, fromDistM, results, params, refineParams, job->m_cancellable);
    LOG(LINFO, ("Refined", refined, "detours in", timer.ElapsedMilliseconds(), "ms"));

    // Release the router's graph caches when no request comes for a while.
    m_thread->PushDelayed(m_idleTimeout, [this, generation]() { DropIfIdle(generation); });

    if (!job->m_cancellable.IsCancelled() && onDone)
      onDone(std::move(results), refined);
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
  uint64_t generation = 0;
  {
    std::lock_guard lock(m_mutex);
    generation = m_generation;
  }
  m_thread->Push([this, generation]() { DropIfIdle(generation); });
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
  m_router.reset();
  m_routerKey = -1;
}

// AlongRouteSearch --------------------------------------------------------------------------------
AlongRouteSearch::AlongRouteSearch(SearchAPI & searchAPI, RoutingManager & routingManager, RunOnGuiFn runOnGui)
  : m_searchAPI(searchAPI)
  , m_routingManager(routingManager)
  , m_runOnGui(std::move(runOnGui))
  , m_lifetime(std::make_shared<int>(0))
{}

AlongRouteSearch::~AlongRouteSearch()
{
  m_searchAPI.CancelSearch(search::Mode::AlongRoute);
}

uint64_t AlongRouteSearch::Search(Request request)
{
  auto snapshot = m_routingManager.GetRouteSnapshot();
  if (!snapshot || snapshot->m_points.size() < 2)
    return 0;

  Cancel();
  uint64_t const requestId = ++m_lastRequestId;
  uint64_t const routeId = snapshot->m_routeId;

  auto params = std::make_shared<sar::Params>();
  sar::GetCategoryTypes(request.m_category, params->m_types, params->m_excludedTypes);
  params->m_fromDistM = snapshot->m_fromDistM;
  params->m_aheadM = request.m_aheadM;
  params->m_aheadS = request.m_aheadS;
  params->m_maxDetourS = request.m_maxDetourS;
  params->m_maxResults = request.m_maxResults;

  search::AlongRouteRequest searchRequest;
  searchRequest.m_snapshot = std::move(snapshot);
  searchRequest.m_params = params;
  std::weak_ptr<int> const lifetime = m_lifetime;
  // The search thread may finish after this object is gone: it uses only copies.
  searchRequest.m_onResults = [this, runOnGui = m_runOnGui, lifetime, requestId, routeId, params,
                               request = std::move(request)](sar::Results const & results)
  {
    // On the search thread.
    runOnGui([this, lifetime, requestId, routeId, params, request, results]()
    {
      if (lifetime.expired())
        return;
      OnSearchResults(requestId, routeId, results, params, request);
    });
  };

  m_searchAPI.SearchAlongRoute(std::move(searchRequest));
  return requestId;
}

void AlongRouteSearch::OnSearchResults(uint64_t requestId, uint64_t routeId, sar::Results const & results,
                                       std::shared_ptr<sar::Params const> const & params, Request const & request)
{
  if (requestId != m_lastRequestId || results.m_status == sar::Results::Status::Cancelled)
    return;

  auto factory = m_routingManager.GetDetourRouterFactory();
  bool const refine = request.m_refineDetours && factory && !results.m_items.empty() && results.m_corridor;

  Update update;
  update.m_requestId = requestId;
  update.m_routeId = routeId;
  update.m_results = results.m_items;
  update.m_status = results.m_status;
  update.m_refining = refine;
  if (request.m_onUpdate)
    request.m_onUpdate(update);

  if (!refine)
    return;

  std::weak_ptr<int> const lifetime = m_lifetime;
  m_refiner.Refine(std::move(factory), static_cast<int>(m_routingManager.GetCurrentRouterType()), results.m_corridor,
                   results.m_fromDistM, results.m_items, *params, AlongRouteRefineParams(),
                   [this, lifetime, requestId, routeId, status = results.m_status, onUpdate = request.m_onUpdate](
                       std::vector<sar::Result> && refined, size_t /* refinedCount */)
  {
    // On the refiner thread.
    m_runOnGui([this, lifetime, requestId, routeId, status, onUpdate, refined = std::move(refined)]()
    {
      if (lifetime.expired() || requestId != m_lastRequestId || !onUpdate)
        return;
      Update update;
      update.m_requestId = requestId;
      update.m_routeId = routeId;
      update.m_results = refined;
      update.m_status = status;
      update.m_refining = false;
      onUpdate(update);
    });
  });
}

void AlongRouteSearch::Cancel()
{
  // Results of older requests are dropped on arrival.
  ++m_lastRequestId;
  m_searchAPI.CancelSearch(search::Mode::AlongRoute);
  m_refiner.Cancel();
}

bool AlongRouteSearch::AddStop(sar::Result const & result)
{
  RouteMarkData mark;
  mark.m_title = !result.m_name.empty() ? result.m_name : result.m_brand;
  mark.m_pointType = RouteMarkType::Intermediate;
  mark.m_position = result.m_point;
  return m_routingManager.AddStopWhileNavigating(std::move(mark));
}

void AlongRouteSearch::OnMemoryWarning()
{
  m_refiner.DropRouter();
}
