#include "testing/testing.hpp"

#include "routing/routing_tests/tools.hpp"

#include "routing/faster_route.hpp"
#include "routing/route.hpp"
#include "routing/router.hpp"
#include "routing/routing_callbacks.hpp"
#include "routing/routing_session.hpp"

#include "routing_common/num_mwm_id.hpp"

#include "traffic/speed_groups.hpp"
#include "traffic/traffic_info.hpp"

#include "indexer/mwm_set.hpp"

#include "platform/local_country_file.hpp"
#include "platform/location.hpp"

#include "geometry/mercator.hpp"
#include "geometry/point2d.hpp"
#include "geometry/point_with_altitude.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

// Shortcut (#362): offering a faster route while following a car route with live traffic.
namespace faster_route_tests
{
using namespace routing;
using namespace std;
using chrono::steady_clock;

auto constexpr kWaitTimeout = chrono::seconds(30);

// The followed route A goes north along x = 0 from y = 0 to y = 0.10 in ten segments of feature 1 (about 1.1 km each).
// The candidate B leaves A at point 3 (y = 0.03), takes a detour of three segments of feature 2 east of it and joins A
// again at point 7 (y = 0.07).
uint32_t constexpr kRouteFid = 1;
uint32_t constexpr kDetourFid = 2;
size_t constexpr kDivergenceIdx = 3;
size_t constexpr kRejoinIdx = 7;
double constexpr kSegmentLen = 0.01;

m2::PointD PointA(size_t i)
{
  return {0.0, kSegmentLen * static_cast<double>(i)};
}

// A route through |points| with the duration of every segment, the segments, and the indices of the points which are
// checkpoints (the first and the last ones at least). Like IndexRouter, the route starts at subroute |passedIdx|.
Route MakeRoute(vector<m2::PointD> const & points, vector<double> const & durations, vector<Segment> const & segments,
                vector<size_t> const & checkpointIdxs, size_t passedIdx = 0)
{
  CHECK_EQUAL(points.size(), durations.size() + 1, ());
  CHECK_EQUAL(segments.size(), durations.size(), ());
  vector<turns::TurnItem> turns;
  for (size_t i = 1; i < points.size(); ++i)
    turns.emplace_back(
        i, i + 1 == points.size() ? turns::CarDirection::ReachedYourDestination : turns::CarDirection::None);
  vector<RouteSegment> routeSegments;
  RouteSegmentsFrom(segments, points, turns, {}, routeSegments);
  double distM = 0.0, distMerc = 0.0, time = 0.0;
  for (size_t i = 0; i < routeSegments.size(); ++i)
  {
    distM += mercator::DistanceOnEarth(points[i], points[i + 1]);
    distMerc += points[i].Length(points[i + 1]);
    time += durations[i];
    routeSegments[i].SetDistancesAndTime(distM, distMerc, time);
  }

  Route route;
  route.SetGeometry(points.begin(), points.end());
  route.SetRouteSegments(std::move(routeSegments));
  auto const junction = [&points](size_t i) { return geometry::PointWithAltitude(points[i], 0 /* altitude */); };
  vector<Route::SubrouteAttrs> subroutes;
  for (size_t i = 0; i + 1 < checkpointIdxs.size(); ++i)
    subroutes.emplace_back(junction(checkpointIdxs[i]), junction(checkpointIdxs[i + 1]), checkpointIdxs[i],
                           checkpointIdxs[i + 1]);
  route.SetSubroutes(std::move(subroutes), passedIdx);
  route.SetTrafficAware(true);
  return route;
}

struct RouteSpec
{
  // Seconds per segment of A, and the time the detour of B saves over A between points 3 and 7.
  double m_segmentSec = 120.0;
  double m_savingSec = 400.0;
  // Points of A where the route has stops (besides the start and the finish).
  vector<size_t> m_stops;
  // Whether the candidate goes through a closure.
  bool m_closure = false;
};

// A from |start| (a point on A, between points |startSeg| and |startSeg| + 1) to its end, or B if |detour|.
Route MakeRouteFrom(m2::PointD const & start, RouteSpec const & spec, bool detour)
{
  size_t const n = 10;
  size_t startSeg = 0;
  while (startSeg + 1 < n && PointA(startSeg + 1).y <= start.y)
    ++startSeg;
  double const startShare = (PointA(startSeg + 1).y - start.y) / kSegmentLen;

  vector<m2::PointD> points = {start};
  vector<double> durations;
  vector<Segment> segments;
  vector<size_t> checkpointIdxs = {0};
  auto const addA = [&](size_t seg, double share)
  {
    points.push_back(PointA(seg + 1));
    durations.push_back(spec.m_segmentSec * share);
    segments.emplace_back(0 /* mwm */, kRouteFid, static_cast<uint32_t>(seg), true /* forward */);
    if (find(spec.m_stops.begin(), spec.m_stops.end(), seg + 1) != spec.m_stops.end())
      checkpointIdxs.push_back(points.size() - 1);
  };
  addA(startSeg, startShare);
  for (size_t seg = startSeg + 1; seg < n; ++seg)
  {
    if (detour && seg == kDivergenceIdx && startSeg < kDivergenceIdx)
    {
      // Three segments instead of four, together |m_savingSec| shorter.
      double const detourSec = (4 * spec.m_segmentSec - spec.m_savingSec) / 3.0;
      vector<m2::PointD> const detourPoints = {{0.005, 0.045}, {0.005, 0.06}, PointA(kRejoinIdx)};
      for (uint32_t i = 0; i < detourPoints.size(); ++i)
      {
        points.push_back(detourPoints[i]);
        durations.push_back(detourSec);
        segments.emplace_back(0 /* mwm */, kDetourFid, i, true /* forward */);
      }
      seg = kRejoinIdx - 1;
      continue;
    }
    addA(seg, 1.0);
  }
  checkpointIdxs.push_back(points.size() - 1);
  Route route = MakeRoute(points, durations, segments, checkpointIdxs);
  if (spec.m_closure && detour)
  {
    auto & routeSegments = route.GetRouteSegments();
    routeSegments[routeSegments.size() - 5].SetTraffic(traffic::SpeedGroup::TempBlock);
  }
  return route;
}

location::GpsInfo MakeGpsInfo(m2::PointD const & pt)
{
  location::GpsInfo info;
  info.m_longitude = mercator::XToLon(pt.x);
  info.m_latitude = mercator::YToLat(pt.y);
  info.m_horizontalAccuracy = 2.0;
  info.m_verticalAccuracy = 2.0;
  info.m_speed = 10.0;
  return info;
}

// Moves the position of |route| to |pt|.
void MoveTo(Route & route, m2::PointD const & pt)
{
  TEST(route.MoveIterator(MakeGpsInfo(pt)), (pt));
}

// EvaluateFasterRoute() ----------------------------------------------------------------------------------------------

FasterRouteEvaluation Evaluate(RouteSpec const & spec, m2::PointD const & user = PointA(0))
{
  Route current = MakeRouteFrom(PointA(0), spec, false /* detour */);
  if (user != PointA(0))
    MoveTo(current, user);
  Route const candidate = MakeRouteFrom(user, spec, true /* detour */);
  return EvaluateFasterRoute(current, current.GetCurrentIter().m_ind, candidate);
}

using Verdict = FasterRouteEvaluation::Verdict;

// 20 min left: the saving must be at least 5 min plus the stickiness of 4 % of 20 min (48 s), 348 s.
UNIT_TEST(FasterRoute_SavingThreshold)
{
  RouteSpec spec;
  spec.m_savingSec = 349.0;
  auto evaluation = Evaluate(spec);
  TEST_EQUAL(evaluation.m_verdict, Verdict::Faster, ());
  TEST_ALMOST_EQUAL_ABS(evaluation.m_savingSec, 349.0, 1e-6, ());
  TEST_ALMOST_EQUAL_ABS(evaluation.m_currentTimeToEndSec, 1200.0, 1e-6, ());
  TEST_ALMOST_EQUAL_ABS(evaluation.m_candidateTimeToEndSec, 1200.0 - 349.0, 1e-6, ());
  TEST_ALMOST_EQUAL_ABS(evaluation.m_timeToDivergenceSec, 3 * 120.0, 1e-6, ());
  TEST_EQUAL(evaluation.m_currentDivergenceSegIdx, kDivergenceIdx, ());
  TEST_EQUAL(evaluation.m_candidateDivergenceSegIdx, kDivergenceIdx, ());

  spec.m_savingSec = 347.0;
  TEST_EQUAL(Evaluate(spec).m_verdict, Verdict::NotFasterEnough, ());
}

// The stickiness bias: 320 s is more than 5 min, but not with the current route counted 4 % shorter.
UNIT_TEST(FasterRoute_StickinessBias)
{
  RouteSpec spec;
  spec.m_savingSec = 320.0;
  TEST_EQUAL(Evaluate(spec).m_verdict, Verdict::NotFasterEnough, ());
  spec.m_savingSec = 300.0 + 0.04 * 1200.0 + 1.0;
  TEST_EQUAL(Evaluate(spec).m_verdict, Verdict::Faster, ());
}

// Two hours left: the saving must be at least 10 % (12 min) plus the stickiness (288 s).
UNIT_TEST(FasterRoute_SavingThresholdIsShareOfLongTrips)
{
  RouteSpec spec;
  spec.m_segmentSec = 720.0;
  spec.m_savingSec = 900.0;  // More than 5 min plus the stickiness.
  TEST_EQUAL(Evaluate(spec).m_verdict, Verdict::NotFasterEnough, ());
  spec.m_savingSec = 1007.0;
  TEST_EQUAL(Evaluate(spec).m_verdict, Verdict::NotFasterEnough, ());
  spec.m_savingSec = 1009.0;
  TEST_EQUAL(Evaluate(spec).m_verdict, Verdict::Faster, ());
}

// The candidate must leave the current route at least 30 s ahead of the user.
UNIT_TEST(FasterRoute_DivergenceAhead)
{
  RouteSpec spec;
  // 0.2 of a segment of 120 s before the divergence point: 24 s.
  auto evaluation = Evaluate(spec, {0.0, 0.028});
  TEST_EQUAL(evaluation.m_verdict, Verdict::DivergenceTooClose, ());
  TEST_ALMOST_EQUAL_ABS(evaluation.m_timeToDivergenceSec, 24.0, 0.5, ());
  // 0.3 of a segment: 36 s.
  evaluation = Evaluate(spec, {0.0, 0.027});
  TEST_EQUAL(evaluation.m_verdict, Verdict::Faster, ());
  TEST_ALMOST_EQUAL_ABS(evaluation.m_timeToDivergenceSec, 36.0, 0.5, ());
  TEST_ALMOST_EQUAL_ABS(evaluation.m_distanceToDivergenceM, mercator::DistanceOnEarth({0.0, 0.027}, PointA(3)), 1.0,
                        ());
}

UNIT_TEST(FasterRoute_NoOfferThroughClosure)
{
  RouteSpec spec;
  spec.m_closure = true;
  TEST_EQUAL(Evaluate(spec).m_verdict, Verdict::Closure, ());
}

UNIT_TEST(FasterRoute_SameRouteAndNoCommonStart)
{
  RouteSpec spec;
  Route const current = MakeRouteFrom(PointA(0), spec, false /* detour */);
  Route const same = MakeRouteFrom({0.0, 0.005}, spec, false /* detour */);
  TEST_EQUAL(EvaluateFasterRoute(current, 0, same).m_verdict, Verdict::SameRoute, ());

  // A route which starts elsewhere.
  vector<m2::PointD> const points = {{0.5, 0.0}, {0.5, 0.01}, PointA(10)};
  Route const elsewhere = MakeRoute(points, {60.0, 60.0}, {{0, 9, 0, true}, {0, 9, 1, true}}, {0, 2});
  TEST_EQUAL(EvaluateFasterRoute(current, 0, elsewhere).m_verdict, Verdict::NoCommonStart, ());

  // The user is past the divergence point: the rest of the candidate is the current route.
  Route const behind = MakeRouteFrom({0.0, 0.075}, spec, true /* detour */);
  TEST_EQUAL(EvaluateFasterRoute(current, 7, behind).m_verdict, Verdict::SameRoute, ());
}

// The session ---------------------------------------------------------------------------------------------------------

class TimedSignal
{
public:
  void Signal()
  {
    lock_guard<mutex> guard(m_mutex);
    m_flag = true;
    m_cv.notify_one();
  }

  bool Wait()
  {
    unique_lock<mutex> lock(m_mutex);
    return m_cv.wait_for(lock, kWaitTimeout, [this] { return m_flag; });
  }

private:
  mutex m_mutex;
  condition_variable m_cv;
  bool m_flag = false;
};

// A router which builds its route with a function, on its own thread. Shared with the test.
struct FakeRouterState
{
  using BuildFn = function<optional<Route>(Checkpoints const &)>;

  void Set(BuildFn build, chrono::milliseconds delay = chrono::milliseconds(0))
  {
    lock_guard<mutex> lock(m_mutex);
    m_build = std::move(build);
    m_delay = delay;
  }

  size_t GetCalls()
  {
    lock_guard<mutex> lock(m_mutex);
    return m_calls;
  }

  mutex m_mutex;
  BuildFn m_build;
  chrono::milliseconds m_delay{0};
  size_t m_calls = 0;
  bool m_trafficAware = true;
};

class FakeRouter : public IRouter
{
public:
  explicit FakeRouter(shared_ptr<FakeRouterState> state) : m_state(std::move(state)) {}

  string GetName() const override { return "fake"; }
  bool IsTrafficAware() const override { return m_state->m_trafficAware; }
  void ClearState() override {}
  void SetGuides(GuidesTracks && /* guides */) override {}

  RouterResultCode CalculateRoute(Checkpoints const & checkpoints, m2::PointD const & /* startDirection */,
                                  bool /* adjust */, bool /* needAlternatives */, RouterDelegate const & delegate,
                                  RoutesResult & result) override
  {
    FakeRouterState::BuildFn build;
    chrono::milliseconds delay;
    {
      lock_guard<mutex> lock(m_state->m_mutex);
      ++m_state->m_calls;
      build = m_state->m_build;
      delay = m_state->m_delay;
    }
    for (auto waited = chrono::milliseconds(0); waited < delay; waited += chrono::milliseconds(10))
    {
      if (delegate.IsCancelled())
        return RouterResultCode::Cancelled;
      this_thread::sleep_for(chrono::milliseconds(10));
    }
    optional<Route> route = build ? build(checkpoints) : nullopt;
    if (!route)
      return RouterResultCode::RouteNotFound;
    result.MakeFrom(GetName(), std::move(*route));
    return RouterResultCode::NoError;
  }

  bool FindClosestProjectionToRoad(m2::PointD const &, m2::PointD const &, double, EdgeProj &) override
  {
    return false;
  }

private:
  shared_ptr<FakeRouterState> m_state;
};

class TestMwmInfo : public MwmInfo
{
public:
  explicit TestMwmInfo(string const & name) { m_file = platform::LocalCountryFile::MakeForTesting(name); }
};

struct Event
{
  FasterRouteEvent m_event;
  FasterRouteOffer m_offer;
  steady_clock::time_point m_time;
};

class FasterRouteSessionTest : public AsyncGuiThreadTestWithRoutingSession
{
public:
  FasterRouteSessionTest()
    : m_mwm(make_shared<TestMwmInfo>("FasterRouteMwm"))
    , m_numMwmIds(make_shared<NumMwmIds>())
    , m_router(make_shared<FakeRouterState>())
    , m_candidateRouter(make_shared<FakeRouterState>())
  {
    // The segments of the routes are in NumMwmId 0, the first registered MWM.
    m_numMwmIds->RegisterFile(m_mwm.GetInfo()->GetLocalFile().GetCountryFile());
  }

  ~FasterRouteSessionTest()
  {
    // The session is destroyed on the GUI thread, as in the app.
    RunOnGui([this]() { m_session.reset(); });
  }

  void RunOnGui(function<void()> const & fn)
  {
    TimedSignal signal;
    GetPlatform().RunTask(Platform::Thread::Gui, [&fn, &signal]()
    {
      fn();
      signal.Signal();
    });
    TEST(signal.Wait(), ("GUI task timeout."));
  }

  // The route A is built through the checkpoints, B (the candidate) from where the search starts. Builds the route,
  // follows it and drives to |user|.
  void Start(RouteSpec const & spec, m2::PointD const & user = {0.0, 0.005}, bool factory = true)
  {
    m_spec = spec;
    m_router->Set([spec](Checkpoints const & checkpoints)
    { return optional<Route>(MakeRouteFrom(checkpoints.GetPointFrom(), spec, false /* detour */)); });
    SetCandidate(spec);

    vector<m2::PointD> points = {PointA(0)};
    for (auto const stop : spec.m_stops)
      points.push_back(PointA(stop));
    points.push_back(PointA(10));

    TimedSignal built;
    RunOnGui([&]()
    {
      InitRoutingSession();
      m_session->SetNumMwmIds(m_numMwmIds);
      m_session->SetTrafficEnabled(true);
      m_session->SetRouter(make_unique<FakeRouter>(m_router), nullptr);
      m_session->SetFasterRouteClockForTesting([this]() { return m_now; });
      if (factory)
      {
        m_session->SetFasterRouteRouterFactory([candidateRouter = m_candidateRouter]()
        { return make_unique<FakeRouter>(candidateRouter); });
      }
      m_session->SetFasterRouteCallback([this](FasterRouteEvent event, FasterRouteOffer const & offer)
      { m_events.push_back({event, offer, m_now}); });
      m_session->SetCheckpointCallback([](size_t) {});
      m_session->SetRoutingCallbacks([&built](RoutesResult const &, RouterResultCode) { built.Signal(); },
                                     [this](RoutesResult const &, RouterResultCode) { ++m_rebuildReadyCount; },
                                     nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */);
      m_session->BuildRoute(Checkpoints(std::move(points)), RouterDelegate::kNoTimeout);
    });
    TEST(built.Wait(), ("Route was not built."));
    RunOnGui([&]() { TEST(m_session->EnableFollowMode(), ()); });
    DriveTo(user);
  }

  void SetCandidate(RouteSpec const & spec, chrono::milliseconds delay = chrono::milliseconds(0))
  {
    m_candidateRouter->Set([spec](Checkpoints const & checkpoints)
    { return optional<Route>(MakeRouteFrom(checkpoints.GetPointFrom(), spec, true /* detour */)); }, delay);
  }

  void DriveTo(m2::PointD const & pt)
  {
    RunOnGui([&]()
    {
      m_session->SetUserCurrentPosition(pt);
      m_session->OnLocationPositionChanged(MakeGpsInfo(pt));
      TEST_EQUAL(m_session->GetStateForTesting(), SessionState::OnRoute, (pt));
    });
  }

  void Advance(steady_clock::duration d)
  {
    RunOnGui([&]() { m_now += d; });
  }

  // A traffic update of |fid| (|segments| segments), and waits until a search it may have started is over.
  void TrafficUpdate(uint32_t fid = 99, traffic::SpeedGroup group = traffic::SpeedGroup::G3, uint32_t segments = 1)
  {
    traffic::TrafficInfo::Coloring coloring;
    for (uint32_t i = 0; i < segments; ++i)
    {
      coloring.m_unconditional[traffic::TrafficInfo::RoadSegmentId(
          fid, i, traffic::TrafficInfo::RoadSegmentId::kForwardDirection)] = group;
    }
    m_session->OnTrafficInfoAdded(traffic::TrafficInfo(m_mwm, std::move(coloring)));
    RunOnGui([]() {});  // The update is applied.
    RunOnGui([]() {});  // The coalesced OnTrafficChanged() has run.
    WaitForSearch();
  }

  void WaitForSearch()
  {
    auto const deadline = steady_clock::now() + kWaitTimeout;
    while (steady_clock::now() < deadline)
    {
      bool inFlight = true;
      RunOnGui([&]() { inFlight = m_session->IsFasterRouteSearchInFlightForTesting(); });
      if (!inFlight)
        return;
      this_thread::sleep_for(chrono::milliseconds(10));
    }
    TEST(false, ("The search for a faster route did not end."));
  }

  uint32_t GetSearchCount()
  {
    uint32_t count = 0;
    RunOnGui([&]() { count = m_session->GetFasterRouteSearchCountForTesting(); });
    return count;
  }

  vector<FasterRouteEvent> GetEvents()
  {
    vector<FasterRouteEvent> events;
    RunOnGui([&]()
    {
      for (auto const & e : m_events)
        events.push_back(e.m_event);
    });
    return events;
  }

  optional<FasterRouteOffer> GetOffer()
  {
    optional<FasterRouteOffer> offer;
    RunOnGui([&]() { offer = m_session->GetFasterRouteOffer(); });
    return offer;
  }

  uint64_t GetRouteId()
  {
    uint64_t id = 0;
    RunOnGui([&]() { id = m_session->GetRouteForTests()->GetRouteId(); });
    return id;
  }

  MwmSet::MwmId const m_mwm;
  shared_ptr<NumMwmIds> const m_numMwmIds;
  shared_ptr<FakeRouterState> const m_router;
  shared_ptr<FakeRouterState> const m_candidateRouter;
  RouteSpec m_spec;
  // GUI thread only:
  steady_clock::time_point m_now = steady_clock::now();
  vector<Event> m_events;
  size_t m_rebuildReadyCount = 0;
};

using Ev = FasterRouteEvent;

// A route which saves enough is offered; one which saves a little less is not, though the search ran.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestOfferOnlyAboveThreshold)
{
  // The user is at y = 0.005: 1140 s left, the saving must be 300 + 45.6 s.
  RouteSpec spec;
  spec.m_savingSec = 340.0;
  Start(spec);
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 1, ());
  TEST_EQUAL(m_candidateRouter->GetCalls(), 1, ());
  TEST(GetEvents().empty(), ());
  TEST(!GetOffer(), ());

  // The next search only after 3 min.
  spec.m_savingSec = 400.0;
  SetCandidate(spec);
  Advance(chrono::minutes(2));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 1, ());
  Advance(chrono::minutes(1));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 2, ());
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered}), ());
  auto const offer = GetOffer();
  TEST(offer, ());
  TEST_ALMOST_EQUAL_ABS(offer->m_savingSec, 400.0, 1e-6, ());
  TEST_ALMOST_EQUAL_ABS(offer->m_currentTimeToEndSec, 1140.0, 0.5, ());
  TEST_ALMOST_EQUAL_ABS(offer->m_timeToEndSec, 740.0, 0.5, ());
  TEST_ALMOST_EQUAL_ABS(offer->m_timeToDivergenceSec, 300.0, 0.5, ());
  TEST(offer->m_route, ());
  TEST_EQUAL(offer->m_divergencePoint, PointA(kDivergenceIdx), ());
  TEST_EQUAL(offer->m_timeout, chrono::seconds(15), ());
}

// No search without traffic updates, and none while traffic is off.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestSearchOnlyOnTrafficUpdates)
{
  Start(RouteSpec());
  Advance(chrono::minutes(10));
  DriveTo({0.0, 0.006});
  TEST_EQUAL(GetSearchCount(), 0, ());
  RunOnGui([this]() { m_session->SetTrafficEnabled(false); });
  TrafficUpdate();
  RunOnGui([this]() { m_session->OnTrafficInfoClear(); });
  WaitForSearch();
  TEST_EQUAL(GetSearchCount(), 0, ());
  RunOnGui([this]() { m_session->SetTrafficEnabled(true); });
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 1, ());
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered}), ());
}

// After a decline, no offer for 15 min; after an offer which was withdrawn, none for 5 min.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestNoOfferAfterDeclineOrWithinCooldown)
{
  Start(RouteSpec());
  TrafficUpdate();
  auto offer = GetOffer();
  TEST(offer, ());
  RunOnGui([&]() { TEST(m_session->DeclineFasterRoute(offer->m_id), ()); });
  TEST(!GetOffer(), ());
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::Declined}), ());

  Advance(chrono::minutes(14));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 1, ());
  Advance(chrono::minutes(1));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 2, ());
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::Declined, Ev::Offered}), ());

  // The user drives past the divergence point: the offer is withdrawn. Only the cool-down follows.
  DriveTo({0.0, 0.031});
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::Declined, Ev::Offered, Ev::Withdrawn}), ());
  TEST(!GetOffer(), ());
  Advance(chrono::minutes(4));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 2, ());
  Advance(chrono::minutes(1));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 3, ());
}

// The candidate must leave the route at least 30 s ahead.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestDivergenceTooClose)
{
  Start(RouteSpec(), {0.0, 0.028});
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 1, ());
  TEST(GetEvents().empty(), ());
}

// Switching keeps the stops and the trip progress, and is not a "Recalculating" rebuild.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestAcceptKeepsProgressAndStops)
{
  RouteSpec spec;
  spec.m_stops = {8};
  Start(spec);
  uint64_t const routeId = GetRouteId();
  int rebuildCount = 0;
  double percentBefore = 0.0;
  RunOnGui([&]()
  {
    rebuildCount = m_session->GetRoutingRebuildCountForTesting();
    percentBefore = m_session->GetCompletionPercent();
  });
  TEST_ALMOST_EQUAL_ABS(percentBefore, 5.0, 0.1, ());

  TrafficUpdate();
  auto const offer = GetOffer();
  TEST(offer, ());
  RunOnGui([&]() { TEST(m_session->AcceptFasterRoute(offer->m_id), ()); });
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::Accepted}), ());
  TEST_NOT_EQUAL(GetRouteId(), routeId, ());
  DriveTo({0.0, 0.006});
  RunOnGui([&]()
  {
    TEST_EQUAL(m_rebuildReadyCount, 1, ());
    TEST_EQUAL(m_session->GetRoutingRebuildCountForTesting(), rebuildCount, ());
    auto const & checkpoints = m_session->GetCheckpoints();
    TEST_EQUAL(checkpoints.GetPoints().size(), 3, ());
    TEST_EQUAL(checkpoints.GetPoint(1), PointA(8), ());
    TEST_EQUAL(checkpoints.GetPassedIdx(), 0, ());
    auto const route = m_session->GetRouteForTests();
    TEST_EQUAL(route->GetSubrouteCount(), 2, ());
    // The faster route is followed: the detour is in it.
    TEST_EQUAL(route->GetRouteSegments()[kDivergenceIdx].GetSegment().GetFeatureId(), kDetourFid, ());
    TEST_ALMOST_EQUAL_ABS(route->GetCurrentTimeToEndSec(), 1140.0 - 400.0 - 12.0, 0.5, ());
    // The distance from the start of the trip counts, not from the start of the faster route.
    double const passedM = mercator::DistanceOnEarth(PointA(0), {0.0, 0.006});
    double const totalM = mercator::DistanceOnEarth(PointA(0), {0.0, 0.005}) + route->GetTotalDistanceMeters();
    TEST_ALMOST_EQUAL_ABS(m_session->GetCompletionPercent(), 100.0 * passedM / totalM, 0.05, ());
  });
  // Nothing more is offered for 10 min after a switch.
  Advance(chrono::minutes(9));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 1, ());
}

// No answer keeps the current route.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestTimeoutKeepsRoute)
{
  Start(RouteSpec());
  uint64_t const routeId = GetRouteId();
  TrafficUpdate();
  auto const offer = GetOffer();
  TEST(offer, ());
  Advance(chrono::seconds(14));
  RunOnGui([this]() { m_session->CheckFasterRouteOfferTimeout(); });
  TEST(GetOffer(), ());
  Advance(chrono::seconds(1));
  // A location update ends the offer too.
  DriveTo({0.0, 0.0055});
  TEST(!GetOffer(), ());
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::TimedOut}), ());
  TEST_EQUAL(GetRouteId(), routeId, ());
  RunOnGui([&]() { TEST(!m_session->AcceptFasterRoute(offer->m_id), ()); });
  TEST_EQUAL(GetRouteId(), routeId, ());
  // Like a decline.
  Advance(chrono::minutes(14));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 1, ());
}

// With automatic switching, the faster route is taken without asking.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestAutoAccept)
{
  Start(RouteSpec());
  uint64_t const routeId = GetRouteId();
  RunOnGui([this]() { m_session->SetFasterRouteAutoAccept(true); });
  TrafficUpdate();
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::AutoAccepted}), ());
  TEST(!GetOffer(), ());
  TEST_NOT_EQUAL(GetRouteId(), routeId, ());
  RunOnGui([this]() { TEST_EQUAL(m_rebuildReadyCount, 1, ()); });
}

// No searches without a router factory (walking, cycling, transit and ruler routes) or for a router without traffic.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestNoSearchWithoutFactory)
{
  Start(RouteSpec(), {0.0, 0.005}, false /* factory */);
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 0, ());
  TEST_EQUAL(m_candidateRouter->GetCalls(), 0, ());
}

UNIT_CLASS_TEST(FasterRouteSessionTest, TestNoSearchForPedestrianRouter)
{
  m_router->m_trafficAware = false;
  Start(RouteSpec());
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 0, ());
  TEST_EQUAL(m_candidateRouter->GetCalls(), 0, ());
}

// No search while not following the route.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestNoSearchWithoutFollowing)
{
  Start(RouteSpec());
  RunOnGui([this]() { TEST(m_session->DisableFollowMode(), ()); });
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 0, ());
}

// Driving along a route which was not started (no "Start" pressed) is on the route, but not following it.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestNoSearchBeforeStart)
{
  m_router->Set([](Checkpoints const & checkpoints)
  { return optional<Route>(MakeRouteFrom(checkpoints.GetPointFrom(), RouteSpec(), false /* detour */)); });
  SetCandidate(RouteSpec());
  TimedSignal built;
  RunOnGui([&]()
  {
    InitRoutingSession();
    m_session->SetNumMwmIds(m_numMwmIds);
    m_session->SetTrafficEnabled(true);
    m_session->SetRouter(make_unique<FakeRouter>(m_router), nullptr);
    m_session->SetFasterRouteClockForTesting([this]() { return m_now; });
    m_session->SetFasterRouteRouterFactory([candidateRouter = m_candidateRouter]()
    { return make_unique<FakeRouter>(candidateRouter); });
    m_session->SetRoutingCallbacks([&built](RoutesResult const &, RouterResultCode) { built.Signal(); }, nullptr,
                                   nullptr, nullptr);
    m_session->BuildRoute(Checkpoints(PointA(0), PointA(10)), RouterDelegate::kNoTimeout);
  });
  TEST(built.Wait(), ());
  DriveTo({0.0, 0.005});
  RunOnGui([this]() { TEST(!m_session->IsFollowing(), ()); });
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 0, ());
}

// A closure which appears during a search makes its result stale: it may go through the closure. Here the closure is
// not rerouted around yet (the last reroute failed), so nothing restarts or cancels the search.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestNoOfferFromSearchBeforeClosure)
{
  Start(RouteSpec());
  m_router->Set([](Checkpoints const &) { return optional<Route>(); });
  TrafficUpdate(kRouteFid, traffic::SpeedGroup::TempBlock, 10);
  auto const deadline = steady_clock::now() + kWaitTimeout;
  bool building = true;
  while (building && steady_clock::now() < deadline)
  {
    this_thread::sleep_for(chrono::milliseconds(10));
    RunOnGui([&]() { building = m_session->IsBuilding(); });
  }
  RunOnGui([this]()
  {
    TEST_EQUAL(m_session->GetTrafficRerouteCountForTesting(), 1, ());
    TEST_EQUAL(m_session->GetStateForTesting(), SessionState::OnRoute, ());
  });

  SetCandidate(RouteSpec(), chrono::milliseconds(300));
  // The closure is gone: a search starts.
  m_session->OnTrafficInfoAdded(traffic::TrafficInfo(m_mwm, traffic::TrafficInfo::Coloring()));
  RunOnGui([]() {});
  RunOnGui([this]() { TEST(m_session->IsFasterRouteSearchInFlightForTesting(), ()); });
  // It is back while searching.
  TrafficUpdate(kRouteFid, traffic::SpeedGroup::TempBlock, 10);
  RunOnGui([this]()
  {
    TEST_EQUAL(m_session->GetTrafficRerouteCountForTesting(), 1, ());
    TEST_EQUAL(m_session->GetFasterRouteResultCountForTesting(), 1, ());
  });
  TEST(GetEvents().empty(), ());
}

// A stop edit cancels the search in progress and withdraws a pending offer; no search while its route is built.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestNoOfferDuringStopEdit)
{
  Start(RouteSpec());
  TrafficUpdate();
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered}), ());

  // The rebuild of the stop edit takes long.
  m_router->Set([spec = m_spec](Checkpoints const & checkpoints)
  { return optional<Route>(MakeRouteFrom(checkpoints.GetPointFrom(), spec, false /* detour */)); },
                chrono::milliseconds(10000));
  RunOnGui([this]()
  {
    TEST(m_session->InsertCheckpointAndRebuild(1, PointA(8), nullptr, nullptr, nullptr), ());
    TEST(m_session->HasPendingCheckpoints(), ());
  });
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::Withdrawn}), ());

  Advance(chrono::minutes(20));
  m_session->OnTrafficInfoAdded(traffic::TrafficInfo(m_mwm, traffic::TrafficInfo::Coloring()));
  RunOnGui([]() {});
  RunOnGui([this]()
  {
    TEST(m_session->HasPendingCheckpoints(), ());
    TEST(!m_session->IsFasterRouteSearchInFlightForTesting(), ());
    TEST_EQUAL(m_session->GetFasterRouteSearchCountForTesting(), 1, ());
  });
}

// A search in progress when a rebuild starts is dropped, and a rebuild in progress starts no search.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestNoOfferDuringRebuild)
{
  Start(RouteSpec());
  SetCandidate(RouteSpec(), chrono::milliseconds(500));
  m_router->Set([spec = m_spec](Checkpoints const & checkpoints)
  { return optional<Route>(MakeRouteFrom(checkpoints.GetPointFrom(), spec, false /* detour */)); },
                chrono::milliseconds(10000));
  m_session->OnTrafficInfoAdded(traffic::TrafficInfo(m_mwm, traffic::TrafficInfo::Coloring()));
  RunOnGui([]() {});
  RunOnGui([this]()
  {
    TEST(m_session->IsFasterRouteSearchInFlightForTesting(), ());
    m_session->RebuildRoute({0.0, 0.005}, nullptr, nullptr, nullptr, RouterDelegate::kNoTimeout,
                            SessionState::RouteRebuilding, false /* adjustToPrevRoute */);
    TEST(!m_session->IsFasterRouteSearchInFlightForTesting(), ());
  });
  Advance(chrono::minutes(5));
  m_session->OnTrafficInfoAdded(traffic::TrafficInfo(m_mwm, traffic::TrafficInfo::Coloring()));
  RunOnGui([]() {});
  RunOnGui([this]()
  {
    TEST(m_session->IsBuilding(), ());
    TEST(!m_session->IsFasterRouteSearchInFlightForTesting(), ());
  });
  // Wait for the candidate router to finish the cancelled search: nothing is offered.
  this_thread::sleep_for(chrono::milliseconds(700));
  RunOnGui([this]() { TEST_EQUAL(m_session->GetFasterRouteSearchCountForTesting(), 1, ()); });
  TEST(GetEvents().empty(), ());
}

// A traffic update during a search restarts it with the new traffic; it is not another search for the interval.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestTrafficUpdateRestartsSearch)
{
  Start(RouteSpec());
  SetCandidate(RouteSpec(), chrono::milliseconds(300));
  m_session->OnTrafficInfoAdded(traffic::TrafficInfo(m_mwm, traffic::TrafficInfo::Coloring()));
  auto const deadline = steady_clock::now() + kWaitTimeout;
  while (m_candidateRouter->GetCalls() == 0 && steady_clock::now() < deadline)
    this_thread::sleep_for(chrono::milliseconds(5));
  TEST_EQUAL(m_candidateRouter->GetCalls(), 1, ());
  TrafficUpdate();
  TEST_EQUAL(m_candidateRouter->GetCalls(), 2, ());
  TEST_EQUAL(GetSearchCount(), 1, ());
  RunOnGui([this]() { TEST_EQUAL(m_session->GetFasterRouteResultCountForTesting(), 1, ()); });
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered}), ());
}

// A closure ahead still makes the session reroute, and withdraws the offer.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestClosureReroutesAndWithdrawsOffer)
{
  Start(RouteSpec());
  TrafficUpdate();
  TEST(GetOffer(), ());
  TrafficUpdate(kRouteFid, traffic::SpeedGroup::TempBlock, 10);
  RunOnGui([this]() { TEST_EQUAL(m_session->GetTrafficRerouteCountForTesting(), 1, ()); });
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::Withdrawn}), ());
}

// A replayed rush hour: a traffic update every minute for 90 min. The jam moves between the route and the detour.
// Whatever the driver does, no more than one offer in 10 min: no flapping.
void ReplayRushHour(FasterRouteSessionTest & test, bool autoAccept)
{
  RouteSpec spec;
  spec.m_savingSec = 0.0;  // Without traffic, the detour is as fast as the route.
  test.Start(spec);
  test.RunOnGui([&]() { test.m_session->SetFasterRouteAutoAccept(autoAccept); });

  bool onDetour = false;
  for (int minute = 0; minute < 90; ++minute)
  {
    // The candidate router finds the route which is not followed now (the detour from the route, the route from the
    // detour), free of the jam.
    test.m_candidateRouter->Set([spec, onDetour](Checkpoints const & checkpoints)
    { return optional<Route>(MakeRouteFrom(checkpoints.GetPointFrom(), spec, !onDetour)); });
    // A heavy jam on the followed route.
    test.TrafficUpdate(onDetour ? kDetourFid : kRouteFid, traffic::SpeedGroup::G1, 10);
    test.Advance(chrono::seconds(20));
    test.RunOnGui([&]() { test.m_session->CheckFasterRouteOfferTimeout(); });
    test.Advance(chrono::seconds(40));
    test.DriveTo({0.0, 0.005});
    test.RunOnGui([&]()
    {
      onDetour = test.m_session->GetRouteForTests()->GetRouteSegments()[kDivergenceIdx].GetSegment().GetFeatureId() ==
                 kDetourFid;
    });
  }

  vector<steady_clock::time_point> offers;
  test.RunOnGui([&]()
  {
    for (auto const & e : test.m_events)
      if (e.m_event == FasterRouteEvent::Offered || e.m_event == FasterRouteEvent::AutoAccepted)
        offers.push_back(e.m_time);
  });
  TEST_GREATER_OR_EQUAL(offers.size(), 5, ("The jams make the other route faster"));
  for (size_t i = 1; i < offers.size(); ++i)
    TEST_GREATER_OR_EQUAL(offers[i] - offers[i - 1], chrono::minutes(10), (i));
}

UNIT_CLASS_TEST(FasterRouteSessionTest, TestRushHourIgnored)
{
  ReplayRushHour(*this, false /* autoAccept */);
}

UNIT_CLASS_TEST(FasterRouteSessionTest, TestRushHourAutoAccepted)
{
  ReplayRushHour(*this, true /* autoAccept */);
}
}  // namespace faster_route_tests
