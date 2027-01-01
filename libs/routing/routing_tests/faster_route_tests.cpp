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
  // The points of A where the detour leaves it and joins it again.
  size_t m_divergenceIdx = kDivergenceIdx;
  size_t m_rejoinIdx = kRejoinIdx;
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
    size_t const divergenceIdx = spec.m_divergenceIdx;
    if (detour && seg == divergenceIdx && startSeg < divergenceIdx)
    {
      // Three segments instead of those of A, together |m_savingSec| shorter.
      double const replacedSec = static_cast<double>(spec.m_rejoinIdx - divergenceIdx) * spec.m_segmentSec;
      double const detourSec = (replacedSec - spec.m_savingSec) / 3.0;
      vector<m2::PointD> const detourPoints = {
          {0.005, PointA(divergenceIdx).y + 0.015}, {0.005, 0.06}, PointA(spec.m_rejoinIdx)};
      for (uint32_t i = 0; i < detourPoints.size(); ++i)
      {
        points.push_back(detourPoints[i]);
        durations.push_back(detourSec);
        segments.emplace_back(0 /* mwm */, kDetourFid, i, true /* forward */);
      }
      seg = spec.m_rejoinIdx - 1;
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

// The detour replaces 8 min of the route (points 3 to 7): the saving must be at least 5 min plus the stickiness of
// 4 % of 8 min (19.2 s), 319.2 s.
UNIT_TEST(FasterRoute_SavingThreshold)
{
  RouteSpec spec;
  spec.m_savingSec = 320.0;
  auto evaluation = Evaluate(spec);
  TEST_EQUAL(evaluation.m_verdict, Verdict::Faster, ());
  TEST_ALMOST_EQUAL_ABS(evaluation.m_savingSec, 320.0, 1e-6, ());
  TEST_ALMOST_EQUAL_ABS(evaluation.m_replacedTimeSec, 4 * 120.0, 1e-6, ());
  TEST_ALMOST_EQUAL_ABS(evaluation.m_currentTimeToEndSec, 1200.0, 1e-6, ());
  TEST_ALMOST_EQUAL_ABS(evaluation.m_candidateTimeToEndSec, 1200.0 - 320.0, 1e-6, ());
  TEST_ALMOST_EQUAL_ABS(evaluation.m_timeToDivergenceSec, 3 * 120.0, 1e-6, ());
  TEST_EQUAL(evaluation.m_currentDivergenceSegIdx, kDivergenceIdx, ());
  TEST_EQUAL(evaluation.m_candidateDivergenceSegIdx, kDivergenceIdx, ());

  spec.m_savingSec = 318.0;
  TEST_EQUAL(Evaluate(spec).m_verdict, Verdict::NotFasterEnough, ());
}

// The stickiness bias: 310 s is more than 5 min, but not with the replaced part counted 4 % shorter.
UNIT_TEST(FasterRoute_StickinessBias)
{
  RouteSpec spec;
  spec.m_savingSec = 310.0;
  TEST_EQUAL(Evaluate(spec).m_verdict, Verdict::NotFasterEnough, ());
  spec.m_savingSec = 300.0 + 0.04 * 480.0 + 1.0;
  TEST_EQUAL(Evaluate(spec).m_verdict, Verdict::Faster, ());
}

// The detour replaces 80 min: the saving must be at least 10 % of them (8 min) plus the stickiness (192 s).
UNIT_TEST(FasterRoute_SavingThresholdIsShareOfReplacedPart)
{
  RouteSpec spec;
  spec.m_segmentSec = 1200.0;
  spec.m_savingSec = 500.0;  // More than 5 min plus the stickiness.
  TEST_EQUAL(Evaluate(spec).m_verdict, Verdict::NotFasterEnough, ());
  spec.m_savingSec = 671.0;
  TEST_EQUAL(Evaluate(spec).m_verdict, Verdict::NotFasterEnough, ());
  spec.m_savingSec = 673.0;
  TEST_EQUAL(Evaluate(spec).m_verdict, Verdict::Faster, ());
}

// 5 h left, the detour replaces 2 h of them: a saving of 20 min is offered. 10 % of the remaining time plus the
// stickiness would ask for 42 min.
UNIT_TEST(FasterRoute_LongTrip)
{
  RouteSpec spec;
  spec.m_segmentSec = 1800.0;
  spec.m_savingSec = 1200.0;
  auto const evaluation = Evaluate(spec);
  TEST_ALMOST_EQUAL_ABS(evaluation.m_currentTimeToEndSec, 5 * 3600.0, 1e-6, ());
  TEST_ALMOST_EQUAL_ABS(evaluation.m_replacedTimeSec, 2 * 3600.0, 1e-6, ());
  TEST_EQUAL(evaluation.m_verdict, Verdict::Faster, ());
  spec.m_savingSec = 1000.0;  // Less than 12 min plus 4 % of 2 h.
  TEST_EQUAL(Evaluate(spec).m_verdict, Verdict::NotFasterEnough, ());
}

// A candidate which begins with a detour of its own before it joins the route (here 2.4 km instead of 0.6 km): the
// saving would not count it.
UNIT_TEST(FasterRoute_CandidateStartingWithDetour)
{
  RouteSpec spec;
  Route current = MakeRouteFrom(PointA(0), spec, false /* detour */);
  m2::PointD const user = {0.0, 0.005};
  MoveTo(current, user);
  vector<m2::PointD> const points = {user,          {0.01, 0.005}, PointA(1), PointA(2), PointA(3), {0.005, 0.045},
                                     {0.005, 0.06}, PointA(7),     PointA(8), PointA(9), PointA(10)};
  vector<Segment> segments;
  for (uint32_t i = 0; i + 1 < points.size(); ++i)
    segments.emplace_back(0 /* mwm */, 5 /* fid */, i, true /* forward */);
  Route const candidate = MakeRoute(points, vector<double>(points.size() - 1, 60.0), segments, {0, points.size() - 1});
  double const userDistM = mercator::DistanceOnEarth(PointA(0), user);
  TEST_EQUAL(EvaluateFasterRoute(current, 0, candidate, userDistM).m_verdict, Verdict::NoCommonStart, ());

  // The same candidate without the detour at its start is faster.
  vector<m2::PointD> direct(points);
  direct.erase(direct.begin() + 1);
  segments.pop_back();
  Route const directCandidate =
      MakeRoute(direct, vector<double>(direct.size() - 1, 60.0), segments, {0, direct.size() - 1});
  TEST_EQUAL(EvaluateFasterRoute(current, 0, directCandidate, userDistM).m_verdict, Verdict::Faster, ());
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

  void SetVariants(BuildFn other, BuildFn alt)
  {
    lock_guard<mutex> lock(m_mutex);
    m_buildOther = std::move(other);
    m_buildAlt = std::move(alt);
  }

  bool HasBuild()
  {
    lock_guard<mutex> lock(m_mutex);
    return static_cast<bool>(m_build);
  }

  size_t GetCalls()
  {
    lock_guard<mutex> lock(m_mutex);
    return m_calls;
  }

  struct Call
  {
    bool m_adjust = false;
    bool m_otherVariant = false;
  };

  vector<Call> GetCallLog()
  {
    lock_guard<mutex> lock(m_mutex);
    return m_callLog;
  }

  mutex m_mutex;
  BuildFn m_build;
  // If set: the route of the other variant (after SwapAltRouteToActive()), like IndexRouter's other strategy.
  BuildFn m_buildOther;
  // If set: an alternative when alternatives are asked for.
  BuildFn m_buildAlt;
  chrono::milliseconds m_delay{0};
  size_t m_calls = 0;
  vector<Call> m_callLog;
  bool m_trafficAware = true;
};

class FakeRouter : public IRouter
{
public:
  explicit FakeRouter(shared_ptr<FakeRouterState> state) : m_state(std::move(state)) {}

  string GetName() const override { return "fake"; }
  bool IsTrafficAware() const override { return m_state->m_trafficAware; }
  // Like IndexRouter: ClearState() goes back to the default variant, SwapAltRouteToActive() switches the variant.
  void ClearState() override { m_otherVariant = false; }
  void SwapAltRouteToActive() override { m_otherVariant = !m_otherVariant; }
  void SetGuides(GuidesTracks && /* guides */) override {}

  RouterResultCode CalculateRoute(Checkpoints const & checkpoints, m2::PointD const & /* startDirection */, bool adjust,
                                  bool needAlternatives, RouterDelegate const & delegate,
                                  RoutesResult & result) override
  {
    FakeRouterState::BuildFn build;
    FakeRouterState::BuildFn buildAlt;
    chrono::milliseconds delay;
    {
      lock_guard<mutex> lock(m_state->m_mutex);
      ++m_state->m_calls;
      m_state->m_callLog.push_back({adjust, m_otherVariant});
      build = m_otherVariant && m_state->m_buildOther ? m_state->m_buildOther : m_state->m_build;
      if (needAlternatives)
        buildAlt = m_state->m_buildAlt;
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
    if (optional<Route> alt = buildAlt ? buildAlt(checkpoints) : nullopt)
      result.m_routes.emplace_back(std::move(static_cast<RouteBase &>(*alt)));
    return RouterResultCode::NoError;
  }

  bool FindClosestProjectionToRoad(m2::PointD const &, m2::PointD const &, double, EdgeProj &) override
  {
    return false;
  }

private:
  shared_ptr<FakeRouterState> m_state;
  // The routing thread only.
  bool m_otherVariant = false;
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
    // A test may set the router of the followed route before.
    if (!m_router->HasBuild())
      m_router->Set(RouteBuilder(spec, false /* detour */));
    SetCandidate(spec);

    vector<m2::PointD> points = {PointA(0)};
    for (auto const stop : spec.m_stops)
      points.push_back(PointA(stop));
    points.push_back(PointA(10));

    auto const built = make_shared<TimedSignal>();
    RunOnGui([&]()
    {
      m_built = built;
      InitRoutingSession();
      m_session->SetNumMwmIds(m_numMwmIds);
      m_session->SetTrafficEnabled(true);
      m_session->SetRouter(make_unique<FakeRouter>(m_router), nullptr);
      m_session->SetFasterRouteClockForTesting([this]() { return m_now; });
      if (factory)
      {
        m_session->SetFasterRouteRouterFactory([this, candidateRouter = m_candidateRouter]()
        {
          ++m_factoryCalls;
          return make_unique<FakeRouter>(candidateRouter);
        });
      }
      m_session->SetFasterRouteCallback([this](FasterRouteEvent event, FasterRouteOffer const & offer)
      {
        m_events.push_back({event, offer, m_now});
        // The phone shows the offer.
        if (event == FasterRouteEvent::Offered && m_markShown)
          TEST(m_session->MarkFasterRouteOfferShown(offer.m_id), ());
      });
      m_session->SetCheckpointCallback([](size_t) {});
      m_session->SetRoutingCallbacks(
          [this](RoutesResult const & result, RouterResultCode)
      {
        m_builtRoutesId = result.m_routesId;
        if (m_built)
          m_built->Signal();
      }, [this](RoutesResult const &, RouterResultCode) { ++m_rebuildReadyCount; }, nullptr /* needMoreMapsCallback */,
          nullptr /* removeRouteCallback */);
      m_session->BuildRoute(Checkpoints(std::move(points)), RouterDelegate::kNoTimeout);
    });
    TEST(built->Wait(), ("Route was not built."));
    if (m_beforeFollow)
      m_beforeFollow();
    RunOnGui([&]() { TEST(m_session->EnableFollowMode(), ()); });
    DriveTo(user);
  }

  static FakeRouterState::BuildFn RouteBuilder(RouteSpec const & spec, bool detour)
  {
    return [spec, detour](Checkpoints const & checkpoints)
    { return optional<Route>(MakeRouteFrom(checkpoints.GetPointFrom(), spec, detour)); };
  }

  void SetCandidate(RouteSpec const & spec, chrono::milliseconds delay = chrono::milliseconds(0))
  {
    m_candidateRouter->Set(RouteBuilder(spec, true /* detour */), delay);
  }

  // A traffic update which doesn't wait for the search it starts.
  void TrafficUpdateNoWait()
  {
    m_session->OnTrafficInfoAdded(traffic::TrafficInfo(m_mwm, traffic::TrafficInfo::Coloring()));
    RunOnGui([]() {});
    RunOnGui([]() {});
  }

  void WaitForBuilds()
  {
    auto const deadline = steady_clock::now() + kWaitTimeout;
    bool building = true;
    while (building && steady_clock::now() < deadline)
    {
      this_thread::sleep_for(chrono::milliseconds(10));
      RunOnGui([&]() { building = m_session->IsBuilding(); });
    }
    TEST(!building, ());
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
  uint64_t m_builtRoutesId = 0;
  shared_ptr<TimedSignal> m_built;
  // How many routers the factory of the searches made.
  size_t m_factoryCalls = 0;
  // Whether the "phone" marks offers shown.
  bool m_markShown = true;
  // Called by Start() after the route is built, before following it.
  function<void()> m_beforeFollow;
};

using Ev = FasterRouteEvent;

// A route which saves enough is offered; one which saves a little less is not, though the search ran.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestOfferOnlyAboveThreshold)
{
  // The detour replaces 480 s: the saving must be 300 + 19.2 s.
  RouteSpec spec;
  spec.m_savingSec = 315.0;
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

  // No search in the cool-down after an offer.
  Advance(chrono::minutes(4));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 1, ());
  // Then the search finds the declined route again: it is not offered for 15 min.
  Advance(chrono::minutes(1));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 2, ());
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::Declined}), ());

  // The same detour from the next exit (it joins the route at the same point) is the same offer.
  RouteSpec nearCopy;
  nearCopy.m_divergenceIdx = 4;
  SetCandidate(nearCopy);
  Advance(chrono::minutes(3));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 3, ());
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::Declined}), ());

  // A jam elsewhere: a route which leaves and joins the current one at other points is offered.
  RouteSpec other;
  other.m_divergenceIdx = 4;
  other.m_rejoinIdx = 8;
  SetCandidate(other);
  Advance(chrono::minutes(3));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 4, ());
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::Declined, Ev::Offered}), ());
  offer = GetOffer();
  TEST(offer, ());
  TEST_EQUAL(offer->m_divergencePoint, PointA(4), ());
  RunOnGui([&]() { TEST(m_session->DeclineFasterRoute(offer->m_id), ()); });

  // 15 min after the first decline, its route is offered again.
  SetCandidate(RouteSpec());
  Advance(chrono::minutes(5));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 5, ());
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::Declined, Ev::Offered, Ev::Declined, Ev::Offered}), ());

  // The user drives past the divergence point: the offer is withdrawn. Only the cool-down follows.
  DriveTo({0.0, 0.031});
  TEST_EQUAL(GetEvents().back(), Ev::Withdrawn, ());
  TEST(!GetOffer(), ());
  Advance(chrono::minutes(4));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 5, ());
  Advance(chrono::minutes(1));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 6, ());
}

// The candidate must leave the route at least 30 s ahead. The next search, from further on, comes sooner.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestDivergenceTooClose)
{
  Start(RouteSpec(), {0.0, 0.028});
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 1, ());
  TEST(GetEvents().empty(), ());
  Advance(chrono::seconds(50));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 1, ());
  Advance(chrono::seconds(10));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 2, ());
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
    // The route doesn't take the id of a result of the router of the followed route.
    TEST(!m_session->IsRouteId(m_builtRoutesId), (m_builtRoutesId));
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
  // The driver saw it: like a decline.
  Advance(chrono::minutes(5));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 2, ());
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::TimedOut}), ());
}

// An offer which no screen showed (the app in the background, a car screen only) and which timed out is not a
// decline: after the cool-down it is offered again.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestUnseenTimeoutIsNoDecline)
{
  m_markShown = false;
  Start(RouteSpec());
  TrafficUpdate();
  Advance(chrono::seconds(15));
  RunOnGui([this]() { m_session->CheckFasterRouteOfferTimeout(); });
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::TimedOut}), ());
  Advance(chrono::minutes(5));
  TrafficUpdate();
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::TimedOut, Ev::Offered}), ());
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

// The user picked the other route variant (slower, e.g. shorter). The search builds the same variant: without a jam
// it finds the followed route, not the fastest one.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestSearchKeepsFollowedVariant)
{
  RouteSpec spec;
  // The fastest variant is the detour, 400 s faster; the other one is A.
  m_router->Set(RouteBuilder(spec, true /* detour */));
  m_router->SetVariants(nullptr, RouteBuilder(spec, false /* detour */));
  m_beforeFollow = [this]() { RunOnGui([this]() { TEST(m_session->SwapActiveAlternative(1), ()); }); };
  Start(spec);
  RunOnGui([this]()
  {
    TEST(m_session->FollowsOtherVariantForTesting(), ());
    TEST_EQUAL(m_session->GetRouteForTests()->GetRouteSegments()[kDivergenceIdx].GetSegment().GetFeatureId(), kRouteFid,
               ());
  });
  m_candidateRouter->SetVariants(RouteBuilder(spec, false /* detour */), nullptr);
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 1, ());
  TEST(GetEvents().empty(), ());
}

// A switch to a faster route keeps the variant the user picked, and the next reroute is not adjusted to the route the
// user left.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestAcceptKeepsVariantAndDropsAdjustment)
{
  RouteSpec spec;
  m_router->Set(RouteBuilder(spec, true /* detour */));
  m_router->SetVariants(nullptr, RouteBuilder(spec, false /* detour */));
  m_beforeFollow = [this]() { RunOnGui([this]() { TEST(m_session->SwapActiveAlternative(1), ()); }); };
  Start(spec);
  // In the other variant, a jam makes the detour faster.
  m_candidateRouter->SetVariants(RouteBuilder(spec, true /* detour */), nullptr);
  TrafficUpdate();
  auto const offer = GetOffer();
  TEST(offer, ());
  RunOnGui([&]() { TEST(m_session->AcceptFasterRoute(offer->m_id), ()); });
  DriveTo({0.0, 0.006});

  auto const reroute = [this]()
  {
    RunOnGui([this]()
    {
      m_session->RebuildRoute({0.0, 0.006}, nullptr, nullptr, nullptr, RouterDelegate::kNoTimeout,
                              SessionState::RouteRebuilding, true /* adjustToPrevRoute */);
    });
    WaitForBuilds();
  };
  reroute();
  auto calls = m_router->GetCallLog();
  TEST(!calls.back().m_adjust, ());
  TEST(calls.back().m_otherVariant, ());
  RunOnGui([this]() { TEST(m_session->FollowsOtherVariantForTesting(), ()); });
  // The router built that route: the next one may be adjusted to it.
  reroute();
  calls = m_router->GetCallLog();
  TEST(calls.back().m_adjust, ());
  TEST(calls.back().m_otherVariant, ());
}

// An offer which no longer applies can't be accepted, e.g. after traffic was turned off.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestAcceptChecksOffer)
{
  Start(RouteSpec());
  uint64_t const routeId = GetRouteId();
  TrafficUpdate();
  auto const offer = GetOffer();
  TEST(offer, ());
  RunOnGui([&]()
  {
    m_session->SetTrafficEnabled(false);
    TEST(!m_session->AcceptFasterRoute(offer->m_id), ());
  });
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::Withdrawn}), ());
  TEST_EQUAL(GetRouteId(), routeId, ());
}

// Picking the other route variant withdraws the offer.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestSwapAlternativeWithdrawsOffer)
{
  RouteSpec spec;
  m_router->Set(RouteBuilder(spec, false /* detour */));
  m_router->SetVariants(nullptr, RouteBuilder(spec, false /* detour */));
  Start(spec);
  TrafficUpdate();
  TEST(GetOffer(), ());
  RunOnGui([this]() { TEST(m_session->SwapActiveAlternative(1), ()); });
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::Withdrawn}), ());
}

// The end of navigation withdraws the offer and cancels a search; a new trip doesn't inherit the holds.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestResetEndsOfferAndHolds)
{
  Start(RouteSpec());
  TrafficUpdate();
  auto offer = GetOffer();
  TEST(offer, ());
  // The driver declines the detour from point 3, then gets another one.
  RunOnGui([&]() { TEST(m_session->DeclineFasterRoute(offer->m_id), ()); });
  RouteSpec other;
  other.m_divergenceIdx = 4;
  other.m_rejoinIdx = 8;
  SetCandidate(other);
  Advance(chrono::minutes(5));
  TrafficUpdate();
  offer = GetOffer();
  TEST(offer, ());
  RunOnGui([this]() { m_session->Reset(); });
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::Declined, Ev::Offered, Ev::Withdrawn}), ());
  RunOnGui([this]() { TEST_EQUAL(m_factoryCalls, 1, ()); });

  // A new trip, in the cool-down of the old one, with the declined detour: it is offered, the holds were the old
  // trip's.
  auto const newTrip = make_shared<TimedSignal>();
  RunOnGui([&]()
  {
    m_built = newTrip;
    m_session->BuildRoute(Checkpoints(PointA(0), PointA(10)), RouterDelegate::kNoTimeout);
  });
  TEST(newTrip->Wait(), ());
  RunOnGui([this]() { TEST(m_session->EnableFollowMode(), ()); });
  DriveTo({0.0, 0.005});
  SetCandidate(RouteSpec());
  Advance(chrono::minutes(1));
  TrafficUpdate();
  TEST_EQUAL(GetEvents().back(), Ev::Offered, ());
  offer = GetOffer();
  TEST(offer, ());
  TEST_EQUAL(offer->m_divergencePoint, PointA(kDivergenceIdx), ());
  RunOnGui([this]()
  {
    TEST_EQUAL(m_factoryCalls, 2, ());
    m_session->Reset();
  });

  // A new trip, in the cool-down of the old one. A search in progress when it ends is cancelled.
  auto const built = make_shared<TimedSignal>();
  RunOnGui([&]()
  {
    m_built = built;
    m_session->BuildRoute(Checkpoints(PointA(0), PointA(10)), RouterDelegate::kNoTimeout);
  });
  TEST(built->Wait(), ());
  RunOnGui([this]() { TEST(m_session->EnableFollowMode(), ()); });
  DriveTo({0.0, 0.005});
  Advance(chrono::minutes(1));
  SetCandidate(RouteSpec(), chrono::milliseconds(300));
  TrafficUpdateNoWait();
  RunOnGui([this]()
  {
    TEST_EQUAL(m_session->GetFasterRouteSearchCountForTesting(), 4, ());
    // The router of the searches was dropped with the trip: a new one searches.
    TEST_EQUAL(m_factoryCalls, 3, ());
    TEST(m_session->IsFasterRouteSearchInFlightForTesting(), ());
    m_session->Reset();
    TEST(!m_session->IsFasterRouteSearchInFlightForTesting(), ());
  });
  this_thread::sleep_for(chrono::milliseconds(400));
  RunOnGui([this]() { TEST_EQUAL(m_session->GetFasterRouteResultCountForTesting(), 3, ()); });
}

// A search which times out calls nothing back: it is forgotten after the timeout, and the searches go on.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestTimedOutSearchIsForgotten)
{
  Start(RouteSpec());
  RunOnGui([this]() { m_session->SetFasterRouteSearchTimeoutForTesting(1); });
  SetCandidate(RouteSpec(), chrono::milliseconds(2000));
  TrafficUpdateNoWait();
  this_thread::sleep_for(chrono::milliseconds(2500));
  RunOnGui([this]()
  {
    TEST(m_session->IsFasterRouteSearchInFlightForTesting(), ());
    TEST_EQUAL(m_session->GetFasterRouteResultCountForTesting(), 0, ());
  });
  // Older than the timeout and the margin: a new search starts (not a restart of the dead one).
  SetCandidate(RouteSpec());
  Advance(chrono::seconds(6));
  TrafficUpdate();
  TEST_EQUAL(m_candidateRouter->GetCalls(), 2, ());
  TEST_EQUAL(GetSearchCount(), 2, ());
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered}), ());
}

// Picking the other variant during the trip makes a new router of the searches, which builds that variant.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestVariantChangeMakesNewSearchRouter)
{
  RouteSpec spec;
  m_router->Set(RouteBuilder(spec, false /* detour */));
  m_router->SetVariants(nullptr, RouteBuilder(spec, false /* detour */));
  Start(spec);
  // The default variant finds the followed route; the other variant, the detour.
  m_candidateRouter->Set(RouteBuilder(spec, false /* detour */));
  m_candidateRouter->SetVariants(RouteBuilder(spec, true /* detour */), nullptr);
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 1, ());
  TEST(GetEvents().empty(), ());
  RunOnGui([this]() { TEST(m_session->SwapActiveAlternative(1), ()); });
  DriveTo({0.0, 0.005});
  Advance(chrono::minutes(3));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 2, ());
  RunOnGui([this]() { TEST_EQUAL(m_factoryCalls, 2, ()); });
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered}), ());
}

// A new route (BuildRoute()) after the user picked the other variant is built in the default variant again, and so
// is the search.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestNewRouteSearchesDefaultVariant)
{
  RouteSpec spec;
  m_router->Set(RouteBuilder(spec, false /* detour */));
  m_router->SetVariants(nullptr, RouteBuilder(spec, false /* detour */));
  m_beforeFollow = [this]() { RunOnGui([this]() { TEST(m_session->SwapActiveAlternative(1), ()); }); };
  Start(spec);
  // The default variant finds the detour; the other one, the followed route.
  m_candidateRouter->SetVariants(RouteBuilder(spec, false /* detour */), nullptr);
  RunOnGui([this]() { TEST(m_session->FollowsOtherVariantForTesting(), ()); });

  auto const newRoute = make_shared<TimedSignal>();
  RunOnGui([&]()
  {
    m_built = newRoute;
    m_session->BuildRoute(Checkpoints(PointA(0), PointA(10)), RouterDelegate::kNoTimeout);
  });
  TEST(newRoute->Wait(), ());
  RunOnGui([this]()
  {
    TEST(!m_session->FollowsOtherVariantForTesting(), ());
    TEST(m_session->EnableFollowMode(), ());
  });
  DriveTo({0.0, 0.005});
  TrafficUpdate();
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered}), ());
}

// Passing a stop withdraws the offer: its route has the old stops.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestPassingStopWithdrawsOffer)
{
  RouteSpec spec;
  spec.m_stops = {2};
  Start(spec);
  TrafficUpdate();
  TEST(GetOffer(), ());
  // Up to the stop at point 2 (the route doesn't match positions beyond the next stop).
  for (double const y : {0.008, 0.011, 0.014, 0.017, 0.0195, 0.01999})
    DriveTo({0.0, y});
  RunOnGui([this]() { TEST_EQUAL(m_session->GetCheckpoints().GetPassedIdx(), 1, ()); });
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::Withdrawn}), ());
}

// Leaving the route while an offer is shown withdraws it.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestLeavingRouteWithdrawsOffer)
{
  Start(RouteSpec());
  TrafficUpdate();
  TEST(GetOffer(), ());
  RunOnGui([this]()
  {
    for (int i = 0; i < 20 && m_session->GetStateForTesting() == SessionState::OnRoute; ++i)
    {
      m2::PointD const pt = {0.01 + 0.0005 * i, 0.006};
      m_session->SetUserCurrentPosition(pt);
      m_session->OnLocationPositionChanged(MakeGpsInfo(pt));
    }
    TEST_EQUAL(m_session->GetStateForTesting(), SessionState::RouteNeedsRebuild, ());
  });
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered, Ev::Withdrawn}), ());
}

// A traffic update doesn't restart a search older than 10 s: it ends, its stale result is dropped, and the next
// traffic update searches again at once.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestOldSearchIsNotRestarted)
{
  Start(RouteSpec());
  SetCandidate(RouteSpec(), chrono::milliseconds(300));
  TrafficUpdateNoWait();
  Advance(chrono::seconds(11));
  TrafficUpdateNoWait();
  WaitForSearch();
  TEST_EQUAL(m_candidateRouter->GetCalls(), 1, ());
  RunOnGui([this]() { TEST_EQUAL(m_session->GetFasterRouteResultCountForTesting(), 1, ()); });
  TEST(GetEvents().empty(), ());
  SetCandidate(RouteSpec());
  Advance(chrono::seconds(1));
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 2, ());
  TEST_EQUAL(GetEvents(), vector<Ev>({Ev::Offered}), ());
}

// No search when less than 10 min are left.
UNIT_CLASS_TEST(FasterRouteSessionTest, TestNoSearchNearFinish)
{
  RouteSpec spec;
  spec.m_segmentSec = 55.0;  // 522 s left.
  Start(spec);
  TrafficUpdate();
  TEST_EQUAL(GetSearchCount(), 0, ());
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
