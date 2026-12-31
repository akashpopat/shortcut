#include "testing/testing.hpp"

#include "routing/routing_tests/tools.hpp"

#include "routing/absent_regions_finder.hpp"
#include "routing/following_info.hpp"
#include "routing/route.hpp"
#include "routing/router.hpp"
#include "routing/routing_callbacks.hpp"
#include "routing/routing_helpers.hpp"
#include "routing/routing_session.hpp"

#include "routing_common/num_mwm_id.hpp"

#include "traffic/iso_time.hpp"
#include "traffic/speed_groups.hpp"
#include "traffic/traffic_info.hpp"

#include "indexer/mwm_set.hpp"

#include "platform/local_country_file.hpp"

#include "platform/location.hpp"

#include "geometry/mercator.hpp"
#include "geometry/point2d.hpp"
#include "geometry/point_with_altitude.hpp"

#include "base/logging.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <initializer_list>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace routing_session_test
{
using namespace routing;
using namespace std;

using chrono::seconds;
using chrono::steady_clock;

vector<m2::PointD> kTestRoute = {{0., 1.}, {0., 1.}, {0., 3.}, {0., 4.}};
vector<m2::PointD> const kTestAltRoute = {{0., 1.}, {0., 1.}, {1., 3.}, {0., 4.}};
vector<Segment> const kTestSegments = {{0, 0, 0, true}, {0, 0, 1, true}, {0, 0, 2, true}};
vector<turns::TurnItem> const kTestTurnsReachOnly = {turns::TurnItem(1, turns::CarDirection::None),
                                                     turns::TurnItem(2, turns::CarDirection::None),
                                                     turns::TurnItem(3, turns::CarDirection::ReachedYourDestination)};
vector<turns::TurnItem> const kTestTurns = {turns::TurnItem(1, turns::CarDirection::None),
                                            turns::TurnItem(2, turns::CarDirection::TurnLeft),
                                            turns::TurnItem(3, turns::CarDirection::ReachedYourDestination)};
vector<double> const kTestTimes = {5.0, 10.0, 15.0};
auto const kRouteBuildingMaxDuration = seconds(30);

void FillSubroutesInfo(Route & route, vector<turns::TurnItem> const & turns = kTestTurnsReachOnly,
                       vector<RouteSegment::RoadNameInfo> const & names = {});

UNIT_TEST(FollowingInfoProvidesRoadShieldsForUnannotatedLink)
{
  Route route;
  route.SetGeometry(kTestRoute.begin(), kTestRoute.end());
  vector<RouteSegment::RoadNameInfo> names(kTestSegments.size());
  names.back() = RouteSegment::RoadNameInfo("Storoveien", "150;Ring 3", "", "", "", true);
  names.back().m_highwayClass = ftypes::HighwayClass::Trunk;
  FillSubroutesInfo(route, kTestTurns, names);

  RoutingSession session;
  session.AssignRouteForTesting(std::move(route), RouterResultCode::NoError);

  FollowingInfo info;
  session.GetRouteFollowingInfo(info);

  TEST_EQUAL(info.m_nextStreetName, "Storoveien", ());
  TEST_EQUAL(info.m_nextStreetShields.m_targetRoadShields.size(), 2, ());
  TEST_EQUAL(info.m_nextStreetShields.m_targetRoadShields[0].m_name, "150", ());
  TEST_EQUAL(info.m_nextStreetShields.m_targetRoadShields[1].m_name, "Ring 3", ());
}

// A listener of the session state doesn't replace the callback, and setting the callback keeps the listeners.
UNIT_TEST(RoutingSession_StateListenersKeepCallback)
{
  RoutingSession session;
  vector<SessionState> callbackStates, listenerStates;
  session.SetChangeSessionStateCallback([&](SessionState, SessionState state) { callbackStates.push_back(state); });
  session.AddChangeSessionStateListener([&](SessionState, SessionState state) { listenerStates.push_back(state); });
  session.SetState(SessionState::RouteBuilding);
  session.SetState(SessionState::RouteBuilding);  // No change.
  session.SetChangeSessionStateCallback([&](SessionState, SessionState state) { callbackStates.push_back(state); });
  session.SetState(SessionState::NoValidRoute);
  TEST_EQUAL(callbackStates, vector<SessionState>({SessionState::RouteBuilding, SessionState::NoValidRoute}), ());
  TEST_EQUAL(listenerStates, vector<SessionState>({SessionState::RouteBuilding, SessionState::NoValidRoute}), ());
}

// Simple router. It returns route given to him on creation.
class DummyRouter : public IRouter
{
private:
  Route m_route;
  RouterResultCode m_code = RouterResultCode::NoError;
  size_t & m_buildCount;

public:
  DummyRouter(size_t & buildCounter, vector<turns::TurnItem> const & turns = kTestTurnsReachOnly)
    : m_buildCount(buildCounter)
  {
    m_route.SetGeometry(kTestRoute.begin(), kTestRoute.end());
    if (!turns.empty())
      FillSubroutesInfo(m_route, turns);
  }

  DummyRouter(Route const & route, RouterResultCode code, size_t & buildCounter)
    : m_route(route)
    , m_code(code)
    , m_buildCount(buildCounter)
  {}

  string GetName() const override { return "dummy"; }
  void ClearState() override {}
  void SetGuides(GuidesTracks && /* guides */) override {}

  RouterResultCode CalculateRoute(Checkpoints const & /* checkpoints */, m2::PointD const & /* startDirection */,
                                  bool /* adjust */, bool /* needAlternatives */, RouterDelegate const & /* delegate */,
                                  RoutesResult & result) override
  {
    ++m_buildCount;
    result.MakeFrom(GetName(), Route(m_route));
    return m_code;
  }

  bool FindClosestProjectionToRoad(m2::PointD const & point, m2::PointD const & direction, double radius,
                                   EdgeProj & proj) override
  {
    return false;
  }
};

// Returns the same route twice: as the active route and as an alternative.
class TwoVariantsRouter : public IRouter
{
public:
  string GetName() const override { return "two_variants"; }
  void ClearState() override {}
  void SetGuides(GuidesTracks && /* guides */) override {}

  RouterResultCode CalculateRoute(Checkpoints const & /* checkpoints */, m2::PointD const & /* startDirection */,
                                  bool /* adjust */, bool /* needAlternatives */, RouterDelegate const & /* delegate */,
                                  RoutesResult & result) override
  {
    Route route;
    route.SetGeometry(kTestRoute.begin(), kTestRoute.end());
    FillSubroutesInfo(route);
    result.MakeFrom(GetName(), Route(route));
    result.m_routes.emplace_back(std::move(static_cast<RouteBase &>(route)));
    return RouterResultCode::NoError;
  }

  bool FindClosestProjectionToRoad(m2::PointD const & /* point */, m2::PointD const & /* direction */,
                                   double /* radius */, EdgeProj & /* proj */) override
  {
    return false;
  }
};

// Router recording whether the session asked for alternative routes.
class AlternativesFlagRouter : public DummyRouter
{
public:
  AlternativesFlagRouter(size_t & buildCounter, vector<bool> & flags) : DummyRouter(buildCounter), m_flags(flags) {}

  RouterResultCode CalculateRoute(Checkpoints const & checkpoints, m2::PointD const & startDirection, bool adjust,
                                  bool needAlternatives, RouterDelegate const & delegate,
                                  RoutesResult & result) override
  {
    m_flags.push_back(needAlternatives);
    return DummyRouter::CalculateRoute(checkpoints, startDirection, adjust, needAlternatives, delegate, result);
  }

private:
  vector<bool> & m_flags;
};

// Router returning two route variants and counting the "user picked the other one" notifications.
class AltRoutesRouter : public IRouter
{
public:
  explicit AltRoutesRouter(size_t & swapCount) : m_swapCount(swapCount) {}

  string GetName() const override { return "alt routes"; }
  void ClearState() override {}
  void SetGuides(GuidesTracks && /* guides */) override {}
  void SwapAltRouteToActive() override { ++m_swapCount; }

  RouterResultCode CalculateRoute(Checkpoints const & /* checkpoints */, m2::PointD const & /* startDirection */,
                                  bool /* adjust */, bool /* needAlternatives */, RouterDelegate const & /* delegate */,
                                  RoutesResult & result) override
  {
    Route active;
    active.SetGeometry(kTestRoute.begin(), kTestRoute.end());
    FillSubroutesInfo(active);
    result.MakeFrom(GetName(), std::move(active));

    Route alt;
    alt.SetGeometry(kTestAltRoute.begin(), kTestAltRoute.end());
    FillSubroutesInfo(alt);
    result.m_routes.emplace_back(std::move(static_cast<RouteBase &>(alt)));
    return RouterResultCode::NoError;
  }

  bool FindClosestProjectionToRoad(m2::PointD const & point, m2::PointD const & direction, double radius,
                                   EdgeProj & proj) override
  {
    return false;
  }

private:
  size_t & m_swapCount;
};

// Router which every next call of CalculateRoute() method return different return codes.
class ReturnCodesRouter : public IRouter
{
public:
  ReturnCodesRouter(initializer_list<RouterResultCode> const & returnCodes, vector<m2::PointD> const & route)
    : m_returnCodes(returnCodes)
    , m_route(route)
  {}

  // IRouter overrides:
  string GetName() const override { return "return codes router"; }
  void ClearState() override {}
  void SetGuides(GuidesTracks && /* guides */) override {}

  RouterResultCode CalculateRoute(Checkpoints const & /* checkpoints */, m2::PointD const & /* startDirection */,
                                  bool /* adjust */, bool /* needAlternatives */, RouterDelegate const & /* delegate */,
                                  RoutesResult & result) override
  {
    TEST_LESS(m_returnCodesIdx, m_returnCodes.size(), ());
    Route route;
    route.SetGeometry(m_route.begin(), m_route.end());
    FillSubroutesInfo(route);
    result.MakeFrom(GetName(), std::move(route));
    return m_returnCodes[m_returnCodesIdx++];
  }

  bool FindClosestProjectionToRoad(m2::PointD const & point, m2::PointD const & direction, double radius,
                                   EdgeProj & proj) override
  {
    return false;
  }

private:
  vector<RouterResultCode> m_returnCodes;
  vector<m2::PointD> m_route;
  size_t m_returnCodesIdx = 0;
};

class TimedSignal
{
public:
  TimedSignal() : m_flag(false) {}
  void Signal()
  {
    lock_guard<mutex> guard(m_waitingMutex);
    m_flag = true;
    m_cv.notify_one();
  }

  bool WaitUntil(steady_clock::time_point const & time)
  {
    unique_lock<mutex> lock(m_waitingMutex);
    m_cv.wait_until(lock, time, [this, &time] { return m_flag || steady_clock::now() > time; });
    return m_flag;
  }

private:
  mutex m_waitingMutex;
  condition_variable m_cv;
  bool m_flag;
};

/// \brief This class is developed to test callback on RoutingSession::m_state changing.
/// An new instance of the class should be constructed for every new test.
class SessionStateTest
{
public:
  SessionStateTest(initializer_list<SessionState> expectedStates, RoutingSession & routingSession)
    : m_expectedStates(expectedStates)
    , m_session(routingSession)
  {
    for (size_t i = 1; i < expectedStates.size(); ++i)
    {
      // Note. Change session state callback is called only if the state is change.
      if (m_expectedStates[i - 1] != m_expectedStates[i])
        ++m_expectedNumberOfStateChanging;
    }

    TimedSignal timedSignal;
    GetPlatform().RunTask(Platform::Thread::Gui, [this, &timedSignal]()
    {
      m_session.SetChangeSessionStateCallback([this](SessionState previous, SessionState current)
      { TestChangeSessionStateCallbackCall(previous, current); });
      timedSignal.Signal();
    });
    TEST(timedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Callback is not set."));
  }

  ~SessionStateTest()
  {
    TEST_EQUAL(m_numberOfTestCalls, m_expectedNumberOfStateChanging,
               ("Wrong number of calls of SetState() callback.", m_expectedStates));
    TimedSignal timedSignal;
    GetPlatform().RunTask(Platform::Thread::Gui, [this, &timedSignal]()
    {
      m_session.SetChangeSessionStateCallback(nullptr);
      timedSignal.Signal();
    });
    TEST(timedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Callback is not set."));
  }

private:
  void TestChangeSessionStateCallbackCall(SessionState previous, SessionState current)
  {
    TEST_LESS(m_numberOfTestCalls + 1, m_expectedStates.size(),
              ("Too many calls of the method. previous:", previous, ", current:", current));
    TEST_EQUAL(previous, m_expectedStates[m_numberOfTestCalls], (previous, current));
    TEST_EQUAL(current, m_expectedStates[m_numberOfTestCalls + 1], (previous, current));

    ++m_numberOfTestCalls;
  }

  size_t m_numberOfTestCalls = 0;
  vector<SessionState> const m_expectedStates;
  size_t m_expectedNumberOfStateChanging = 0;
  RoutingSession & m_session;
};

void FillSubroutesInfo(Route & route, vector<turns::TurnItem> const & turns /* = kTestTurnsReachOnly */,
                       vector<RouteSegment::RoadNameInfo> const & names /* = {} */)
{
  // Build segments from the route's actual polyline points (not the global kTestRoute) so segments
  // are consistent with the followed polyline. This matters because RouteBase no longer stores
  // the polyline: promoting a sliced RouteBase back to a Route reconstructs the FollowedPolyline
  // from segments (subroute.front().GetStart() + each segment's junction).
  auto const & polyPts = route.GetPoly().GetPoints();

  vector<geometry::PointWithAltitude> junctions;
  for (auto const & point : polyPts)
    junctions.emplace_back(point, geometry::kDefaultAltitudeMeters);

  vector<RouteSegment> segmentInfo;
  RouteSegmentsFrom(kTestSegments, polyPts, turns, names, segmentInfo);
  FillSegmentInfo(kTestTimes, segmentInfo);
  route.SetRouteSegments(std::move(segmentInfo));
  route.SetSubroutes(vector<Route::SubrouteAttrs>(
      {Route::SubrouteAttrs(junctions.front(), junctions.back(), 0, kTestSegments.size())}));
}

void TestMovingByUpdatingLat(SessionStateTest const & sessionState, vector<double> const & lats,
                             location::GpsInfo const & info, RoutingSession & session)
{
  location::GpsInfo uptInfo(info);
  TimedSignal signal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&session, &signal, &lats, &uptInfo]()
  {
    for (auto const lat : lats)
    {
      uptInfo.m_latitude = lat;
      session.OnLocationPositionChanged(uptInfo);
    }

    signal.Signal();
  });
  TEST(signal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Along route moving timeout."));
}

void TestLeavingRoute(RoutingSession & session, location::GpsInfo const & info)
{
  vector<double> const latitudes = {0.0,    -0.001, -0.002, -0.003, -0.004, -0.005,
                                    -0.006, -0.007, -0.008, -0.009, -0.01,  -0.011};
  SessionStateTest sessionStateTest({SessionState::OnRoute, SessionState::RouteNeedsRebuild}, session);
  TestMovingByUpdatingLat(sessionStateTest, latitudes, info, session);
}

UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestRouteBuilding)
{
  // Multithreading synchronization note. |counter| and |session| are constructed on the main thread,
  // then used on gui thread and then if timeout in timedSignal.WaitUntil() is not reached,
  // |counter| is used again.
  TimedSignal timedSignal;
  size_t counter = 0;

  GetPlatform().RunTask(Platform::Thread::Gui, [&timedSignal, &counter, this]()
  {
    InitRoutingSession();

    m_session->SetRouter(unique_ptr<DummyRouter>(new DummyRouter(counter, {})), nullptr);
    m_session->SetRoutingCallbacks([&timedSignal](RoutesResult const &, RouterResultCode)
    {
      LOG(LINFO, ("Ready"));
      timedSignal.Signal();
    }, nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */);
    m_session->BuildRoute(Checkpoints(kTestRoute.front(), kTestRoute.back()), RouterDelegate::kNoTimeout);
  });

  // Manual check of the routeBuilding mutex to avoid spurious results.
  TEST(timedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));
  TEST_EQUAL(counter, 1, ());
}

// Test on route rebuilding when current position moving from the route. Each next position
// is farther from the route then previous one.
UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestRouteRebuildingMovingAway)
{
  location::GpsInfo info;
  size_t counter = 0;

  TimedSignal alongTimedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&alongTimedSignal, this, &counter]()
  {
    InitRoutingSession();

    m_session->SetRouter(make_unique<DummyRouter>(counter), nullptr);

    // Go along the route.
    m_session->SetRoutingCallbacks([&alongTimedSignal](RoutesResult const &, RouterResultCode)
    { alongTimedSignal.Signal(); }, nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                   nullptr /* removeRouteCallback */);
    m_session->BuildRoute(Checkpoints(kTestRoute.front(), kTestRoute.back()),
                          RouterDelegate::RouterDelegate::kNoTimeout);
  });
  TEST(alongTimedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));
  TEST_EQUAL(counter, 1, ());

  {
    SessionStateTest sessionStateTest({SessionState::RouteNotStarted, SessionState::OnRoute,
                                       SessionState::RouteBuilding, SessionState::RouteNotStarted},
                                      *m_session);
    TimedSignal oppositeTimedSignal;
    GetPlatform().RunTask(Platform::Thread::Gui, [&oppositeTimedSignal, &info, this]()
    {
      info.m_horizontalAccuracy = 0.01;
      info.m_verticalAccuracy = 0.01;
      info.m_longitude = 0.;
      info.m_latitude = 1.;
      SessionState code = SessionState::NoValidRoute;

      {
        while (info.m_latitude < kTestRoute.back().y)
        {
          code = m_session->OnLocationPositionChanged(info);
          TEST_EQUAL(code, SessionState::OnRoute, ());
          info.m_latitude += 0.01;
        }
      }

      // Rebuild route and go in opposite direction. So initiate a route rebuilding flag.
      m_session->SetRoutingCallbacks([&oppositeTimedSignal](RoutesResult const &, RouterResultCode)
      { oppositeTimedSignal.Signal(); }, nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                     nullptr /* removeRouteCallback */);
      {
        m_session->BuildRoute(Checkpoints(kTestRoute.front(), kTestRoute.back()), RouterDelegate::kNoTimeout);
      }
    });
    TEST(oppositeTimedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));
  }

  // Going away from route to set rebuilding flag.
  TimedSignal checkTimedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&checkTimedSignal, &info, this]()
  {
    info.m_longitude = 0.;
    info.m_latitude = 1.;
    info.m_speed = measurement_utils::KmphToMps(60);
    SessionState code = SessionState::NoValidRoute;
    for (size_t i = 0; i < 10; ++i)
    {
      code = m_session->OnLocationPositionChanged(info);
      info.m_latitude -= 0.1;
    }
    TEST_EQUAL(code, SessionState::RouteNeedsRebuild, ());
    checkTimedSignal.Signal();
  });
  TEST(checkTimedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not rebuilt."));
}

// Test on route rebuilding when current position moving to the route starting far from the route.
// Each next position is closer to the route then previous one but is not covered by route matching passage.
UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestRouteRebuildingMovingToRoute)
{
  location::GpsInfo info;
  size_t counter = 0;

  TimedSignal alongTimedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&alongTimedSignal, this, &counter]()
  {
    InitRoutingSession();

    m_session->SetRouter(make_unique<DummyRouter>(counter), nullptr);

    m_session->SetRoutingCallbacks([&alongTimedSignal](RoutesResult const &, RouterResultCode)
    { alongTimedSignal.Signal(); }, nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                   nullptr /* removeRouteCallback */);
    m_session->BuildRoute(Checkpoints(kTestRoute.front(), kTestRoute.back()), RouterDelegate::kNoTimeout);
  });
  TEST(alongTimedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));
  TEST_EQUAL(counter, 1, ());

  // Going starting far from the route and moving to the route but rebuild flag still is set.
  {
    SessionStateTest sessionStateTest({SessionState::RouteNotStarted, SessionState::RouteNeedsRebuild}, *m_session);
    TimedSignal checkTimedSignalAway;
    GetPlatform().RunTask(Platform::Thread::Gui, [&checkTimedSignalAway, &info, this]()
    {
      info.m_longitude = 0.0;
      info.m_latitude = 0.0;
      info.m_speed = measurement_utils::KmphToMps(60);
      SessionState code = SessionState::NoValidRoute;
      {
        for (size_t i = 0; i < 8; ++i)
        {
          code = m_session->OnLocationPositionChanged(info);
          info.m_latitude += 0.1;
        }
      }
      TEST_EQUAL(code, SessionState::RouteNeedsRebuild, ());
      checkTimedSignalAway.Signal();
    });
    TEST(checkTimedSignalAway.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not rebuilt."));
  }
}

UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestFollowRouteFlagPersistence)
{
  location::GpsInfo info;
  size_t counter = 0;

  TimedSignal alongTimedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&alongTimedSignal, this, &counter]()
  {
    InitRoutingSession();

    m_session->SetRouter(make_unique<DummyRouter>(counter, kTestTurns), nullptr);

    // Go along the route.
    m_session->SetRoutingCallbacks([&alongTimedSignal](RoutesResult const &, RouterResultCode)
    { alongTimedSignal.Signal(); }, nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                   nullptr /* removeRouteCallback */);
    m_session->BuildRoute(Checkpoints(kTestRoute.front(), kTestRoute.back()), RouterDelegate::kNoTimeout);
  });
  TEST(alongTimedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));
  TEST_EQUAL(m_onNewTurnCallbackCounter, 0, ());

  TimedSignal oppositeTimedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&oppositeTimedSignal, &info, this, &counter]()
  {
    TEST(!m_session->IsFollowing(), ());
    m_session->EnableFollowMode();
    TEST(m_session->IsFollowing(), ());

    info.m_horizontalAccuracy = 0.01;
    info.m_verticalAccuracy = 0.01;
    info.m_longitude = 0.;
    info.m_latitude = 1.;
    while (info.m_latitude < kTestRoute.back().y)
    {
      m_session->OnLocationPositionChanged(info);
      TEST(m_session->IsOnRoute(), ());
      TEST(m_session->IsFollowing(), ());
      info.m_latitude += 0.01;
    }
    TEST_EQUAL(counter, 1, ());

    // Rebuild route and go in opposite direction. So initiate a route rebuilding flag.
    m_session->SetRoutingCallbacks([&oppositeTimedSignal](RoutesResult const &, RouterResultCode)
    { oppositeTimedSignal.Signal(); }, nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                   nullptr /* removeRouteCallback */);
    m_session->BuildRoute(Checkpoints(kTestRoute.front(), kTestRoute.back()), RouterDelegate::kNoTimeout);
  });
  TEST(oppositeTimedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));
  TEST_EQUAL(m_onNewTurnCallbackCounter, 1, ());

  TimedSignal rebuildTimedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&rebuildTimedSignal, &info, this]
  {
    // Manual route building resets the following flag.
    TEST(!m_session->IsFollowing(), ());
    m_session->EnableFollowMode();
    TEST(m_session->IsFollowing(), ());
    info.m_longitude = 0.;
    info.m_latitude = 1.;
    info.m_speed = measurement_utils::KmphToMps(60);
    SessionState code = SessionState::NoValidRoute;
    for (size_t i = 0; i < 10; ++i)
    {
      code = m_session->OnLocationPositionChanged(info);
      info.m_latitude -= 0.1;
    }
    TEST_EQUAL(code, SessionState::RouteNeedsRebuild, ());
    TEST(m_session->IsFollowing(), ());

    m_session->RebuildRoute(kTestRoute.front(), [&rebuildTimedSignal](RoutesResult const &, RouterResultCode)
    { rebuildTimedSignal.Signal(); }, nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */,
                            RouterDelegate::kNoTimeout, SessionState::RouteBuilding, false /* adjust */);
  });
  TEST(rebuildTimedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));
  TEST_EQUAL(m_onNewTurnCallbackCounter, 1, ());

  TimedSignal checkTimedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&checkTimedSignal, this]
  {
    TEST(m_session->IsFollowing(), ());
    checkTimedSignal.Signal();
  });
  TEST(checkTimedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route checking timeout."));
  TEST_EQUAL(m_onNewTurnCallbackCounter, 1, ());
}

UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestFollowingTurnIdentityAdvancesWhenLocationSkipsTurnSegment)
{
  vector<m2::PointD> const routePoints =
      {{0.0, 0.0}, {0.0, 0.01}, {0.0, 0.02}, {0.0, 0.03}, {0.0, 0.04}, {0.0, 0.05}};
  vector<turns::TurnItem> const turns = {
      {1, turns::CarDirection::None},
      {2, turns::CarDirection::None},
      {3, turns::CarDirection::TurnLeft},
      {4, turns::CarDirection::TurnRight},
      {5, turns::CarDirection::ReachedYourDestination}};

  TimedSignal routeBuiltSignal;
  size_t buildCounter = 0;
  GetPlatform().RunTask(Platform::Thread::Gui, [&, this]()
  {
    InitRoutingSession();

    Route masterRoute;
    masterRoute.SetGeometry(routePoints.begin(), routePoints.end());
    vector<RouteSegment> routeSegments;
    RouteSegmentsFrom({}, routePoints, turns, {}, routeSegments);
    FillSegmentInfo({1.0, 2.0, 3.0, 4.0, 5.0}, routeSegments);
    masterRoute.SetRouteSegments(std::move(routeSegments));
    masterRoute.SetSubroutes(vector<Route::SubrouteAttrs>{Route::SubrouteAttrs(
        geometry::PointWithAltitude(routePoints.front(), geometry::kDefaultAltitudeMeters),
        geometry::PointWithAltitude(routePoints.back(), geometry::kDefaultAltitudeMeters), 0, routePoints.size() - 1)});

    m_session->SetRouter(make_unique<DummyRouter>(masterRoute, RouterResultCode::NoError, buildCounter), nullptr);
    m_session->SetRoutingCallbacks([&routeBuiltSignal](RoutesResult const &, RouterResultCode)
    { routeBuiltSignal.Signal(); }, nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                   nullptr /* removeRouteCallback */);
    m_session->BuildRoute(Checkpoints(routePoints.front(), routePoints.back()), RouterDelegate::kNoTimeout);
  });
  TEST(routeBuiltSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));

  FollowingInfo beforeTurn;
  FollowingInfo afterTurn;
  TimedSignal turnPassedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&, this]()
  {
    TEST(m_session->EnableFollowMode(), ());

    location::GpsInfo info;
    info.m_latitude = mercator::YToLat(0.001);
    info.m_longitude = mercator::XToLon(0.0);
    info.m_horizontalAccuracy = 2.0;
    info.m_speed = 10.0;
    m_session->OnLocationPositionChanged(info);
    m_session->GetRouteFollowingInfo(beforeTurn);

    info.m_latitude = mercator::YToLat(0.039);
    m_session->OnLocationPositionChanged(info);
    m_session->GetRouteFollowingInfo(afterTurn);
    turnPassedSignal.Signal();
  });
  TEST(turnPassedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Turn was not passed."));

  TEST_NOT_EQUAL(beforeTurn.m_routeId, 0, ());
  TEST_EQUAL(beforeTurn.m_turnIndex, 3, ());
  TEST_EQUAL(beforeTurn.m_turn, turns::CarDirection::TurnLeft, ());
  TEST_EQUAL(afterTurn.m_routeId, beforeTurn.m_routeId, ());
  TEST_EQUAL(afterTurn.m_turnIndex, 4, ());
  TEST_EQUAL(afterTurn.m_turn, turns::CarDirection::TurnRight, ());
}

UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestRoundaboutEntranceUsesExitRoadInfo)
{
  vector<m2::PointD> const routePoints = {{0.0, 0.0},   {0.0, 0.0},   {0.0, 0.001},
                                           {0.0, 0.002}, {0.0, 0.003}, {0.0, 0.004},
                                           {0.0, 0.005}};
  vector<turns::TurnItem> const turns = {
      {1, turns::CarDirection::None},
      {2, turns::CarDirection::EnterRoundAbout, 3},
      {3, turns::CarDirection::None},
      {4, turns::CarDirection::LeaveRoundAbout, 3},
      {5, turns::CarDirection::None},
      {6, turns::CarDirection::ReachedYourDestination}};
  vector<RouteSegment::RoadNameInfo> const names = {
      {"Incoming Road"},
      {"Incoming Road"},
      {"Sinsenkrysset"},
      {"Sinsenkrysset"},
      {"Ring 3", "150", "67", "E6", "Smestad", true},
      {"Ring 3"}};

  TimedSignal routeBuiltSignal;
  size_t buildCounter = 0;
  GetPlatform().RunTask(Platform::Thread::Gui, [&, this]()
  {
    InitRoutingSession();

    Route masterRoute;
    masterRoute.SetGeometry(routePoints.begin(), routePoints.end());
    vector<RouteSegment> routeSegments;
    RouteSegmentsFrom({}, routePoints, turns, names, routeSegments);
    FillSegmentInfo({1.0, 2.0, 3.0, 4.0, 5.0, 6.0}, routeSegments);
    masterRoute.SetRouteSegments(std::move(routeSegments));
    masterRoute.SetSubroutes(vector<Route::SubrouteAttrs>{Route::SubrouteAttrs(
        geometry::PointWithAltitude(routePoints.front(), geometry::kDefaultAltitudeMeters),
        geometry::PointWithAltitude(routePoints.back(), geometry::kDefaultAltitudeMeters), 0, routePoints.size() - 1)});

    m_session->SetRouter(make_unique<DummyRouter>(masterRoute, RouterResultCode::NoError, buildCounter), nullptr);
    m_session->SetRoutingCallbacks([&routeBuiltSignal](RoutesResult const &, RouterResultCode)
    { routeBuiltSignal.Signal(); }, nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                   nullptr /* removeRouteCallback */);
    m_session->BuildRoute(Checkpoints(routePoints.front(), routePoints.back()), RouterDelegate::kNoTimeout);
  });
  TEST(routeBuiltSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));

  FollowingInfo followingInfoInCallback;
  bool callbackCalled = false;
  TimedSignal turnPassedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&, this]()
  {
    TEST(m_session->EnableFollowMode(), ());
    m_session->SetTurnNotificationsUnits(measurement_utils::Units::Metric);

    location::GpsInfo info;
    info.m_latitude = mercator::YToLat(0.0009);
    info.m_longitude = mercator::XToLon(0.0);
    info.m_horizontalAccuracy = 2.0;
    info.m_speed = 10.0;
    m_session->OnLocationPositionChanged(info);

    vector<string> notifications;
    m_session->GenerateNotifications(notifications, false /* announceStreets */);

    FollowingInfo beforeEntrance;
    m_session->GetRouteFollowingInfo(beforeEntrance);
    TEST_EQUAL(beforeEntrance.m_turn, turns::CarDirection::EnterRoundAbout, ());
    TEST_EQUAL(beforeEntrance.m_currentStep, 1, ());
    TEST_EQUAL(beforeEntrance.m_nextStreetName, "Sinsenkrysset", ());
    TEST_EQUAL(beforeEntrance.m_nextRoadInfo.m_name, "Ring 3", ());
    TEST_EQUAL(beforeEntrance.m_nextRoadInfo.m_ref, "150", ());
    TEST_EQUAL(beforeEntrance.m_nextRoadInfo.m_junctionRef, "67", ());
    TEST_EQUAL(beforeEntrance.m_nextRoadInfo.m_destinationRef, "E6", ());
    TEST_EQUAL(beforeEntrance.m_nextRoadInfo.m_destination, "Smestad", ());
    TEST(beforeEntrance.m_nextRoadInfo.m_isLink, ());

    followingInfoInCallback = beforeEntrance;

    m_session->SetOnNewTurnCallback([&, this]()
    {
      callbackCalled = true;
      m_session->GetRouteFollowingInfo(followingInfoInCallback);
    });

    info.m_latitude = mercator::YToLat(0.0011);
    m_session->OnLocationPositionChanged(info);
    turnPassedSignal.Signal();
  });
  TEST(turnPassedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Turn was not passed."));

  TEST(callbackCalled, ());
  TEST_EQUAL(followingInfoInCallback.m_turn, turns::CarDirection::LeaveRoundAbout, ());
  TEST_EQUAL(followingInfoInCallback.m_currentStep, 1, ());
  TEST_EQUAL(followingInfoInCallback.m_nextRoadInfo.m_name, "Ring 3", ());
  TEST_EQUAL(followingInfoInCallback.m_nextRoadInfo.m_junctionRef, "67", ());
  TEST_EQUAL(followingInfoInCallback.m_nextRoadInfo.m_destination, "Smestad", ());
}

UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestFollowingInfoReferencesRouteSteps)
{
  vector<m2::PointD> const routePoints = {{0.0, 0.0},   {0.0, 0.0},   {0.0, 0.001}, {0.0, 0.002},
                                           {0.0, 0.003}, {0.0, 0.004}, {0.0, 0.005}, {0.0, 0.010}};
  vector<turns::TurnItem> const turns = {
      {1, turns::CarDirection::None},
      {2, turns::CarDirection::TurnLeft},
      {3, turns::CarDirection::EnterRoundAbout, 2},
      {4, turns::CarDirection::None},
      {5, turns::CarDirection::LeaveRoundAbout, 2},
      {6, turns::CarDirection::None},
      {7, turns::CarDirection::ReachedYourDestination}};
  vector<RouteSegment::RoadNameInfo> const names = {
      {"Incoming Road"},
      {"Incoming Road"},
      {"Main Street"},
      {"Sinsenkrysset"},
      {"Sinsenkrysset"},
      {"Ring 3", "150", "67", "E6", "Smestad", true},
      {"Ring 3"}};

  TimedSignal routeBuiltSignal;
  size_t buildCounter = 0;
  GetPlatform().RunTask(Platform::Thread::Gui, [&, this]()
  {
    InitRoutingSession();

    Route masterRoute;
    masterRoute.SetGeometry(routePoints.begin(), routePoints.end());
    vector<RouteSegment> routeSegments;
    RouteSegmentsFrom({}, routePoints, turns, names, routeSegments);
    FillSegmentInfo({1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0}, routeSegments);
    masterRoute.SetRouteSegments(std::move(routeSegments));
    masterRoute.SetSubroutes(vector<Route::SubrouteAttrs>{Route::SubrouteAttrs(
        geometry::PointWithAltitude(routePoints.front(), geometry::kDefaultAltitudeMeters),
        geometry::PointWithAltitude(routePoints.back(), geometry::kDefaultAltitudeMeters), 0, routePoints.size() - 1)});

    m_session->SetRouter(make_unique<DummyRouter>(masterRoute, RouterResultCode::NoError, buildCounter), nullptr);
    m_session->SetRoutingCallbacks([&routeBuiltSignal](RoutesResult const &, RouterResultCode)
    { routeBuiltSignal.Signal(); }, nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                   nullptr /* removeRouteCallback */);
    m_session->BuildRoute(Checkpoints(routePoints.front(), routePoints.back()), RouterDelegate::kNoTimeout);
  });
  TEST(routeBuiltSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));

  vector<RouteStepInfo> steps;
  vector<uint32_t> followingTurnIndexes;
  vector<optional<uint32_t>> currentSteps;
  vector<optional<uint32_t>> nextSteps;
  TimedSignal routeFollowedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&, this]()
  {
    TEST(m_session->EnableFollowMode(), ());
    auto const routePlan = m_session->GetRoutePlan("en");
    if (routePlan)
      steps = routePlan->m_steps;

    location::GpsInfo info;
    info.m_longitude = mercator::XToLon(0.0);
    info.m_horizontalAccuracy = 2.0;
    info.m_speed = 10.0;
    for (double const y : {0.0009, 0.0011, 0.0031, 0.0051})
    {
      info.m_latitude = mercator::YToLat(y);
      m_session->OnLocationPositionChanged(info);
      FollowingInfo followingInfo;
      m_session->GetRouteFollowingInfo(followingInfo);
      followingTurnIndexes.push_back(followingInfo.m_turnIndex);
      currentSteps.push_back(followingInfo.m_currentStep);
      nextSteps.push_back(followingInfo.m_nextStep);
    }
    routeFollowedSignal.Signal();
  });
  TEST(routeFollowedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not followed."));

  TEST_EQUAL(steps.size(), 3, ());
  TEST_EQUAL(steps[0].m_index, 1, ());
  TEST_EQUAL(steps[0].m_sequence, 1, ());
  TEST_EQUAL(steps[0].m_turn, turns::CarDirection::TurnLeft, ());
  TEST_EQUAL(steps[0].m_toRoad.m_name, "Main Street", ());
  TEST_EQUAL(steps[1].m_index, 4, ());
  TEST_EQUAL(steps[1].m_sequence, 2, ());
  TEST_EQUAL(steps[1].m_turn, turns::CarDirection::LeaveRoundAbout, ());
  TEST_EQUAL(steps[1].m_exitNum, 2, ());
  TEST_EQUAL(steps[1].m_toRoad.m_name, "Ring 3", ());
  TEST_EQUAL(steps[1].m_toRoad.m_ref, "150", ());
  TEST_EQUAL(steps[1].m_toRoad.m_junctionRef, "67", ());
  TEST_EQUAL(steps[1].m_toRoad.m_destinationRef, "E6", ());
  TEST_EQUAL(steps[1].m_toRoad.m_destination, "Smestad", ());
  TEST(steps[1].m_toRoad.m_isLink, ());
  TEST_EQUAL(steps[2].m_index, 6, ());
  TEST_EQUAL(steps[2].m_sequence, 3, ());
  TEST_EQUAL(steps[2].m_turn, turns::CarDirection::ReachedYourDestination, ());

  vector<uint32_t> const expectedFollowingTurnIndexes = {2, 3, 5, 7};
  vector<optional<uint32_t>> const expectedCurrentSteps = {1, 2, 2, 3};
  vector<optional<uint32_t>> const expectedNextSteps = {2, nullopt, nullopt, nullopt};
  TEST_EQUAL(followingTurnIndexes, expectedFollowingTurnIndexes, ());
  for (size_t i = 0; i < expectedFollowingTurnIndexes.size(); ++i)
  {
    TEST_EQUAL(currentSteps[i], expectedCurrentSteps[i], (i));
    TEST_EQUAL(nextSteps[i], expectedNextSteps[i], (i));
  }
}

UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestRouteStepsKeepRoundaboutEntranceWhenRouteEndsOnRing)
{
  vector<m2::PointD> const routePoints = {{0.0, 0.0},   {0.0, 0.0},   {0.0, 0.001}, {0.0, 0.002},
                                           {0.0, 0.003}, {0.0, 0.004}, {0.0, 0.005}};
  vector<turns::TurnItem> const turns = {{1, turns::CarDirection::None},
                                         {2, turns::CarDirection::TurnLeft},
                                         {3, turns::CarDirection::EnterRoundAbout, 1},
                                         {4, turns::CarDirection::None},
                                         {5, turns::CarDirection::None},
                                         {6, turns::CarDirection::ReachedYourDestination}};
  vector<RouteSegment::RoadNameInfo> const names = {{"Incoming Road"}, {"Incoming Road"}, {"Main Street"},
                                                    {"Sinsenkrysset"}, {"Sinsenkrysset"}, {"Sinsenkrysset"}};

  TimedSignal routeBuiltSignal;
  size_t buildCounter = 0;
  GetPlatform().RunTask(Platform::Thread::Gui, [&, this]()
  {
    InitRoutingSession();

    Route masterRoute;
    masterRoute.SetGeometry(routePoints.begin(), routePoints.end());
    vector<RouteSegment> routeSegments;
    RouteSegmentsFrom({}, routePoints, turns, names, routeSegments);
    FillSegmentInfo({1.0, 2.0, 3.0, 4.0, 5.0, 6.0}, routeSegments);
    masterRoute.SetRouteSegments(std::move(routeSegments));
    masterRoute.SetSubroutes(vector<Route::SubrouteAttrs>{Route::SubrouteAttrs(
        geometry::PointWithAltitude(routePoints.front(), geometry::kDefaultAltitudeMeters),
        geometry::PointWithAltitude(routePoints.back(), geometry::kDefaultAltitudeMeters), 0, routePoints.size() - 1)});

    m_session->SetRouter(make_unique<DummyRouter>(masterRoute, RouterResultCode::NoError, buildCounter), nullptr);
    m_session->SetRoutingCallbacks([&routeBuiltSignal](RoutesResult const &, RouterResultCode)
    { routeBuiltSignal.Signal(); }, nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                   nullptr /* removeRouteCallback */);
    m_session->BuildRoute(Checkpoints(routePoints.front(), routePoints.back()), RouterDelegate::kNoTimeout);
  });
  TEST(routeBuiltSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));

  vector<RouteStepInfo> steps;
  TimedSignal stepsSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&, this]()
  {
    auto const routePlan = m_session->GetRoutePlan("en");
    if (routePlan)
      steps = routePlan->m_steps;
    stepsSignal.Signal();
  });
  TEST(stepsSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Steps were not read."));

  TEST_EQUAL(steps.size(), 3, ());
  TEST_EQUAL(steps[0].m_index, 1, ());
  TEST_EQUAL(steps[0].m_turn, turns::CarDirection::TurnLeft, ());
  TEST_EQUAL(steps[1].m_index, 2, ());
  TEST_EQUAL(steps[1].m_turn, turns::CarDirection::EnterRoundAbout, ());
  TEST_EQUAL(steps[2].m_index, 5, ());
  TEST_EQUAL(steps[2].m_turn, turns::CarDirection::ReachedYourDestination, ());
}

UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestFollowRoutePercentTest)
{
  TimedSignal alongTimedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&alongTimedSignal, this]()
  {
    InitRoutingSession();

    size_t counter = 0;
    m_session->SetRouter(make_unique<DummyRouter>(counter), nullptr);

    // Get completion percent of unexisted route.
    TEST_EQUAL(m_session->GetCompletionPercent(), 0, (m_session->GetCompletionPercent()));
    // Go along the route.
    m_session->SetRoutingCallbacks([&alongTimedSignal](RoutesResult const &, RouterResultCode)
    { alongTimedSignal.Signal(); }, nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                   nullptr /* removeRouteCallback */);
    m_session->BuildRoute(Checkpoints(kTestRoute.front(), kTestRoute.back()), RouterDelegate::kNoTimeout);
  });
  TEST(alongTimedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));

  TimedSignal checkTimedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&checkTimedSignal, this]
  {
    // Get completion percent of unstarted route.
    TEST_EQUAL(m_session->GetCompletionPercent(), 0, (m_session->GetCompletionPercent()));

    location::GpsInfo info;
    info.m_horizontalAccuracy = 0.01;
    info.m_verticalAccuracy = 0.01;

    // Go through the route.
    info.m_longitude = 0.;
    info.m_latitude = 1.;
    m_session->OnLocationPositionChanged(info);
    TEST(AlmostEqualAbs(m_session->GetCompletionPercent(), 0., 0.5), (m_session->GetCompletionPercent()));

    info.m_longitude = 0.;
    info.m_latitude = 2.;
    m_session->OnLocationPositionChanged(info);
    TEST(AlmostEqualAbs(m_session->GetCompletionPercent(), 33.3, 0.5), (m_session->GetCompletionPercent()));

    info.m_longitude = 0.;
    info.m_latitude = 3.;
    m_session->OnLocationPositionChanged(info);
    TEST(AlmostEqualAbs(m_session->GetCompletionPercent(), 66.6, 0.5), (m_session->GetCompletionPercent()));

    info.m_longitude = 0.;
    info.m_latitude = 3.99;
    m_session->OnLocationPositionChanged(info);
    TEST(AlmostEqualAbs(m_session->GetCompletionPercent(), 100., 0.5), (m_session->GetCompletionPercent()));
    checkTimedSignal.Signal();
  });
  TEST(checkTimedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route checking timeout."));
}

UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestRouteRebuildingError)
{
  vector<m2::PointD> const kRoute = {{0.0, 0.001}, {0.0, 0.002}, {0.0, 0.003}, {0.0, 0.004}};
  // Creation RoutingSession.
  TimedSignal createTimedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [this, &kRoute, &createTimedSignal]()
  {
    InitRoutingSession();
    unique_ptr<ReturnCodesRouter> router = make_unique<ReturnCodesRouter>(
        initializer_list<RouterResultCode>{RouterResultCode::NoError, RouterResultCode::InternalError}, kRoute);
    m_session->SetRouter(std::move(router), nullptr);
    createTimedSignal.Signal();
  });
  TEST(createTimedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("RouteSession was not created."));

  // Building a route.
  {
    SessionStateTest sessionStateTest(
        {SessionState::NoValidRoute, SessionState::RouteBuilding, SessionState::RouteNotStarted}, *m_session);
    TimedSignal buildTimedSignal;
    GetPlatform().RunTask(Platform::Thread::Gui, [this, &kRoute, &buildTimedSignal]()
    {
      m_session->SetRoutingCallbacks([&buildTimedSignal](RoutesResult const &, RouterResultCode)
      { buildTimedSignal.Signal(); }, nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                     nullptr /* removeRouteCallback */);

      m_session->BuildRoute(Checkpoints(kRoute.front(), kRoute.back()), RouterDelegate::kNoTimeout);
    });
    TEST(buildTimedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));
  }

  location::GpsInfo info;
  info.m_horizontalAccuracy = 5.0;  // meters
  info.m_verticalAccuracy = 5.0;    // meters
  info.m_longitude = 0.0;

  // Moving along route.
  {
    SessionStateTest sessionStateTest({SessionState::RouteNotStarted, SessionState::OnRoute}, *m_session);
    vector<double> const latitudes = {0.001, 0.0015, 0.002};
    TestMovingByUpdatingLat(sessionStateTest, latitudes, info, *m_session);
  }

  // Test 1. Leaving the route and returning to the route when state is |SessionState::RouteNeedRebuil|.
  TestLeavingRoute(*m_session, info);

  // Continue moving along the route. Stay short of lat=0.003 so the session stays in OnRoute —
  // reaching that point would trigger RouteFinished (segments[2] ends there for the 4-point kRoute)
  // and the subsequent TestLeavingRoute call would not transition out of RouteFinished.
  {
    SessionStateTest sessionStateTest({SessionState::RouteNeedsRebuild, SessionState::OnRoute}, *m_session);
    vector<double> const latitudes = {0.002, 0.0025, 0.0028};
    TestMovingByUpdatingLat(sessionStateTest, latitudes, info, *m_session);
  }

  // Test 2. Leaving the route until, can not rebuilding it, and going along an old route.
  // It happens we the route is left and it's impossible to build a new route.
  // In this case the navigation is continued based on the former route.
  TestLeavingRoute(*m_session, info);
  {
    SessionStateTest sessionStateTest({SessionState::RouteNeedsRebuild, SessionState::RouteRebuilding}, *m_session);
    TimedSignal signal;
    GetPlatform().RunTask(Platform::Thread::Gui, [this, &signal]()
    {
      m_session->SetState(SessionState::RouteRebuilding);
      signal.Signal();
    });
    TEST(signal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("State was not set."));
  }

  // Continue moving along the route until the destination is reached. The first GPS at lat=0.003
  // already triggers the route-finished check (segments[2] ends there for the 4-point kRoute), so
  // the state jumps directly RouteRebuilding -> RouteFinished without an intermediate OnRoute.
  {
    SessionStateTest sessionStateTest({SessionState::RouteRebuilding, SessionState::RouteFinished}, *m_session);
    vector<double> const latitudes = {0.003, 0.0035, 0.004};
    TestMovingByUpdatingLat(sessionStateTest, latitudes, info, *m_session);
  }
}

// The route steps list is cached by route id, so switching to another variant must change the id.
UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestSwapActiveAlternativeChangesRouteId)
{
  TimedSignal builtSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&builtSignal, this]()
  {
    InitRoutingSession();
    m_session->SetRouter(make_unique<TwoVariantsRouter>(), nullptr);
    m_session->SetRoutingCallbacks([&builtSignal](RoutesResult const &, RouterResultCode) { builtSignal.Signal(); },
                                   nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                   nullptr /* removeRouteCallback */);
    m_session->BuildRoute(Checkpoints(kTestRoute.front(), kTestRoute.back()), RouterDelegate::kNoTimeout);
  });
  TEST(builtSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));

  TimedSignal checkedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&checkedSignal, this]()
  {
    FollowingInfo before;
    m_session->GetRouteFollowingInfo(before);
    TEST_NOT_EQUAL(before.m_routeId, 0, ());

    TEST(!m_session->SwapActiveAlternative(0), ("Already active."));
    TEST(!m_session->SwapActiveAlternative(2), ("Out of range."));
    TEST(m_session->SwapActiveAlternative(1), ());

    FollowingInfo after;
    m_session->GetRouteFollowingInfo(after);
    TEST_NOT_EQUAL(after.m_routeId, 0, ());
    TEST_NOT_EQUAL(after.m_routeId, before.m_routeId, ());

    auto const plan = m_session->GetRoutePlan("en");
    TEST(plan, ());
    TEST_EQUAL(plan->m_routeId, after.m_routeId, ());
    checkedSignal.Signal();
  });
  TEST(checkedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Check was not run."));
}

// Alternatives are drawn only outside navigation (RoutingManager::InsertRoute), so a rebuild in
// follow mode must not pay for computing them.
UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestAlternativesSkippedWhileFollowing)
{
  size_t counter = 0;
  vector<bool> flags;

  TimedSignal builtSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&builtSignal, &counter, &flags, this]()
  {
    InitRoutingSession();
    m_session->SetRouter(make_unique<AlternativesFlagRouter>(counter, flags), nullptr);
    m_session->SetRoutingCallbacks([&builtSignal](RoutesResult const &, RouterResultCode) { builtSignal.Signal(); },
                                   nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                   nullptr /* removeRouteCallback */);
    m_session->BuildRoute(Checkpoints(kTestRoute.front(), kTestRoute.back()), RouterDelegate::kNoTimeout);
  });
  TEST(builtSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));
  TEST_EQUAL(flags, vector<bool>({true}), ("The initial build computes alternatives."));

  TimedSignal rebuiltSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&rebuiltSignal, this]()
  {
    TEST(m_session->EnableFollowMode(), ());
    m_session->RebuildRoute(kTestRoute.front(), [&rebuiltSignal](RoutesResult const &, RouterResultCode)
    { rebuiltSignal.Signal(); }, nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */,
                            RouterDelegate::kNoTimeout, SessionState::RouteRebuilding, true /* adjustToPrevRoute */);
  });
  TEST(rebuiltSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not rebuilt."));
  TEST_EQUAL(flags, vector<bool>({true, false}), ("A rebuild while navigating skips alternatives."));
}

// Picking an alternative route must reach the router: IndexRouter remembers the chosen variant
// there and keeps its weights on the next rebuild.
// https://github.com/organicmaps/organicmaps/issues/13205
UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestSwapActiveAlternative)
{
  TimedSignal builtSignal;
  size_t swapCount = 0;

  GetPlatform().RunTask(Platform::Thread::Gui, [&builtSignal, &swapCount, this]()
  {
    InitRoutingSession();
    m_session->SetRouter(make_unique<AltRoutesRouter>(swapCount), nullptr);
    m_session->SetRoutingCallbacks([&builtSignal](RoutesResult const &, RouterResultCode) { builtSignal.Signal(); },
                                   nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                   nullptr /* removeRouteCallback */);
    m_session->BuildRoute(Checkpoints(kTestRoute.front(), kTestRoute.back()), RouterDelegate::kNoTimeout);
  });
  TEST(builtSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));

  TimedSignal swappedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&swappedSignal, &swapCount, this]()
  {
    TEST(m_session->SwapActiveAlternative(1), ());
    TEST_EQUAL(swapCount, 1, ());

    // Picking the route which is already active changes nothing.
    TEST(!m_session->SwapActiveAlternative(1), ());
    TEST_EQUAL(swapCount, 1, ());

    // Switching back is forwarded just the same.
    TEST(m_session->SwapActiveAlternative(0), ());
    TEST_EQUAL(swapCount, 2, ());

    swappedSignal.Signal();
  });
  TEST(swappedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Alternative was not swapped."));
}

// Adding a stop while following rebuilds the route like a reroute: the follow mode stays, and the new
// checkpoints are used only once their route is ready.
UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestRebuildRouteWithCheckpointsKeepsFollowing)
{
  vector<m2::PointD> const kRoute = {{0.0, 0.001}, {0.0, 0.002}, {0.0, 0.003}, {0.0, 0.004}};
  TimedSignal buildTimedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [this, &kRoute, &buildTimedSignal]()
  {
    InitRoutingSession();
    m_session->SetRouter(make_unique<ReturnCodesRouter>(
                             initializer_list<RouterResultCode>{RouterResultCode::NoError, RouterResultCode::NoError,
                                                                RouterResultCode::RouteNotFound},
                             kRoute),
                         nullptr);
    m_session->SetRoutingCallbacks([&buildTimedSignal](RoutesResult const &, RouterResultCode)
    { buildTimedSignal.Signal(); }, nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                   nullptr /* removeRouteCallback */);
    m_session->BuildRoute(Checkpoints(kRoute.front(), kRoute.back()), RouterDelegate::kNoTimeout);
  });
  TEST(buildTimedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));

  // Start following and add a stop.
  TimedSignal rebuildTimedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [this, &kRoute, &rebuildTimedSignal]()
  {
    TEST(m_session->EnableFollowMode(), ());
    m_session->InsertCheckpointAndRebuild(1 /* pointIdx */, kRoute[2],
                                          [&rebuildTimedSignal](RoutesResult const &, RouterResultCode code)
    {
      TEST_EQUAL(code, RouterResultCode::NoError, ());
      rebuildTimedSignal.Signal();
    }, nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */);
    TEST(m_session->IsRebuildingOnly(), ());
    TEST(m_session->HasPendingCheckpoints(), ());
    TEST_EQUAL(m_session->GetCheckpoints().GetPoints().size(), 2, ());
  });
  TEST(rebuildTimedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not rebuilt."));

  // A failed rebuild keeps the current route and checkpoints.
  TimedSignal failedTimedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [this, &failedTimedSignal]()
  {
    TEST(m_session->IsFollowing(), ());
    TEST(!m_session->HasPendingCheckpoints(), ());
    TEST_EQUAL(m_session->GetCheckpoints().GetPoints().size(), 3, ());

    m_session->RemoveCheckpointAndRebuild(1 /* pointIdx */, [](RoutesResult const &, RouterResultCode)
    { TEST(false, ("The route must not be ready.")); }, nullptr /* needMoreMapsCallback */,
                                          [this, &failedTimedSignal](RouterResultCode code)
    {
      TEST_EQUAL(code, RouterResultCode::RouteNotFound, ());
      // The session has already dropped the changed checkpoints.
      TEST(!m_session->HasPendingCheckpoints(), ());
      failedTimedSignal.Signal();
    });
  });
  TEST(failedTimedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Rebuild didn't fail."));

  TimedSignal checkTimedSignal;
  GetPlatform().RunTask(Platform::Thread::Gui, [this, &checkTimedSignal]()
  {
    TEST(m_session->IsFollowing(), ());
    TEST(!m_session->HasPendingCheckpoints(), ());
    TEST(m_session->IsRouteValid(), ());
    TEST_EQUAL(m_session->GetCheckpoints().GetPoints().size(), 3, ());
    TEST(!m_session->IsRebuildingOnly(), ());
    checkTimedSignal.Signal();
  });
  TEST(checkTimedSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route checking timeout."));
}

// Builds a straight route through the checkpoints it gets, with one subroute per leg. Like IndexRouter,
// passed legs get empty subroutes and the route starts at the current subroute. Calls after the first one
// wait until the gate is opened.
struct GatedRouterState
{
  struct Call
  {
    size_t m_checkpointsCount = 0;
    size_t m_passedIdx = 0;
    bool m_adjust = false;
  };

  void Open()
  {
    lock_guard<mutex> guard(m_mutex);
    m_open = true;
    m_cv.notify_all();
  }

  vector<Call> GetCalls()
  {
    lock_guard<mutex> guard(m_mutex);
    return m_calls;
  }

  mutex m_mutex;
  condition_variable m_cv;
  bool m_open = false;
  vector<Call> m_calls;
  size_t m_returnedCount = 0;
  // Result of every call after the first one.
  RouterResultCode m_rebuildCode = RouterResultCode::NoError;
  // Whether to answer with a second variant of the route when alternatives are asked for.
  bool m_alternatives = false;
};

class GatedRouter : public IRouter
{
public:
  explicit GatedRouter(shared_ptr<GatedRouterState> state) : m_state(std::move(state)) {}

  string GetName() const override { return "gated"; }
  void ClearState() override {}
  void SetGuides(GuidesTracks && /* guides */) override {}

  RouterResultCode CalculateRoute(Checkpoints const & checkpoints, m2::PointD const & /* startDirection */, bool adjust,
                                  bool needAlternatives, RouterDelegate const & /* delegate */,
                                  RoutesResult & result) override
  {
    bool isFirst = false;
    {
      unique_lock<mutex> lock(m_state->m_mutex);
      isFirst = m_state->m_calls.empty();
      m_state->m_calls.push_back({checkpoints.GetPoints().size(), checkpoints.GetPassedIdx(), adjust});
      if (!isFirst)
        m_state->m_cv.wait(lock, [this] { return m_state->m_open; });
    }

    auto const & points = checkpoints.GetPoints();
    size_t const passedIdx = checkpoints.GetPassedIdx();
    vector<m2::PointD> const poly(points.begin() + passedIdx, points.end());
    Route route;
    route.SetGeometry(poly.begin(), poly.end());

    vector<turns::TurnItem> turns;
    vector<double> times;
    for (size_t i = 1; i < poly.size(); ++i)
    {
      turns.emplace_back(
          i, i + 1 == poly.size() ? turns::CarDirection::ReachedYourDestination : turns::CarDirection::None);
      times.push_back(static_cast<double>(i));
    }
    vector<RouteSegment> segments;
    RouteSegmentsFrom({}, poly, turns, {}, segments);
    // The distance of a segment is to its end, as the followed polyline measures it.
    double distM = 0.0, distMerc = 0.0;
    for (size_t i = 0; i < segments.size(); ++i)
    {
      distM += mercator::DistanceOnEarth(poly[i], poly[i + 1]);
      distMerc += poly[i].Length(poly[i + 1]);
      segments[i].SetDistancesAndTime(distM, distMerc, times[i]);
    }
    route.SetRouteSegments(std::move(segments));

    auto const junction = [](m2::PointD const & p) { return geometry::PointWithAltitude(p, 0 /* altitude */); };
    vector<Route::SubrouteAttrs> subroutes;
    for (size_t i = 0; i + 1 < points.size(); ++i)
      if (i < passedIdx)
        subroutes.emplace_back(junction(points[i]), junction(points[i + 1]), 0, 0);
      else
        subroutes.emplace_back(junction(points[i]), junction(points[i + 1]), i - passedIdx, i - passedIdx + 1);
    route.SetSubroutes(std::move(subroutes), passedIdx);
    result.MakeFrom(GetName(), Route(route));
    if (needAlternatives && m_state->m_alternatives)
      result.m_routes.emplace_back(std::move(static_cast<RouteBase &>(route)));
    {
      lock_guard<mutex> lock(m_state->m_mutex);
      ++m_state->m_returnedCount;
    }
    return isFirst ? RouterResultCode::NoError : m_state->m_rebuildCode;
  }

  bool FindClosestProjectionToRoad(m2::PointD const & /* point */, m2::PointD const & /* direction */,
                                   double /* radius */, EdgeProj & /* proj */) override
  {
    return false;
  }

private:
  shared_ptr<GatedRouterState> m_state;
};

void RunOnGui(function<void()> const & fn)
{
  TimedSignal signal;
  GetPlatform().RunTask(Platform::Thread::Gui, [&fn, &signal]()
  {
    fn();
    signal.Signal();
  });
  TEST(signal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Gui task timeout."));
}

void BuildAndFollow(RoutingSession & session, shared_ptr<GatedRouterState> const & state,
                    Checkpoints const & checkpoints)
{
  TimedSignal built;
  RunOnGui([&]()
  {
    session.SetRouter(make_unique<GatedRouter>(state), nullptr);
    session.SetCheckpointCallback([](size_t /* passedCheckpointIdx */) {});
    session.SetRoutingCallbacks([&built](RoutesResult const &, RouterResultCode) { built.Signal(); },
                                nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                nullptr /* removeRouteCallback */);
    session.BuildRoute(checkpoints, RouterDelegate::kNoTimeout);
  });
  TEST(built.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));
  RunOnGui([&]() { TEST(session.EnableFollowMode(), ()); });
}

location::GpsInfo MakeGpsInfo(m2::PointD const & pt)
{
  location::GpsInfo info;
  info.m_longitude = mercator::XToLon(pt.x);
  info.m_latitude = mercator::YToLat(pt.y);
  info.m_horizontalAccuracy = 2.0;
  info.m_speed = 10.0;
  return info;
}

// A reroute after leaving the route while a stop edit builds must not adjust the new route to the old one:
// the old route has the subroutes of the old checkpoints.
UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestNoAdjustingToPrevRouteWhileCheckpointsChange)
{
  vector<m2::PointD> const kRoute = {{0.0, 0.001}, {0.0, 0.002}, {0.0, 0.003}};
  auto const state = make_shared<GatedRouterState>();
  RunOnGui([this]() { InitRoutingSession(); });
  BuildAndFollow(*m_session, state, Checkpoints(kRoute.front(), kRoute.back()));

  TimedSignal rebuilt;
  RunOnGui([&]()
  {
    m_session->InsertCheckpointAndRebuild(1 /* pointIdx */, kRoute[1],
                                          [&rebuilt](RoutesResult const &, RouterResultCode) { rebuilt.Signal(); },
                                          nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */);
    m_session->RebuildRoute(kRoute.front(), [&rebuilt](RoutesResult const &, RouterResultCode) { rebuilt.Signal(); },
                            nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */,
                            RouterDelegate::kNoTimeout, SessionState::RouteRebuilding, true /* adjustToPrevRoute */);
  });
  state->Open();
  TEST(rebuilt.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not rebuilt."));

  auto const calls = state->GetCalls();
  TEST_GREATER(calls.size(), 1, ());
  TEST_EQUAL(calls.back().m_checkpointsCount, 3, ());
  for (size_t i = 1; i < calls.size(); ++i)
    TEST(!calls[i].m_adjust, (i));
  RunOnGui([this]()
  {
    TEST_EQUAL(m_session->GetCheckpoints().GetPoints().size(), 3, ());
    TEST(m_session->IsFollowing(), ());
  });
}

// The user passes a stop while the route through an added stop is built.
UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestPassingCheckpointWhileCheckpointsChange)
{
  // S -> A -> F along x = 0. X is added between A and F.
  m2::PointD const kS = {0.0, 0.001}, kA = {0.0, 0.002}, kX = {0.0, 0.003}, kF = {0.0, 0.004};
  auto const state = make_shared<GatedRouterState>();
  RunOnGui([this]() { InitRoutingSession(); });
  BuildAndFollow(*m_session, state, Checkpoints({kS, kA, kF}));

  TimedSignal rebuilt;
  RunOnGui([&]()
  {
    m_session->InsertCheckpointAndRebuild(2 /* pointIdx */, kX, [&rebuilt](RoutesResult const &, RouterResultCode)
    { rebuilt.Signal(); }, nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */);
    // Drive past A along the current route.
    m_session->OnLocationPositionChanged(MakeGpsInfo({0.0, 0.0015}));
    m_session->OnLocationPositionChanged(MakeGpsInfo(kA));
    TEST_EQUAL(m_session->GetCheckpoints().GetPassedIdx(), 1, ());
    TEST(m_session->HasPendingCheckpoints(), ());
  });
  state->Open();
  TEST(rebuilt.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not rebuilt."));

  // The router got the checkpoints before A was passed. The new route skips its subroute to A.
  auto const calls = state->GetCalls();
  TEST_EQUAL(calls.back().m_checkpointsCount, 4, ());
  TEST_EQUAL(calls.back().m_passedIdx, 0, ());
  RunOnGui([this, &kX]()
  {
    auto const & checkpoints = m_session->GetCheckpoints();
    TEST_EQUAL(checkpoints.GetPoints().size(), 4, ());
    TEST_EQUAL(checkpoints.GetPassedIdx(), 1, ());
    TEST_EQUAL(checkpoints.GetPointTo(), kX, ());
    TEST_EQUAL(m_session->GetRouteForTests()->GetCurrentSubrouteIdx(), 1, ());
    TEST(m_session->IsFollowing(), ());
  });
}

// Another rebuild takes over the request of a stop edit and fails: the changed checkpoints are dropped.
UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestFailedRebuildDropsChangedCheckpoints)
{
  vector<m2::PointD> const kRoute = {{0.0, 0.001}, {0.0, 0.002}, {0.0, 0.003}};
  auto const state = make_shared<GatedRouterState>();
  state->m_rebuildCode = RouterResultCode::RouteNotFound;
  RunOnGui([this]() { InitRoutingSession(); });
  BuildAndFollow(*m_session, state, Checkpoints(kRoute.front(), kRoute.back()));

  TimedSignal failed;
  RouterResultCode failedCode = RouterResultCode::NoError;
  RunOnGui([&]()
  {
    m_session->SetPendingCheckpointsFailedCallback([&](RouterResultCode code)
    {
      failedCode = code;
      failed.Signal();
    });
    m_session->InsertCheckpointAndRebuild(1 /* pointIdx */, kRoute[1], nullptr /* readyCallback */,
                                          nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */);
    // A reroute with no failure callbacks takes over the request.
    m_session->RebuildRoute(kRoute.front(), nullptr /* readyCallback */, nullptr /* needMoreMapsCallback */,
                            nullptr /* removeRouteCallback */, RouterDelegate::kNoTimeout,
                            SessionState::RouteRebuilding, true /* adjustToPrevRoute */);
  });
  state->Open();
  TEST(failed.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("No failure reported."));

  RunOnGui([&]()
  {
    TEST_EQUAL(failedCode, RouterResultCode::RouteNotFound, ());
    TEST(!m_session->HasPendingCheckpoints(), ());
    TEST_EQUAL(m_session->GetCheckpoints().GetPoints().size(), 2, ());
    TEST(m_session->IsFollowing(), ());
    TEST(!m_session->IsRebuildingOnly(), ());
    TEST(m_session->IsRouteValid(), ());
    m_session->SetPendingCheckpointsFailedCallback(nullptr);
  });
}

// The progress of the trip goes on after a stop edit: the distance driven along the old route still counts.
UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestStopEditKeepsTripProgress)
{
  // S -> F along x = 0, X is added on the way when the user is halfway.
  m2::PointD const kS = {0.0, 0.001}, kHalfway = {0.0, 0.0025}, kX = {0.0, 0.003}, kF = {0.0, 0.004};
  auto const state = make_shared<GatedRouterState>();
  RunOnGui([this]() { InitRoutingSession(); });
  BuildAndFollow(*m_session, state, Checkpoints(kS, kF));

  TimedSignal rebuilt;
  RunOnGui([&]()
  {
    for (auto const & pt : {kS, m2::PointD(0.0, 0.002), kHalfway})
    {
      m_session->SetUserCurrentPosition(pt);
      m_session->OnLocationPositionChanged(MakeGpsInfo(pt));
    }
    TEST_ALMOST_EQUAL_ABS(m_session->GetCompletionPercent(), 50.0, 1.0, ());
    m_session->InsertCheckpointAndRebuild(1 /* pointIdx */, kX, [&rebuilt](RoutesResult const &, RouterResultCode)
    { rebuilt.Signal(); }, nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */);
  });
  state->Open();
  TEST(rebuilt.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not rebuilt."));

  RunOnGui([&]()
  {
    TEST_EQUAL(m_session->GetCheckpoints().GetPoints().size(), 3, ());
    // The new route starts halfway: 1.5 of 3 legs of 0.001 degrees are behind.
    TEST_ALMOST_EQUAL_ABS(m_session->GetCompletionPercent(), 50.0, 1.0, ());
    TEST_EQUAL(m_session->GetIntermediateStopsProgress().size(), 1, ());
  });
}

// The user reaches the finish while the route through an added stop is built: the trip stays finished, and stops
// can't be changed any more.
UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestStopEditDroppedAtFinish)
{
  m2::PointD const kS = {0.0, 0.001}, kX = {0.0, 0.0015}, kF = {0.0, 0.003};
  auto const state = make_shared<GatedRouterState>();
  RunOnGui([this]() { InitRoutingSession(); });
  BuildAndFollow(*m_session, state, Checkpoints(kS, kF));

  bool readyCalled = false;
  RunOnGui([&]()
  {
    TEST(m_session->InsertCheckpointAndRebuild(1 /* pointIdx */, kX,
                                               [&readyCalled](RoutesResult const &, RouterResultCode)
    { readyCalled = true; }, nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */),
         ());
    for (auto const & pt : {kS, m2::PointD(0.0, 0.002), m2::PointD(0.0, 0.0025), kF})
      m_session->OnLocationPositionChanged(MakeGpsInfo(pt));
    TEST(m_session->IsFinished(), ());
    TEST(!m_session->HasPendingCheckpoints(), ());
  });

  // Let the gated build finish: its route must not come.
  state->Open();
  auto const deadline = steady_clock::now() + kRouteBuildingMaxDuration;
  while (steady_clock::now() < deadline)
  {
    {
      lock_guard<mutex> lock(state->m_mutex);
      if (state->m_returnedCount == 2)
        break;
    }
    this_thread::sleep_for(chrono::milliseconds(10));
  }
  this_thread::sleep_for(chrono::milliseconds(300));
  RunOnGui([]() {});

  RunOnGui([&]()
  {
    TEST(!readyCalled, ());
    TEST(m_session->IsFinished(), ());
    TEST_EQUAL(m_session->GetCheckpoints().GetPoints().size(), 2, ());
    TEST(m_session->GetCheckpoints().IsFinished(), ());
    // No checkpoint is ahead: an edit is refused instead of failing a CHECK.
    TEST(!m_session->InsertCheckpointAndRebuild(1 /* pointIdx */, kX, nullptr /* readyCallback */,
                                                nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */),
         ());
    TEST(!m_session->HasPendingCheckpoints(), ());
    TEST(m_session->IsFinished(), ());
  });
}

// Passed stops stay passed when the user picks the other variant of the route.
UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestSwapActiveAlternativeKeepsPassedStops)
{
  m2::PointD const kS = {0.0, 0.001}, kA = {0.0, 0.002}, kF = {0.0, 0.003};
  auto const state = make_shared<GatedRouterState>();
  state->m_alternatives = true;
  TimedSignal built;
  RunOnGui([&]()
  {
    InitRoutingSession();
    m_session->SetRouter(make_unique<GatedRouter>(state), nullptr);
    m_session->SetCheckpointCallback([](size_t /* passedCheckpointIdx */) {});
    m_session->SetRoutingCallbacks([&built](RoutesResult const &, RouterResultCode) { built.Signal(); },
                                   nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                   nullptr /* removeRouteCallback */);
    m_session->BuildRoute(Checkpoints({kS, kA, kF}), RouterDelegate::kNoTimeout);
  });
  TEST(built.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));

  RunOnGui([&]()
  {
    for (auto const & pt : {kS, m2::PointD(0.0, 0.0015), kA, m2::PointD(0.0, 0.0025)})
      m_session->OnLocationPositionChanged(MakeGpsInfo(pt));
    TEST_EQUAL(m_session->GetCheckpoints().GetPassedIdx(), 1, ());
    TEST_EQUAL(m_session->GetRouteForTests()->GetCurrentSubrouteIdx(), 1, ());
    TEST(m_session->SwapActiveAlternative(1), ());
    TEST_EQUAL(m_session->GetRouteForTests()->GetCurrentSubrouteIdx(), 1, ());
    bool called = false;
    m_session->RouteCall([&called](RoutesResult const & result)
    {
      called = true;
      for (auto const & variant : result.m_routes)
        TEST_EQUAL(variant.GetCurrentSubrouteIdx(), 1, ());
    });
    TEST(called, ());
  });
}

// Dropping changed checkpoints goes back to the state the edit started in, not always to OnRoute.
UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestDiscardPendingCheckpointsRestoresOffRoute)
{
  m2::PointD const kS = {0.0, 0.001}, kX = {0.0, 0.002}, kF = {0.0, 0.003};
  auto const state = make_shared<GatedRouterState>();
  RunOnGui([this]() { InitRoutingSession(); });
  BuildAndFollow(*m_session, state, Checkpoints(kS, kF));

  RunOnGui([&]()
  {
    m_session->SetAutoReroute(false);
    m_session->OnLocationPositionChanged(MakeGpsInfo(kS));
    // Drive away from the route.
    for (int i = 1; i <= 8; ++i)
      m_session->OnLocationPositionChanged(MakeGpsInfo({0.0002 * i, 0.0015}));
    TEST_EQUAL(m_session->GetStateForTesting(), SessionState::OffRoute, ());

    TEST(m_session->InsertCheckpointAndRebuild(1 /* pointIdx */, kX, [](RoutesResult const &, RouterResultCode) {},
                                               nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */),
         ());
    TEST_EQUAL(m_session->GetStateForTesting(), SessionState::RouteRebuilding, ());
    m_session->DiscardPendingCheckpoints();
    TEST_EQUAL(m_session->GetStateForTesting(), SessionState::OffRoute, ());
    TEST(!m_session->HasPendingCheckpoints(), ());
  });
  state->Open();
}

// The alternatives go through the current checkpoints: don't follow one while changed checkpoints wait.
UNIT_CLASS_TEST(AsyncGuiThreadTestWithRoutingSession, TestNoSwappingAlternativesWhileCheckpointsChange)
{
  TimedSignal builtSignal;
  RunOnGui([&builtSignal, this]()
  {
    InitRoutingSession();
    m_session->SetRouter(make_unique<TwoVariantsRouter>(), nullptr);
    m_session->SetRoutingCallbacks([&builtSignal](RoutesResult const &, RouterResultCode) { builtSignal.Signal(); },
                                   nullptr /* rebuildReadyCallback */, nullptr /* needMoreMapsCallback */,
                                   nullptr /* removeRouteCallback */);
    m_session->BuildRoute(Checkpoints(kTestRoute.front(), kTestRoute.back()), RouterDelegate::kNoTimeout);
  });
  TEST(builtSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));

  TimedSignal rebuiltSignal;
  RunOnGui([&rebuiltSignal, this]()
  {
    m_session->InsertCheckpointAndRebuild(1 /* pointIdx */, kTestRoute[2],
                                          [&rebuiltSignal](RoutesResult const &, RouterResultCode)
    { rebuiltSignal.Signal(); }, nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */);
    TEST(m_session->HasPendingCheckpoints(), ());
    TEST(!m_session->SwapActiveAlternative(1), ());
  });
  TEST(rebuiltSignal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not rebuilt."));
  RunOnGui([this]()
  {
    TEST(!m_session->HasPendingCheckpoints(), ());
    TEST_EQUAL(m_session->GetCheckpoints().GetPoints().size(), 3, ());
  });
}
// Shortcut (#361, #362): traffic updates and the route.

// An MWM with a given country name, for traffic updates of several MWMs.
class TestMwmInfo : public MwmInfo
{
public:
  explicit TestMwmInfo(string const & name) { m_file = platform::LocalCountryFile::MakeForTesting(name); }
};

// The route of the traffic tests: three segments of feature 0 in NumMwmId 0, from (0, 0.001) to (0, 0.004).
vector<m2::PointD> const kTrafficRoute = {{0.0, 0.001}, {0.0, 0.002}, {0.0, 0.003}, {0.0, 0.004}};

void FillTrafficRoute(Route & route)
{
  route.SetGeometry(kTrafficRoute.begin(), kTrafficRoute.end());
  vector<geometry::PointWithAltitude> junctions;
  for (auto const & point : kTrafficRoute)
    junctions.emplace_back(point, geometry::kDefaultAltitudeMeters);

  vector<RouteSegment> segmentInfo;
  RouteSegmentsFrom(kTestSegments, kTrafficRoute, kTestTurnsReachOnly, {}, segmentInfo);
  FillSegmentInfo(kTestTimes, segmentInfo);
  route.SetRouteSegments(std::move(segmentInfo));
  route.SetSubroutes(vector<Route::SubrouteAttrs>(
      {Route::SubrouteAttrs(junctions.front(), junctions.back(), 0, kTestSegments.size())}));
  route.SetTrafficAware(true);
}

// Router which records the start of every route it is asked for, takes |delay| to answer, and answers with the
// traffic test route, or with |failingCode| from the |failFrom|-th call on.
class RecordingRouter : public IRouter
{
public:
  RecordingRouter(chrono::milliseconds delay, size_t failFrom = numeric_limits<size_t>::max(),
                  RouterResultCode failingCode = RouterResultCode::RouteNotFound, bool trafficAware = true)
    : m_delay(delay)
    , m_failFrom(failFrom)
    , m_failingCode(failingCode)
    , m_trafficAware(trafficAware)
  {}

  string GetName() const override { return "recording"; }
  bool IsTrafficAware() const override { return m_trafficAware; }
  void ClearState() override {}
  void SetGuides(GuidesTracks && /* guides */) override {}

  RouterResultCode CalculateRoute(Checkpoints const & checkpoints, m2::PointD const & /* startDirection */,
                                  bool /* adjust */, bool /* needAlternatives */, RouterDelegate const & delegate,
                                  RoutesResult & result) override
  {
    size_t call;
    {
      lock_guard<mutex> lock(m_mutex);
      call = m_starts.size();
      m_starts.push_back(checkpoints.GetPointFrom());
    }
    for (auto waited = chrono::milliseconds(0); waited < m_delay; waited += chrono::milliseconds(10))
    {
      if (delegate.IsCancelled())
        return RouterResultCode::Cancelled;
      this_thread::sleep_for(chrono::milliseconds(10));
    }
    if (call >= m_failFrom)
      return m_failingCode;
    Route route;
    FillTrafficRoute(route);
    result.MakeFrom(GetName(), std::move(route));
    return RouterResultCode::NoError;
  }

  bool FindClosestProjectionToRoad(m2::PointD const &, m2::PointD const &, double, EdgeProj &) override
  {
    return false;
  }

  vector<m2::PointD> GetStarts() const
  {
    lock_guard<mutex> lock(m_mutex);
    return m_starts;
  }

private:
  chrono::milliseconds const m_delay;
  size_t const m_failFrom;
  RouterResultCode const m_failingCode;
  bool const m_trafficAware;
  mutable mutex m_mutex;
  vector<m2::PointD> m_starts;
};

// Router which answers with two variants of the traffic test route and, like IndexRouter, remembers the variant the
// user picked (SwapAltRouteToActive()) until ClearState(). Records that variant for every route it is asked for.
class VariantRouter : public IRouter
{
public:
  explicit VariantRouter(chrono::milliseconds delay) : m_delay(delay) {}

  string GetName() const override { return "variant"; }
  bool IsTrafficAware() const override { return true; }
  void ClearState() override
  {
    lock_guard<mutex> lock(m_mutex);
    m_otherVariant = false;
  }
  void SwapAltRouteToActive() override
  {
    lock_guard<mutex> lock(m_mutex);
    m_otherVariant = !m_otherVariant;
  }
  void SetGuides(GuidesTracks && /* guides */) override {}

  RouterResultCode CalculateRoute(Checkpoints const & /* checkpoints */, m2::PointD const & /* startDirection */,
                                  bool /* adjust */, bool needAlternatives, RouterDelegate const & delegate,
                                  RoutesResult & result) override
  {
    {
      lock_guard<mutex> lock(m_mutex);
      m_variants.push_back(m_otherVariant);
    }
    for (auto waited = chrono::milliseconds(0); waited < m_delay; waited += chrono::milliseconds(10))
    {
      if (delegate.IsCancelled())
        return RouterResultCode::Cancelled;
      this_thread::sleep_for(chrono::milliseconds(10));
    }
    Route route;
    FillTrafficRoute(route);
    result.MakeFrom(GetName(), Route(route));
    if (needAlternatives)
      result.m_routes.emplace_back(std::move(static_cast<RouteBase &>(route)));
    return RouterResultCode::NoError;
  }

  bool FindClosestProjectionToRoad(m2::PointD const &, m2::PointD const &, double, EdgeProj &) override
  {
    return false;
  }

  /// \returns for every route asked for whether it was asked for the variant the user picked.
  vector<bool> GetVariants() const
  {
    lock_guard<mutex> lock(m_mutex);
    return m_variants;
  }

private:
  chrono::milliseconds const m_delay;
  mutable mutex m_mutex;
  bool m_otherVariant = false;
  vector<bool> m_variants;
};

class TrafficSessionTest : public AsyncGuiThreadTestWithRoutingSession
{
public:
  TrafficSessionTest()
    : m_mwmA(make_shared<TestMwmInfo>("TrafficA"))
    , m_mwmB(make_shared<TestMwmInfo>("TrafficB"))
    , m_numMwmIds(make_shared<NumMwmIds>())
  {
    // The route's segments are in NumMwmId 0, which is the first registered MWM.
    m_numMwmIds->RegisterFile(m_mwmA.GetInfo()->GetLocalFile().GetCountryFile());
    m_numMwmIds->RegisterFile(m_mwmB.GetInfo()->GetLocalFile().GetCountryFile());
  }

  traffic::TrafficInfo MakeInfo(MwmSet::MwmId const & mwmId, uint16_t segmentIdx, traffic::SpeedGroup group,
                                optional<traffic::Condition> const & condition = nullopt)
  {
    traffic::TrafficInfo::Coloring coloring;
    traffic::TrafficInfo::RoadSegmentId const id(0 /* fid */, segmentIdx,
                                                 traffic::TrafficInfo::RoadSegmentId::kForwardDirection);
    if (condition)
      coloring.m_conditional[*condition][id] = group;
    else
      coloring.m_unconditional[id] = group;
    return traffic::TrafficInfo(mwmId, std::move(coloring));
  }

  // Creates the session with |router|, builds the route and waits for it.
  void Build(unique_ptr<IRouter> router)
  {
    TimedSignal built;
    GetPlatform().RunTask(Platform::Thread::Gui, [&]()
    {
      InitRoutingSession();
      m_session->SetNumMwmIds(m_numMwmIds);
      m_session->SetTrafficEnabled(true);
      m_session->SetRouter(std::move(router), nullptr);
      m_session->SetRoutingCallbacks([&built](RoutesResult const &, RouterResultCode) { built.Signal(); },
                                     [this](RoutesResult const &, RouterResultCode code)
      {
        lock_guard<mutex> lock(m_mutex);
        m_rebuildCodes.push_back(code);
      }, nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */);
      m_session->BuildRoute(Checkpoints(kTrafficRoute.front(), kTrafficRoute.back()), RouterDelegate::kNoTimeout);
    });
    TEST(built.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("Route was not built."));
  }

  // Drives along the route to |lat| (OnRoute).
  void DriveTo(vector<double> const & lats)
  {
    RunOnGui([&]()
    {
      location::GpsInfo info;
      info.m_horizontalAccuracy = 5.0;
      info.m_verticalAccuracy = 5.0;
      info.m_longitude = 0.0;
      for (auto const lat : lats)
      {
        info.m_latitude = lat;
        m_session->SetUserCurrentPosition(mercator::FromLatLon(lat, 0.0));
        m_session->OnLocationPositionChanged(info);
      }
    });
  }

  void RunOnGui(function<void()> const & fn)
  {
    TimedSignal signal;
    GetPlatform().RunTask(Platform::Thread::Gui, [&fn, &signal]()
    {
      fn();
      signal.Signal();
    });
    TEST(signal.WaitUntil(steady_clock::now() + kRouteBuildingMaxDuration), ("GUI task timeout."));
  }

  SessionState GetState()
  {
    SessionState state;
    RunOnGui([&]() { state = m_session->GetStateForTesting(); });
    return state;
  }

  // Waits until no route is being built.
  void WaitForBuilds()
  {
    auto const deadline = steady_clock::now() + kRouteBuildingMaxDuration;
    while (steady_clock::now() < deadline)
    {
      this_thread::sleep_for(chrono::milliseconds(50));
      bool building = true;
      RunOnGui([&]() { building = m_session->IsBuilding(); });
      if (!building)
        return;
    }
    TEST(false, ("Route build did not finish."));
  }

  vector<RouterResultCode> GetRebuildCodes()
  {
    lock_guard<mutex> lock(m_mutex);
    return m_rebuildCodes;
  }

  MwmSet::MwmId const m_mwmA;
  MwmSet::MwmId const m_mwmB;
  shared_ptr<NumMwmIds> const m_numMwmIds;
  mutex m_mutex;
  vector<RouterResultCode> m_rebuildCodes;
};

// A jam only changes the ETA; a closure makes the session reroute once.
UNIT_CLASS_TEST(TrafficSessionTest, TestTrafficUpdateRefreshesEtaAndReroutesOnClosure)
{
  auto router = make_unique<RecordingRouter>(chrono::milliseconds(0));
  auto const * recorder = router.get();
  Build(std::move(router));

  // Segment durations from kTestTimes: 5, 5, 5 s.
  RunOnGui([&]() { TEST_ALMOST_EQUAL_ABS(m_session->GetRouteForTests()->GetTotalTimeSec(), 15.0, 1e-6, ()); });

  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 1, traffic::SpeedGroup::G3));
  RunOnGui([]() {});  // Let the coalesced OnTrafficChanged() run.
  RunOnGui([&]()
  {
    TEST_EQUAL(m_session->GetTrafficRerouteCountForTesting(), 0, ());
    TEST_ALMOST_EQUAL_ABS(m_session->GetRouteForTests()->GetTotalTimeSec(), 10.0 + 5.0 / 0.58, 1e-6, ());
    // The active variant of the last result (handed to the drape engine and promoted again on a switch) follows.
    bool called = false;
    m_session->RouteCall([&called](RoutesResult const & result)
    {
      called = true;
      TEST_ALMOST_EQUAL_ABS(result.GetActive().GetRouteSegments().back().GetTimeFromBeginningSec(), 10.0 + 5.0 / 0.58,
                            1e-6, ());
    });
    TEST(called, ());
  });
  TEST_EQUAL(recorder->GetStarts().size(), 1, ());

  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 2, traffic::SpeedGroup::TempBlock));
  RunOnGui([]() {});
  WaitForBuilds();
  RunOnGui([&]() { TEST_EQUAL(m_session->GetTrafficRerouteCountForTesting(), 1, ()); });
  TEST_EQUAL(recorder->GetStarts().size(), 2, ());
  TEST_EQUAL(GetRebuildCodes(), vector<RouterResultCode>({RouterResultCode::NoError}), ());
}

// B1 from the review of feature/traffic: updates for several MWMs during a reroute must not restart it from the
// start of the old route.
UNIT_CLASS_TEST(TrafficSessionTest, TestTrafficUpdatesForSeveralMwmsDuringRerouteKeepItsStart)
{
  auto router = make_unique<RecordingRouter>(chrono::milliseconds(300));
  auto const * recorder = router.get();
  Build(std::move(router));
  m2::PointD const routeStart = recorder->GetStarts().front();

  DriveTo({0.001, 0.0015, 0.002, 0.0025});
  TEST_EQUAL(GetState(), SessionState::OnRoute, ());
  int rebuildCountBefore = 0;
  RunOnGui([&]() { rebuildCountBefore = m_session->GetRoutingRebuildCountForTesting(); });

  // One traffic update batch, as TrafficManager::OnTrafficDataUpdate() posts it: one call per MWM.
  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 2, traffic::SpeedGroup::TempBlock));
  m_session->OnTrafficInfoRemoved(m_mwmB);
  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmB, 0, traffic::SpeedGroup::G2));
  RunOnGui([]() {});

  // A second batch arrives while the reroute is being built: it restarts the build, from the same start.
  this_thread::sleep_for(chrono::milliseconds(100));
  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 2, traffic::SpeedGroup::TempBlock));
  m_session->OnTrafficInfoRemoved(m_mwmB);
  RunOnGui([]() {});
  WaitForBuilds();

  auto const starts = recorder->GetStarts();
  // The route, the reroute and its restart.
  TEST_EQUAL(starts.size(), 3, (starts));
  TEST(AlmostEqualAbs(starts.front(), routeStart, 1e-9), (starts));
  for (size_t i = 1; i < starts.size(); ++i)
  {
    // Every reroute starts at the driver's position, not at the start of the old route.
    TEST(!AlmostEqualAbs(starts[i], routeStart, 1e-9), (i, starts));
    TEST(AlmostEqualAbs(starts[i], mercator::FromLatLon(0.0025, 0.0), 1e-9), (i, starts));
  }
  RunOnGui([&]()
  {
    TEST_EQUAL(m_session->GetTrafficRerouteCountForTesting(), 1, ());
    // One "Recalculating": restarting the build for the second batch is not another rebuild.
    TEST_EQUAL(m_session->GetRoutingRebuildCountForTesting(), rebuildCountBefore + 1, ());
  });
}

// Updates for several MWMs queued together are applied to the route once.
UNIT_CLASS_TEST(TrafficSessionTest, TestTrafficUpdatesForSeveralMwmsAreCoalesced)
{
  Build(make_unique<RecordingRouter>(chrono::milliseconds(0)));
  uint32_t changesBefore = 0;
  RunOnGui([&]() { changesBefore = m_session->GetTrafficChangeCountForTesting(); });

  // Hold the GUI thread while one batch is queued, as TrafficManager posts it (one call per MWM).
  TimedSignal gate;
  GetPlatform().RunTask(Platform::Thread::Gui, [&gate]() { gate.WaitUntil(steady_clock::now() + seconds(5)); });
  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 1, traffic::SpeedGroup::G3));
  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmB, 0, traffic::SpeedGroup::G2));
  m_session->OnTrafficInfoRemoved(m_mwmB);
  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmB, 1, traffic::SpeedGroup::G1));
  gate.Signal();
  RunOnGui([]() {});
  RunOnGui([]() {});

  RunOnGui([&]()
  {
    TEST_EQUAL(m_session->GetTrafficChangeCountForTesting(), changesBefore + 1, ());
    TEST_ALMOST_EQUAL_ABS(m_session->GetRouteForTests()->GetTotalTimeSec(), 10.0 + 5.0 / 0.58, 1e-6, ());
  });
}

// A failed reroute around a closure keeps the route and its state, and is not retried on every update.
UNIT_CLASS_TEST(TrafficSessionTest, TestFailedTrafficRerouteKeepsStateAndBacksOff)
{
  auto router = make_unique<RecordingRouter>(chrono::milliseconds(0), 1 /* failFrom */);
  auto const * recorder = router.get();
  Build(std::move(router));
  TEST_EQUAL(GetState(), SessionState::RouteNotStarted, ());

  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 2, traffic::SpeedGroup::TempBlock));
  RunOnGui([]() {});
  WaitForBuilds();
  TEST_EQUAL(recorder->GetStarts().size(), 2, ());
  // AsyncRouter reports RouteNotFound through the remove-route callback; the route must stay.
  TEST(GetRebuildCodes().empty(), (GetRebuildCodes()));
  // Not OnRoute: the route was never started.
  TEST_EQUAL(GetState(), SessionState::RouteNotStarted, ());
  RunOnGui([&]() { TEST(m_session->GetRouteForTests()->IsValid(), ()); });

  // The closure is still there, but the next update does not reroute again right away.
  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 2, traffic::SpeedGroup::TempBlock));
  RunOnGui([]() {});
  WaitForBuilds();
  TEST_EQUAL(recorder->GetStarts().size(), 2, ());
  RunOnGui([&]() { TEST_EQUAL(m_session->GetTrafficRerouteCountForTesting(), 1, ()); });
}

// A closure with a time window that applies when the segment is reached makes the session reroute.
UNIT_CLASS_TEST(TrafficSessionTest, TestConditionalClosureReroutes)
{
  auto router = make_unique<RecordingRouter>(chrono::milliseconds(0));
  auto const * recorder = router.get();
  Build(std::move(router));

  // A window far in the future does not apply.
  traffic::Condition const later(traffic::IsoTime::SecondsFromNow(5 * 3600),
                                 traffic::IsoTime::SecondsFromNow(6 * 3600));
  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 2, traffic::SpeedGroup::TempBlock, later));
  RunOnGui([]() {});
  WaitForBuilds();
  TEST_EQUAL(recorder->GetStarts().size(), 1, ());

  // A window around now does.
  traffic::Condition const now(traffic::IsoTime::SecondsFromNow(-600), traffic::IsoTime::SecondsFromNow(3600));
  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 2, traffic::SpeedGroup::TempBlock, now));
  RunOnGui([]() {});
  WaitForBuilds();
  TEST_EQUAL(recorder->GetStarts().size(), 2, ());
}

// Updates queued before traffic was disabled, or arriving while it is disabled, don't touch the route.
UNIT_CLASS_TEST(TrafficSessionTest, TestTrafficDisabledDropsQueuedUpdates)
{
  auto router = make_unique<RecordingRouter>(chrono::milliseconds(0));
  auto const * recorder = router.get();
  Build(std::move(router));

  // Queue an update, then disable traffic before the GUI thread gets to it.
  TimedSignal gate;
  GetPlatform().RunTask(Platform::Thread::Gui, [&gate]() { gate.WaitUntil(steady_clock::now() + seconds(5)); });
  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 2, traffic::SpeedGroup::TempBlock));
  m_session->SetTrafficEnabled(false);
  gate.Signal();
  RunOnGui([&]() { m_session->OnTrafficInfoClear(); });
  RunOnGui([]() {});

  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 2, traffic::SpeedGroup::TempBlock));
  RunOnGui([]() {});
  WaitForBuilds();
  TEST_EQUAL(recorder->GetStarts().size(), 1, ());
  RunOnGui([&]()
  {
    TEST_EQUAL(m_session->GetTrafficRerouteCountForTesting(), 0, ());
    TEST_ALMOST_EQUAL_ABS(m_session->GetRouteForTests()->GetTotalTimeSec(), 15.0, 1e-6, ());
  });
}

// Traffic updates leave a route which was not built with traffic alone (e.g. walking).
UNIT_CLASS_TEST(TrafficSessionTest, TestTrafficUpdateIgnoresRouteWithoutTraffic)
{
  size_t buildCount = 0;
  Route masterRoute;
  masterRoute.SetGeometry(kTestRoute.begin(), kTestRoute.end());
  FillSubroutesInfo(masterRoute);
  Build(make_unique<DummyRouter>(masterRoute, RouterResultCode::NoError, buildCount));

  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 2, traffic::SpeedGroup::TempBlock));
  RunOnGui([]() {});
  RunOnGui([&]()
  {
    TEST_EQUAL(buildCount, 1, ());
    TEST_EQUAL(m_session->GetTrafficRerouteCountForTesting(), 0, ());
    TEST_ALMOST_EQUAL_ABS(m_session->GetRouteForTests()->GetTotalTimeSec(), 15.0, 1e-6, ());
  });
}

// Picking the other route variant is kept when a traffic update reroutes around a closure or restarts a build:
// the router must not forget it (issue #13205).
UNIT_CLASS_TEST(TrafficSessionTest, TestTrafficReroutesKeepChosenVariant)
{
  auto router = make_unique<VariantRouter>(chrono::milliseconds(300));
  auto const * recorder = router.get();
  Build(std::move(router));
  RunOnGui([&]() { TEST(m_session->SwapActiveAlternative(1), ()); });

  // A closure: the reroute asks for the picked variant.
  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 2, traffic::SpeedGroup::TempBlock));
  RunOnGui([]() {});
  WaitForBuilds();
  RunOnGui([&]() { TEST_EQUAL(m_session->GetTrafficRerouteCountForTesting(), 1, ()); });
  TEST_EQUAL(recorder->GetVariants(), vector<bool>({false, true}), ());

  // A traffic update during a reroute restarts it with the picked variant too.
  RunOnGui([&]()
  {
    m_session->RebuildRoute(kTrafficRoute.front(), [](RoutesResult const &, RouterResultCode) {},
                            nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */,
                            RouterDelegate::kNoTimeout, SessionState::RouteRebuilding, false /* adjustToPrevRoute */);
  });
  this_thread::sleep_for(chrono::milliseconds(100));
  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 1, traffic::SpeedGroup::G3));
  RunOnGui([]() {});
  WaitForBuilds();
  auto const variants = recorder->GetVariants();
  TEST_EQUAL(variants.size(), 4, (variants));
  for (size_t i = 1; i < variants.size(); ++i)
    TEST(variants[i], (i, variants));
}

// A reroute around a closure keeps the progress of the trip.
UNIT_CLASS_TEST(TrafficSessionTest, TestTrafficRerouteKeepsTripProgress)
{
  Build(make_unique<RecordingRouter>(chrono::milliseconds(0)));
  DriveTo({0.001, 0.0015, 0.002, 0.0025});
  RunOnGui([&]() { TEST_ALMOST_EQUAL_ABS(m_session->GetCompletionPercent(), 50.0, 1.0, ()); });

  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 2, traffic::SpeedGroup::TempBlock));
  RunOnGui([]() {});
  WaitForBuilds();
  RunOnGui([&]()
  {
    TEST_EQUAL(m_session->GetTrafficRerouteCountForTesting(), 1, ());
    // The router answers with the whole test route of 0.003 degrees again: 0.0015 of 0.0045 degrees are behind.
    TEST_ALMOST_EQUAL_ABS(m_session->GetCompletionPercent(), 100.0 / 3.0, 1.0, ());
  });
}

// S2 from the review of #370: the user drives along the old route while a reroute around a closure is built (the
// session goes back to OnRoute). The next traffic update must not start another reroute for the same closure.
UNIT_CLASS_TEST(TrafficSessionTest, TestDrivingOnOldRouteDuringTrafficReroute)
{
  auto router = make_unique<RecordingRouter>(chrono::milliseconds(500));
  auto const * recorder = router.get();
  Build(std::move(router));
  RunOnGui([&]() { m_session->SetMaxBuildAgeForTrafficRestartForTesting(chrono::hours(1)); });
  DriveTo({0.001, 0.0015});
  int rebuildCountBefore = 0;
  RunOnGui([&]() { rebuildCountBefore = m_session->GetRoutingRebuildCountForTesting(); });

  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 2, traffic::SpeedGroup::TempBlock));
  RunOnGui([]() {});
  DriveTo({0.0017, 0.002});
  TEST_EQUAL(GetState(), SessionState::OnRoute, ());

  // The closure is still reported: the reroute is restarted (from where the user is now), not started again.
  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 2, traffic::SpeedGroup::TempBlock));
  RunOnGui([]() {});
  WaitForBuilds();
  RunOnGui([&]()
  {
    TEST_EQUAL(m_session->GetTrafficRerouteCountForTesting(), 1, ());
    TEST_EQUAL(m_session->GetRoutingRebuildCountForTesting(), rebuildCountBefore + 1, ());
  });
  auto const starts = recorder->GetStarts();
  TEST_EQUAL(starts.size(), 3, (starts));
  TEST(AlmostEqualAbs(starts[1], mercator::FromLatLon(0.0015, 0.0), 1e-9), (starts));
  TEST(AlmostEqualAbs(starts[2], mercator::FromLatLon(0.002, 0.0), 1e-9), (starts));
}

// S4 from the review of #370: a traffic update doesn't restart a build which doesn't use traffic.
UNIT_CLASS_TEST(TrafficSessionTest, TestTrafficUpdateDoesntRestartBuildWithoutTraffic)
{
  auto router = make_unique<RecordingRouter>(chrono::milliseconds(300), numeric_limits<size_t>::max(),
                                             RouterResultCode::RouteNotFound, false /* trafficAware */);
  auto const * recorder = router.get();
  Build(std::move(router));
  RunOnGui([&]()
  {
    m_session->RebuildRoute(kTrafficRoute.front(), [](RoutesResult const &, RouterResultCode) {},
                            nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */,
                            RouterDelegate::kNoTimeout, SessionState::RouteRebuilding, false /* adjustToPrevRoute */);
  });
  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 1, traffic::SpeedGroup::G3));
  RunOnGui([]() {});
  WaitForBuilds();
  TEST_EQUAL(recorder->GetStarts().size(), 2, ());
}

// S4 from the review of #370: a build which runs for long already is not restarted by a traffic update, which could
// restart it forever. Its route gets the traffic when it is ready.
UNIT_CLASS_TEST(TrafficSessionTest, TestTrafficUpdateDoesntRestartOldBuild)
{
  auto router = make_unique<RecordingRouter>(chrono::milliseconds(500));
  auto const * recorder = router.get();
  Build(std::move(router));
  RunOnGui([&]()
  {
    m_session->SetMaxBuildAgeForTrafficRestartForTesting(chrono::milliseconds(100));
    m_session->RebuildRoute(kTrafficRoute.front(), [](RoutesResult const &, RouterResultCode) {},
                            nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */,
                            RouterDelegate::kNoTimeout, SessionState::RouteRebuilding, false /* adjustToPrevRoute */);
  });
  this_thread::sleep_for(chrono::milliseconds(200));
  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 1, traffic::SpeedGroup::G3));
  RunOnGui([]() {});
  WaitForBuilds();
  RunOnGui([]() {});  // The traffic refresh posted when the build is over.
  TEST_EQUAL(recorder->GetStarts().size(), 2, ());
  RunOnGui([&]()
  { TEST_ALMOST_EQUAL_ABS(m_session->GetRouteForTests()->GetTotalTimeSec(), 10.0 + 5.0 / 0.58, 1e-6, ()); });
}

// N1 from the review of #370: a reroute around a closure which fails because maps are missing keeps the route and
// its state, and backs off.
UNIT_CLASS_TEST(TrafficSessionTest, TestTrafficRerouteNeedingMapsKeepsState)
{
  auto router = make_unique<RecordingRouter>(chrono::milliseconds(0), 1 /* failFrom */, RouterResultCode::NeedMoreMaps);
  auto const * recorder = router.get();
  Build(std::move(router));

  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 2, traffic::SpeedGroup::TempBlock));
  RunOnGui([]() {});
  WaitForBuilds();
  TEST_EQUAL(recorder->GetStarts().size(), 2, ());
  TEST_EQUAL(GetState(), SessionState::RouteNotStarted, ());
  RunOnGui([&]() { TEST(m_session->GetRouteForTests()->IsValid(), ()); });

  // Backing off: the next update doesn't reroute right away.
  m_session->OnTrafficInfoAdded(MakeInfo(m_mwmA, 2, traffic::SpeedGroup::TempBlock));
  RunOnGui([]() {});
  WaitForBuilds();
  TEST_EQUAL(recorder->GetStarts().size(), 2, ());
}

}  // namespace routing_session_test
