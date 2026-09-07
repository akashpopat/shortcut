#include "testing/testing.hpp"

#include "routing/routing_tests/tools.hpp"

#include "routing/absent_regions_finder.hpp"
#include "routing/async_router.hpp"
#include "routing/route.hpp"
#include "routing/router.hpp"
#include "routing/routing_callbacks.hpp"

#include "geometry/point2d.hpp"

#include "platform/platform.hpp"

#include "base/scope_guard.hpp"
#include "base/timer.hpp"

#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace async_router_test
{
using namespace routing;
using namespace std::placeholders;
using namespace std;

class DummyRouter : public IRouter
{
  RouterResultCode m_result;

public:
  DummyRouter(RouterResultCode code, set<string> const & absent) : m_result(code) {}

  // IRouter overrides:
  string GetName() const override { return "Dummy"; }
  void SetGuides(GuidesTracks && /* guides */) override {}
  RouterResultCode CalculateRoute(Checkpoints const & checkpoints, m2::PointD const & startDirection,
                                  bool adjustToPrevRoute, bool needAlternatives, RouterDelegate const & delegate,
                                  RoutesResult & result) override
  {
    Route route;
    route.SetGeometry(checkpoints.GetPoints().cbegin(), checkpoints.GetPoints().cend());
    result.MakeFrom(GetName(), std::move(route));
    return m_result;
  }

  bool FindClosestProjectionToRoad(m2::PointD const & point, m2::PointD const & direction, double radius,
                                   EdgeProj & proj) override
  {
    return false;
  }
};

// Shared between a test and its BlockingRouter. Must outlive the AsyncRouter.
struct BlockingRouterState
{
  mutex m_lock;
  condition_variable m_cv;
  bool m_calculationStarted = false;
  bool m_calculationReleased = false;
  size_t m_projectionCalls = 0;
  size_t m_swapAltCalls = 0;

  void WaitCalculationStarted()
  {
    unique_lock<mutex> lk(m_lock);
    m_cv.wait(lk, [this] { return m_calculationStarted; });
  }

  void ReleaseCalculation()
  {
    {
      lock_guard<mutex> lk(m_lock);
      m_calculationReleased = true;
    }
    m_cv.notify_all();
  }

  size_t GetProjectionCalls()
  {
    lock_guard<mutex> lk(m_lock);
    return m_projectionCalls;
  }

  size_t GetSwapAltCalls()
  {
    lock_guard<mutex> lk(m_lock);
    return m_swapAltCalls;
  }
};

// Blocks in CalculateRoute() until the test releases it and counts the road graph projections.
class BlockingRouter : public IRouter
{
  BlockingRouterState & m_state;

public:
  explicit BlockingRouter(BlockingRouterState & state) : m_state(state) {}

  // IRouter overrides:
  string GetName() const override { return "Blocking"; }
  void SetGuides(GuidesTracks && /* guides */) override {}
  RouterResultCode CalculateRoute(Checkpoints const & checkpoints, m2::PointD const & /* startDirection */,
                                  bool /* adjustToPrevRoute */, bool /* needAlternatives */,
                                  RouterDelegate const & /* delegate */, RoutesResult & result) override
  {
    {
      unique_lock<mutex> lk(m_state.m_lock);
      m_state.m_calculationStarted = true;
      m_state.m_cv.notify_all();
      m_state.m_cv.wait(lk, [this] { return m_state.m_calculationReleased; });
    }

    Route route;
    route.SetGeometry(checkpoints.GetPoints().cbegin(), checkpoints.GetPoints().cend());
    result.MakeFrom(GetName(), std::move(route));
    return RouterResultCode::NoError;
  }

  bool FindClosestProjectionToRoad(m2::PointD const & /* point */, m2::PointD const & /* direction */,
                                   double /* radius */, EdgeProj & /* proj */) override
  {
    lock_guard<mutex> lk(m_state.m_lock);
    ++m_state.m_projectionCalls;
    return true;
  }

  void SwapAltRouteToActive() override
  {
    lock_guard<mutex> lk(m_state.m_lock);
    ++m_state.m_swapAltCalls;
  }
};

struct DummyRoutingCallbacks
{
  vector<RouterResultCode> m_codes;
  vector<set<string>> m_absent;
  vector<uint64_t> m_routeIds;
  condition_variable m_cv;
  mutex m_lock;
  uint32_t const m_expected;
  uint32_t m_called;

  explicit DummyRoutingCallbacks(uint32_t expectedCalls) : m_expected(expectedCalls), m_called(0) {}

  // ReadyCallbackOwnership callback
  void operator()(shared_ptr<RoutesResult> result, RouterResultCode code)
  {
    CHECK(result, ());
    m_codes.push_back(code);
    m_routeIds.push_back(result->m_routesId);
    TestAndNotifyReadyCallbacks();
  }

  // NeedMoreMapsCallback callback
  void operator()(uint64_t routeId, set<string> const & absent)
  {
    m_codes.push_back(RouterResultCode::NeedMoreMaps);
    m_absent.emplace_back(absent);
    TestAndNotifyReadyCallbacks();
  }

  void WaitFinish()
  {
    unique_lock<mutex> lk(m_lock);
    return m_cv.wait(lk, [this] { return m_called == m_expected; });
  }

  void TestAndNotifyReadyCallbacks()
  {
    {
      lock_guard<mutex> calledLock(m_lock);
      ++m_called;
      TEST_LESS_OR_EQUAL(m_called, m_expected, ("The result callback called more times than expected."));
    }
    m_cv.notify_all();
  }
};

UNIT_CLASS_TEST(AsyncGuiThreadTest, RouteIdsAdvanceForEachBuild)
{
  auto router = make_unique<DummyRouter>(RouterResultCode::NoError, set<string>{});
  AsyncRouter async(nullptr /* pointCheckCallback */);
  async.SetRouter(std::move(router), nullptr /* absentRegionsFinder */);

  auto const checkpoints = Checkpoints({1, 2} /* start */, {5, 6} /* finish */);
  auto const calculate = [&async, &checkpoints](DummyRoutingCallbacks & callbacks)
  {
    async.CalculateRoute(checkpoints, {3, 4} /* direction */, false /* adjustToPrevRoute */,
                         true /* needAlternatives */, bind(ref(callbacks), _1, _2), nullptr /* needMoreMapsCallback */,
                         nullptr /* removeRouteCallback */, nullptr /* progressCallback */);
    callbacks.WaitFinish();
  };

  DummyRoutingCallbacks firstBuild(1 /* expectedCalls */);
  calculate(firstBuild);
  DummyRoutingCallbacks secondBuild(1 /* expectedCalls */);
  calculate(secondBuild);

  TEST_EQUAL(firstBuild.m_routeIds.size(), 1, ());
  TEST_EQUAL(secondBuild.m_routeIds.size(), 1, ());
  TEST_NOT_EQUAL(firstBuild.m_routeIds.front(), 0, ());
  TEST_GREATER(secondBuild.m_routeIds.front(), firstBuild.m_routeIds.front(), ());
}

UNIT_CLASS_TEST(AsyncGuiThreadTest, NoRoadGraphProjectionWhileCalculating)
{
  BlockingRouterState state;
  DummyRoutingCallbacks callbacks(1 /* expectedCalls */);
  AsyncRouter async(nullptr /* pointCheckCallback */);
  // Don't leave the routing thread blocked (~AsyncRouter joins it) if a check below fails.
  SCOPE_GUARD(releaseCalculation, [&state] { state.ReleaseCalculation(); });

  m2::PointD const point(1, 2);
  m2::PointD const direction(3, 4);
  double const radius = 10.0;
  EdgeProj proj;

  // No router yet.
  TEST(!async.FindClosestProjectionToRoad(point, direction, radius, proj), ());

  async.SetRouter(make_unique<BlockingRouter>(state), nullptr /* absentRegionsFinder */);

  // The router is idle: the call is forwarded.
  TEST(async.FindClosestProjectionToRoad(point, direction, radius, proj), ());
  TEST_EQUAL(state.GetProjectionCalls(), 1, ());

  async.CalculateRoute(Checkpoints({1, 2} /* start */, {5, 6} /* finish */), direction, false /* adjustToPrevRoute */,
                       true /* needAlternatives */, bind(ref(callbacks), _1, _2), nullptr /* needMoreMapsCallback */,
                       nullptr /* removeRouteCallback */, nullptr /* progressCallback */);
  state.WaitCalculationStarted();

  // The routing thread owns the router now: the road graph must not be touched.
  TEST(!async.FindClosestProjectionToRoad(point, direction, radius, proj), ());
  TEST_EQUAL(state.GetProjectionCalls(), 1, ());

  state.ReleaseCalculation();
  callbacks.WaitFinish();

  // The ready callback is posted after the routing thread has released the router.
  TEST(async.FindClosestProjectionToRoad(point, direction, radius, proj), ());
  TEST_EQUAL(state.GetProjectionCalls(), 2, ());
}

UNIT_CLASS_TEST(AsyncGuiThreadTest, NoAltRouteSwapWhileCalculating)
{
  BlockingRouterState state;
  DummyRoutingCallbacks callbacks(1 /* expectedCalls */);
  AsyncRouter async(nullptr /* pointCheckCallback */);
  // Don't leave the routing thread blocked (~AsyncRouter joins it) if a check below fails.
  SCOPE_GUARD(releaseCalculation, [&state] { state.ReleaseCalculation(); });

  async.SetRouter(make_unique<BlockingRouter>(state), nullptr /* absentRegionsFinder */);

  // The router is idle: the call is forwarded.
  async.SwapAltRouteToActive();
  TEST_EQUAL(state.GetSwapAltCalls(), 1, ());

  async.CalculateRoute(Checkpoints({1, 2} /* start */, {5, 6} /* finish */), {3, 4} /* direction */,
                       false /* adjustToPrevRoute */, true /* needAlternatives */, bind(ref(callbacks), _1, _2),
                       nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */,
                       nullptr /* progressCallback */);
  state.WaitCalculationStarted();

  // The routing thread owns the router's adjust cache now.
  async.SwapAltRouteToActive();
  TEST_EQUAL(state.GetSwapAltCalls(), 1, ());

  state.ReleaseCalculation();
  callbacks.WaitFinish();

  async.SwapAltRouteToActive();
  TEST_EQUAL(state.GetSwapAltCalls(), 2, ());
}

// TODO(o.khlopkova) Uncomment and update these tests.

// UNIT_CLASS_TEST(AsyncGuiThreadTest, NeedMoreMapsSignalTest)
//{
//  set<string> const absentData({"test1", "test2"});
//  unique_ptr<IOnlineFetcher> fetcher(new DummyFetcher(absentData));
//  unique_ptr<IRouter> router(new DummyRouter(RouterResultCode::NoError, {}));
//  DummyRoutingCallbacks resultCallback(2 /* expectedCalls */);
//  AsyncRouter async(DummyStatisticsCallback, nullptr /* pointCheckCallback */);
//  async.SetRouter(std::move(router), std::move(fetcher));
//  async.CalculateRoute(Checkpoints({1, 2} /* start */, {5, 6} /* finish */), {3, 4}, false,
//                       bind(ref(resultCallback), _1, _2) /* readyCallback */,
//                       bind(ref(resultCallback), _1, _2) /* needMoreMapsCallback */,
//                       nullptr /* removeRouteCallback */, nullptr /* progressCallback */);
//
//  resultCallback.WaitFinish();
//
//  TEST_EQUAL(resultCallback.m_codes.size(), 2, ());
//  TEST_EQUAL(resultCallback.m_codes[0], RouterResultCode::NoError, ());
//  TEST_EQUAL(resultCallback.m_codes[1], RouterResultCode::NeedMoreMaps, ());
//  TEST_EQUAL(resultCallback.m_absent.size(), 2, ());
//  TEST(resultCallback.m_absent[0].empty(), ());
//  TEST_EQUAL(resultCallback.m_absent[1].size(), 2, ());
//  TEST_EQUAL(resultCallback.m_absent[1], absentData, ());
//}

// UNIT_CLASS_TEST(AsyncGuiThreadTest, StandardAsyncFogTest)
//{
//  unique_ptr<IOnlineFetcher> fetcher(new DummyFetcher({}));
//  unique_ptr<IRouter> router(new DummyRouter(RouterResultCode::NoError, {}));
//  DummyRoutingCallbacks resultCallback(1 /* expectedCalls */);
//  AsyncRouter async(DummyStatisticsCallback, nullptr /* pointCheckCallback */);
//  async.SetRouter(std::move(router), std::move(fetcher));
//  async.CalculateRoute(Checkpoints({1, 2} /* start */, {5, 6} /* finish */), {3, 4}, false,
//                       bind(ref(resultCallback), _1, _2), nullptr /* needMoreMapsCallback */,
//                       nullptr /* progressCallback */, nullptr /* removeRouteCallback */);
//
//  resultCallback.WaitFinish();
//
//  TEST_EQUAL(resultCallback.m_codes.size(), 1, ());
//  TEST_EQUAL(resultCallback.m_codes[0], RouterResultCode::NoError, ());
//  TEST_EQUAL(resultCallback.m_absent.size(), 1, ());
//  TEST(resultCallback.m_absent[0].empty(), ());
//}
}  //  namespace async_router_test
