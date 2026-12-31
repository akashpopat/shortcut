#include "testing/testing.hpp"

#include "map/along_route_search.hpp"

#include "search/along_route.hpp"

#include "routing/checkpoints.hpp"
#include "routing/route.hpp"
#include "routing/router.hpp"
#include "routing/router_delegate.hpp"
#include "routing/routing_callbacks.hpp"
#include "routing/routing_options.hpp"

#include "geometry/mercator.hpp"

#include "base/cancellable.hpp"

#include <atomic>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <thread>
#include <vector>

namespace along_route_search_tests
{
using namespace routing;
namespace sar = search::along_route;

m2::PointD At(double alongM, double northM)
{
  return mercator::FromLatLon(northM / 110574.0, alongM / 111319.49);
}

// Routes in straight lines at 25 m/s. Going through a point listed in |m_extraS| costs extra time
// (a POI on the other carriageway).
class FakeRouter : public IRouter
{
public:
  std::string GetName() const override { return "fake"; }
  void SetGuides(GuidesTracks &&) override {}
  bool FindClosestProjectionToRoad(m2::PointD const &, m2::PointD const &, double, EdgeProj &) override
  {
    return false;
  }

  RouterResultCode CalculateRoute(Checkpoints const & checkpoints, m2::PointD const &, bool, bool,
                                  RouterDelegate const & delegate, RoutesResult & result) override
  {
    ++m_calls;
    m_threads.insert(std::this_thread::get_id());
    if (m_delayMs > 0)
      std::this_thread::sleep_for(std::chrono::milliseconds(m_delayMs));
    if (delegate.IsCancelled())
      return RouterResultCode::Cancelled;

    auto const & points = checkpoints.GetPoints();
    double timeS = 0.0;
    double distM = 0.0;
    for (size_t i = 0; i + 1 < points.size(); ++i)
      distM += mercator::DistanceOnEarth(points[i], points[i + 1]);
    timeS = distM / 25.0;
    for (size_t i = 1; i + 1 < points.size(); ++i)
    {
      for (auto const & [pt, extraS] : m_extraS)
      {
        if (pt.EqualDxDy(points[i], 1e-9))
        {
          if (extraS < 0)
            return RouterResultCode::RouteNotFound;
          timeS += extraS;
        }
      }
    }
    // A slow road from A to B, as if B was snapped to another road.
    if (points.size() == 2 && m_directExtraS > 0)
      timeS += m_directExtraS;

    std::vector<RouteSegment> segments;
    segments.emplace_back(Segment(0, 0, 0, true), turns::TurnItem(),
                          geometry::PointWithAltitude(points.back(), geometry::kDefaultAltitudeMeters),
                          RouteSegment::RoadNameInfo(), false);
    segments.back().SetDistancesAndTime(distM, 0.0, timeS);
    Route route;
    route.SetGeometry(points.begin(), points.end());
    route.SetRouteSegments(std::move(segments));
    route.SetSubroutes(std::vector<Route::SubrouteAttrs>{
        Route::SubrouteAttrs(geometry::PointWithAltitude(points.front(), geometry::kDefaultAltitudeMeters),
                             geometry::PointWithAltitude(points.back(), geometry::kDefaultAltitudeMeters), 0, 1)});
    result.MakeFrom("fake", std::move(route));
    return RouterResultCode::NoError;
  }

  std::vector<std::pair<m2::PointD, double>> m_extraS;
  double m_directExtraS = 0.0;
  int m_delayMs = 0;
  std::atomic<int> m_calls = 0;
  std::set<std::thread::id> m_threads;
};

std::shared_ptr<sar::RouteCorridor const> MakeCorridor()
{
  std::vector<sar::RoutePoint> pts;
  for (double d = 0.0; d <= 60000.0; d += 500.0)
  {
    sar::RoutePoint p;
    p.m_point = At(d, 0.0);
    p.m_distM = d;
    p.m_timeS = d / 25.0;
    p.m_roadClass = sar::RoadClass::Motorway;
    pts.push_back(p);
  }
  return std::make_shared<sar::RouteCorridor const>(std::move(pts));
}

sar::Result MakeResult(double alongM, double northM, double estimateS, bool far)
{
  sar::Result r;
  r.m_point = At(alongM, northM);
  r.m_distAlongM = alongM;
  r.m_distAheadM = alongM;
  r.m_timeAlongS = alongM / 25.0;
  r.m_timeAheadS = alongM / 25.0;
  r.m_offsetM = std::abs(northM);
  r.m_roadClass = sar::RoadClass::Motorway;
  r.m_side = northM > 0 ? sar::RouteCorridor::Side::Left : sar::RouteCorridor::Side::Right;
  r.m_detourS = estimateS;
  r.m_estimatedDetourS = estimateS;
  r.m_farCarriageway = far;
  return r;
}

UNIT_TEST(AlongRoute_SnapshotFromRoute)
{
  // Three segments: a motorway (only its first segment carries the highway class), then a ferry.
  std::vector<m2::PointD> const geometry = {At(0, 0), At(1000, 0), At(2000, 0), At(3000, 0)};
  std::vector<RouteSegment> segments;
  for (size_t i = 1; i < geometry.size(); ++i)
  {
    RouteSegment::RoadNameInfo rni;
    if (i == 1)
      rni.m_highwayClass = ftypes::HighwayClass::Motorway;
    segments.emplace_back(Segment(0, 0, static_cast<uint32_t>(i), true), turns::TurnItem(),
                          geometry::PointWithAltitude(geometry[i], geometry::kDefaultAltitudeMeters), rni, false);
    segments.back().SetDistancesAndTime(1000.0 * i, 0.0, 40.0 * i);
  }
  RoutingOptions ferry;
  ferry.Add(RoutingOptions::Ferry);
  segments.back().SetRoadTypes(ferry);

  Route route;
  route.SetGeometry(geometry.begin(), geometry.end());
  route.SetRouteSegments(std::move(segments));
  route.SetSubroutes(std::vector<Route::SubrouteAttrs>{
      Route::SubrouteAttrs(geometry::PointWithAltitude(geometry.front(), geometry::kDefaultAltitudeMeters),
                           geometry::PointWithAltitude(geometry.back(), geometry::kDefaultAltitudeMeters), 0, 3)});

  auto const snapshot = MakeAlongRouteSnapshot(route, 1500.0 /* fromDistM */);
  auto const & pts = snapshot->m_points;
  TEST_EQUAL(pts.size(), 4, ());
  TEST(pts[0].m_point.EqualDxDy(geometry[0], 1e-9), ());
  TEST_EQUAL(pts[0].m_distM, 0.0, ());
  TEST_EQUAL(pts[2].m_distM, 2000.0, ());
  TEST_EQUAL(pts[2].m_timeS, 80.0, ());
  TEST_EQUAL(pts[1].m_roadClass, sar::RoadClass::Motorway, ());
  // The class of the road carries on to its next segments.
  TEST_EQUAL(pts[2].m_roadClass, sar::RoadClass::Motorway, ());
  TEST_EQUAL(pts[3].m_roadClass, sar::RoadClass::Ferry, ());
  TEST_EQUAL(snapshot->m_fromDistM, 1500.0, ());
  // Past the end: clamped.
  TEST_EQUAL(MakeAlongRouteSnapshot(route, 1e9)->m_fromDistM, 3000.0, ());
}

UNIT_TEST(AlongRoute_RefineDetours)
{
  auto const corridor = MakeCorridor();
  FakeRouter router;

  std::vector<sar::Result> results = {
      // Near side, 100 m off: in straight lines from 3 km before to 5 km after, almost no detour.
      MakeResult(10000.0, -100.0, 60.0, false),
      // Far side: 12 min extra by routing, stays flagged.
      MakeResult(20000.0, 100.0, 660.0, true),
      // Far side, but routing finds it close (services serving both directions): not flagged.
      MakeResult(30000.0, 120.0, 660.0, true),
      // Routing fails: the estimate stays.
      MakeResult(40000.0, -50.0, 70.0, false),
  };
  router.m_extraS = {{results[1].m_point, 720.0}, {results[3].m_point, -1.0}};

  sar::Params params;
  base::Cancellable const cancellable;
  size_t const refined =
      RefineAlongRouteDetours(router, *corridor, 0.0, results, params, AlongRouteRefineParams(), cancellable);
  TEST_EQUAL(refined, 3, ());

  // Reordered for display: reachable by distance ahead, then the far carriageway.
  TEST_EQUAL(results.size(), 4, ());
  TEST_EQUAL(results[0].m_distAlongM, 10000.0, ());
  TEST(results[0].m_detourRefined, ());
  TEST_LESS(results[0].m_detourS, 1.0, ());
  TEST_EQUAL(results[0].m_estimatedDetourS, 60.0, ());

  TEST_EQUAL(results[1].m_distAlongM, 30000.0, ());
  TEST(results[1].m_detourRefined, ());
  TEST(!results[1].m_farCarriageway, ());

  TEST_EQUAL(results[2].m_distAlongM, 40000.0, ());
  TEST(!results[2].m_detourRefined, ());
  TEST_EQUAL(results[2].m_detourS, 70.0, ());

  TEST_EQUAL(results[3].m_distAlongM, 20000.0, ());
  TEST(results[3].m_detourRefined, ());
  TEST(results[3].m_farCarriageway, ());
  TEST_ALMOST_EQUAL_ABS(results[3].m_detourS, 720.0, 1.0, ());
  TEST(!results[3].m_best, ());

  // Only the best |m_topN| by score are routed.
  std::vector<sar::Result> many;
  for (int i = 1; i <= 10; ++i)
    many.push_back(MakeResult(5000.0 * i, -100.0, 60.0, false));
  for (auto & r : many)
    r.m_score = r.m_detourS + params.m_aheadTimeWeight * r.m_timeAheadS;
  AlongRouteRefineParams top3;
  top3.m_topN = 3;
  TEST_EQUAL(RefineAlongRouteDetours(router, *corridor, 0.0, many, params, top3, cancellable), 3, ());
  for (size_t i = 0; i < many.size(); ++i)
    TEST_EQUAL(many[i].m_detourRefined, i < 3, (i));
}

UNIT_TEST(AlongRoute_RefineDetoursRejectsBadSnapping)
{
  // A to B much slower than along the route: B was snapped to another road, the difference is not
  // the detour.
  auto const corridor = MakeCorridor();
  FakeRouter router;
  router.m_directExtraS = 1000.0;
  std::vector<sar::Result> results = {MakeResult(10000.0, -100.0, 60.0, false)};
  base::Cancellable const cancellable;
  TEST_EQUAL(
      RefineAlongRouteDetours(router, *corridor, 0.0, results, sar::Params(), AlongRouteRefineParams(), cancellable), 0,
      ());
  TEST(!results[0].m_detourRefined, ());
  TEST_EQUAL(results[0].m_detourS, 60.0, ());
}

UNIT_TEST(AlongRoute_DetourRefinerThread)
{
  auto const corridor = MakeCorridor();
  std::vector<sar::Result> results = {MakeResult(10000.0, -100.0, 60.0, false),
                                      MakeResult(20000.0, -100.0, 60.0, false)};

  std::mutex mutex;
  std::condition_variable cv;
  std::vector<int> done;
  std::set<std::thread::id> callbackThreads;
  std::atomic<int> created = 0;
  FakeRouter * lastRouter = nullptr;

  auto factory = [&]() -> std::unique_ptr<IRouter>
  {
    ++created;
    auto router = std::make_unique<FakeRouter>();
    router->m_delayMs = 50;
    lastRouter = router.get();
    return router;
  };
  auto onDone = [&](int id)
  {
    return [&, id](std::vector<sar::Result> && rs, size_t refined)
    {
      std::lock_guard lock(mutex);
      TEST_EQUAL(rs.size(), 2, ());
      TEST_EQUAL(refined, 2, ());
      callbackThreads.insert(std::this_thread::get_id());
      done.push_back(id);
      cv.notify_one();
    };
  };
  auto waitFor = [&](size_t count)
  {
    std::unique_lock lock(mutex);
    return cv.wait_for(lock, std::chrono::seconds(10), [&] { return done.size() >= count; });
  };

  {
    AlongRouteDetourRefiner refiner(std::chrono::seconds(1) /* idleTimeout */);

    // The second request cancels the first one: only the second reports.
    refiner.Refine(factory, 1, corridor, 0.0, results, sar::Params(), {}, onDone(1));
    refiner.Refine(factory, 1, corridor, 0.0, results, sar::Params(), {}, onDone(2));
    TEST(waitFor(1), ());
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    {
      std::lock_guard lock(mutex);
      TEST_EQUAL(done, std::vector<int>{2}, ());
      TEST(!callbackThreads.count(std::this_thread::get_id()), ("The callback runs on the refiner thread"));
    }
    // The router is made once and reused for the same kind of router...
    TEST_EQUAL(created, 1, ());
    TEST_EQUAL(lastRouter->m_threads.size(), 1, ());
    refiner.Refine(factory, 1, corridor, 0.0, results, sar::Params(), {}, onDone(3));
    TEST(waitFor(2), ());
    TEST_EQUAL(created, 1, ());
    // ...and made again for another one.
    refiner.Refine(factory, 2, corridor, 0.0, results, sar::Params(), {}, onDone(4));
    TEST(waitFor(3), ());
    TEST_EQUAL(created, 2, ());

    // Dropped when idle, and made again on the next request.
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    refiner.Refine(factory, 2, corridor, 0.0, results, sar::Params(), {}, onDone(5));
    TEST(waitFor(4), ());
    TEST_EQUAL(created, 3, ());

    // A cancelled request doesn't report.
    refiner.Refine(factory, 2, corridor, 0.0, results, sar::Params(), {}, onDone(6));
    refiner.Cancel();
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
  }
  std::lock_guard lock(mutex);
  TEST_EQUAL(done, (std::vector<int>{2, 3, 4, 5}), ());
}
}  // namespace along_route_search_tests
