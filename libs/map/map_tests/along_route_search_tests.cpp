#include "testing/testing.hpp"

#include "map/along_route_search.hpp"
#include "map/routing_mark.hpp"
#include "map/search_api.hpp"

#include "generator/generator_tests_support/test_feature.hpp"
#include "generator/generator_tests_support/test_mwm_builder.hpp"
#include "generator/generator_tests_support/test_with_custom_mwms.hpp"

#include "storage/country_info_getter.hpp"
#include "storage/storage.hpp"

#include "indexer/feature_meta.hpp"

#include "search/along_route.hpp"

#include "routing/checkpoints.hpp"
#include "routing/route.hpp"
#include "routing/router.hpp"
#include "routing/router_delegate.hpp"
#include "routing/routing_callbacks.hpp"
#include "routing/routing_options.hpp"

#include "geometry/mercator.hpp"

#include "base/cancellable.hpp"
#include "base/timer.hpp"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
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
    {
      std::lock_guard lock(m_mutex);
      m_threads.insert(std::this_thread::get_id());
      m_checkpoints.push_back(checkpoints.GetPoints());
    }
    // Like a router, stop soon when cancelled.
    for (int ms = 0; ms < m_delayMs; ms += 5)
    {
      if (delegate.IsCancelled())
        return RouterResultCode::Cancelled;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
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
  std::mutex m_mutex;
  std::set<std::thread::id> m_threads;
  std::vector<std::vector<m2::PointD>> m_checkpoints;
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
  AlongRouteCancellable cancellable;
  size_t const refined =
      RefineAlongRouteDetours(router, *corridor, 0.0, results, params, AlongRouteRefineParams(), cancellable);
  TEST_EQUAL(refined, 3, ());

  // Eastbound, driving on the right: A and B are moved 4 m south, onto the near carriageway.
  {
    auto const & first = router.m_checkpoints.front();
    TEST_EQUAL(first.size(), 2, ());
    for (auto const & pt : first)
    {
      auto const ll = mercator::ToLatLon(pt);
      TEST_ALMOST_EQUAL_ABS(ll.m_lat * 110574.0, -4.0, 0.5, (ll));
    }
    FakeRouter lhtRouter;
    std::vector<sar::Result> lht = {MakeResult(10000.0, -100.0, 60.0, false)};
    lht[0].m_leftHandTraffic = true;
    RefineAlongRouteDetours(lhtRouter, *corridor, 0.0, lht, params, AlongRouteRefineParams(), cancellable);
    for (auto const & pt : lhtRouter.m_checkpoints.front())
      TEST_ALMOST_EQUAL_ABS(mercator::ToLatLon(pt).m_lat * 110574.0, 4.0, 0.5, ());
  }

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

  // A routed detour over the cap drops the result, unless it's on the far carriageway (shown
  // greyed out).
  std::vector<sar::Result> slow = {MakeResult(10000.0, -100.0, 60.0, false), MakeResult(20000.0, 100.0, 660.0, true)};
  FakeRouter slowRouter;
  slowRouter.m_extraS = {{slow[0].m_point, 1200.0}, {slow[1].m_point, 1200.0}};
  TEST_EQUAL(RefineAlongRouteDetours(slowRouter, *corridor, 0.0, slow, params, AlongRouteRefineParams(), cancellable),
             2, ());
  TEST_EQUAL(slow.size(), 1, ());
  TEST(slow[0].m_farCarriageway, ());

  // Cancelled: nothing is routed.
  std::vector<sar::Result> none = {MakeResult(10000.0, -100.0, 60.0, false)};
  AlongRouteCancellable cancelled;
  cancelled.Cancel();
  TEST_EQUAL(RefineAlongRouteDetours(router, *corridor, 0.0, none, params, AlongRouteRefineParams(), cancelled), 0, ());
}

UNIT_TEST(AlongRoute_RefineDetoursRejectsBadSnapping)
{
  // A to B much slower than along the route: B was snapped to another road, the difference is not
  // the detour.
  auto const corridor = MakeCorridor();
  FakeRouter router;
  router.m_directExtraS = 1000.0;
  std::vector<sar::Result> results = {MakeResult(10000.0, -100.0, 60.0, false)};
  AlongRouteCancellable cancellable;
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
  // Request id and whether it was cancelled.
  std::vector<std::pair<int, bool>> done;
  std::set<std::thread::id> callbackThreads;
  std::atomic<int> created = 0;
  std::atomic<int> delayMs = 50;
  FakeRouter * lastRouter = nullptr;

  auto factory = [&]() -> std::unique_ptr<IRouter>
  {
    ++created;
    auto router = std::make_unique<FakeRouter>();
    router->m_delayMs = delayMs;
    lastRouter = router.get();
    return router;
  };
  auto onDone = [&](int id)
  {
    return [&, id](std::vector<sar::Result> && rs, size_t refined, bool cancelled)
    {
      std::lock_guard lock(mutex);
      TEST_EQUAL(rs.size(), 2, ());
      if (!cancelled)
        TEST_EQUAL(refined, 2, ());
      callbackThreads.insert(std::this_thread::get_id());
      done.emplace_back(id, cancelled);
      cv.notify_one();
    };
  };
  auto waitFor = [&](size_t count)
  {
    std::unique_lock lock(mutex);
    return cv.wait_for(lock, std::chrono::seconds(10), [&] { return done.size() >= count; });
  };
  using Done = std::vector<std::pair<int, bool>>;

  {
    auto refinerPtr = std::make_unique<AlongRouteDetourRefiner>(std::chrono::seconds(1) /* idleTimeout */);
    auto & refiner = *refinerPtr;

    // The second request cancels the first one: the first reports as cancelled.
    refiner.Refine(factory, 1, corridor, 0.0, results, sar::Params(), {}, onDone(1));
    refiner.Refine(factory, 1, corridor, 0.0, results, sar::Params(), {}, onDone(2));
    TEST(waitFor(2), ());
    {
      std::lock_guard lock(mutex);
      TEST_EQUAL(done, (Done{{1, true}, {2, false}}), ());
      TEST(!callbackThreads.count(std::this_thread::get_id()), ("The callback runs on the refiner thread"));
    }
    // The router is made once and reused for the same kind of router...
    TEST_EQUAL(created, 1, ());
    TEST_EQUAL(lastRouter->m_threads.size(), 1, ());
    refiner.Refine(factory, 1, corridor, 0.0, results, sar::Params(), {}, onDone(3));
    TEST(waitFor(3), ());
    TEST_EQUAL(created, 1, ());
    // ...and made again for another one.
    refiner.Refine(factory, 2, corridor, 0.0, results, sar::Params(), {}, onDone(4));
    TEST(waitFor(4), ());
    TEST_EQUAL(created, 2, ());

    // Dropped when idle, and made again on the next request.
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    refiner.Refine(factory, 2, corridor, 0.0, results, sar::Params(), {}, onDone(5));
    TEST(waitFor(5), ());
    TEST_EQUAL(created, 3, ());

    // Cancel stops the routing call in flight: a 3 s route ends at once.
    refiner.DropRouter();
    delayMs = 3000;
    refiner.Refine(factory, 3, corridor, 0.0, results, sar::Params(), {}, onDone(6));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    base::Timer timer;
    refiner.Cancel();
    TEST(waitFor(6), ());
    TEST_LESS(timer.ElapsedMilliseconds(), 1000, ());

    // The destructor stops a routing call in flight too.
    refiner.Refine(factory, 3, corridor, 0.0, results, sar::Params(), {}, onDone(7));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    timer.Reset();
    refinerPtr.reset();
    TEST_LESS(timer.ElapsedMilliseconds(), 1000, ());
  }
  std::lock_guard lock(mutex);
  TEST_EQUAL(done, (Done{{1, true}, {2, false}, {3, false}, {4, false}, {5, false}, {6, true}, {7, true}}), ());
}

// DropRouter() (maps changed, low memory) drops the router also when a request comes before it runs.
UNIT_TEST(AlongRoute_DetourRefinerDropRouterBeforeNextRequest)
{
  auto const corridor = MakeCorridor();
  std::vector<sar::Result> const results = {MakeResult(10000.0, -100.0, 60.0, false)};
  std::atomic<int> created = 0;
  auto factory = [&]() -> std::unique_ptr<IRouter>
  {
    ++created;
    auto router = std::make_unique<FakeRouter>();
    router->m_delayMs = 100;
    return router;
  };
  std::mutex mutex;
  std::condition_variable cv;
  size_t done = 0;
  auto onDone = [&](std::vector<sar::Result> &&, size_t, bool)
  {
    std::lock_guard lock(mutex);
    ++done;
    cv.notify_one();
  };
  auto waitFor = [&](size_t count)
  {
    std::unique_lock lock(mutex);
    return cv.wait_for(lock, std::chrono::seconds(10), [&] { return done >= count; });
  };

  AlongRouteDetourRefiner refiner(std::chrono::seconds(60) /* idleTimeout */);
  refiner.Refine(factory, 1, corridor, 0.0, results, sar::Params(), {}, onDone);
  TEST(waitFor(1), ());
  TEST_EQUAL(created, 1, ());
  refiner.DropRouter();
  refiner.Refine(factory, 1, corridor, 0.0, results, sar::Params(), {}, onDone);
  TEST(waitFor(2), ());
  TEST_EQUAL(created, 2, ());
}

// AlongRouteSearch with a real search engine, a fake route and a fake router.
class FakeRouteSource : public AlongRouteSearch::RouteSource
{
public:
  std::shared_ptr<sar::RouteSnapshot const> GetRouteSnapshot() const override { return m_snapshot; }
  AlongRouteSearch::RouterFactory GetDetourRouterFactory() const override
  {
    return [] { return std::make_unique<FakeRouter>(); };
  }
  int GetRouterKey() const override { return 0; }
  bool IsCarRoute() const override { return m_car; }
  bool IsCurrentRoute(uint64_t routeId) const override { return m_snapshot && routeId == m_snapshot->m_routeId; }
  std::optional<double> GetDistanceAlongRoute() const override { return 1234.0; }
  bool AddStopWhileNavigating(RouteMarkData && mark) override
  {
    m_stops.push_back(std::move(mark));
    return true;
  }

  std::shared_ptr<sar::RouteSnapshot> m_snapshot;
  bool m_car = true;
  std::vector<RouteMarkData> m_stops;
};

class GuiQueue
{
public:
  AlongRouteSearch::RunOnGuiFn GetRunner()
  {
    return [this](std::function<void()> fn)
    {
      std::lock_guard lock(m_mutex);
      m_tasks.push_back(std::move(fn));
      m_cv.notify_one();
    };
  }

  // Runs tasks on this ("GUI") thread until |done| or a timeout.
  bool PumpUntil(std::function<bool()> const & done, std::chrono::milliseconds timeout = std::chrono::seconds(20))
  {
    auto const deadline = std::chrono::steady_clock::now() + timeout;
    while (!done())
    {
      std::function<void()> task;
      {
        std::unique_lock lock(m_mutex);
        if (!m_cv.wait_until(lock, deadline, [this] { return !m_tasks.empty(); }))
          return false;
        task = std::move(m_tasks.front());
        m_tasks.pop_front();
      }
      task();
    }
    return true;
  }

  void PumpFor(std::chrono::milliseconds duration)
  {
    PumpUntil([] { return false; }, duration);
  }

private:
  std::mutex m_mutex;
  std::condition_variable m_cv;
  std::deque<std::function<void()>> m_tasks;
};

class SearchApiDelegate : public SearchAPI::Delegate
{
public:
  void RunUITask(std::function<void()> fn) override { fn(); }
};

class AlongRouteSearchTest : public generator::tests_support::TestWithCustomMwms
{
public:
  AlongRouteSearchTest()
    : m_infoGetter(storage::CountryInfoReader::CreateCountryInfoGetter(GetPlatform()))
    , m_api(m_dataSource, m_storage, *m_infoGetter, 1 /* numThreads */, m_delegate)
  {
    generator::tests_support::TestPOI fuel1(At(10000.0, 50.0), "Fuel 1", "en");
    fuel1.SetTypes({{"amenity", "fuel"}});
    generator::tests_support::TestPOI fuel2(At(30000.0, -50.0), "", "en");
    fuel2.SetTypes({{"amenity", "fuel"}});
    fuel2.GetMetadata().Set(feature::Metadata::FMD_BRAND, "Aral");
    BuildCountry("Roadland", [&](generator::tests_support::TestMwmBuilder & builder)
    {
      builder.Add(fuel1);
      builder.Add(fuel2);
    });

    auto source = std::make_unique<FakeRouteSource>();
    m_source = source.get();
    m_source->m_snapshot = std::make_shared<sar::RouteSnapshot>();
    m_source->m_snapshot->m_points = MakeCorridor()->GetPoints();
    m_source->m_snapshot->m_routeId = 7;
    m_search = std::make_unique<AlongRouteSearch>(m_api, std::move(source), m_gui.GetRunner());
  }

  AlongRouteSearch::Request MakeRequest(std::vector<AlongRouteSearch::Update> & updates)
  {
    AlongRouteSearch::Request request;
    request.m_category = sar::Category::Fuel;
    request.m_onUpdate = [&updates](AlongRouteSearch::Update const & u) { updates.push_back(u); };
    return request;
  }

  static bool HasFinal(std::vector<AlongRouteSearch::Update> const & updates)
  {
    return !updates.empty() && !updates.back().m_refining;
  }

protected:
  storage::Storage m_storage;
  std::unique_ptr<storage::CountryInfoGetter> m_infoGetter;
  SearchApiDelegate m_delegate;
  SearchAPI m_api;
  GuiQueue m_gui;
  FakeRouteSource * m_source = nullptr;
  std::unique_ptr<AlongRouteSearch> m_search;
};

UNIT_CLASS_TEST(AlongRouteSearchTest, EstimatesThenRoutedDetours)
{
  // The viewport is never set in this test: the search must not wait for it.
  std::vector<AlongRouteSearch::Update> updates;
  auto const id = m_search->Search(MakeRequest(updates));
  TEST_GREATER(id, 0, ());
  TEST(m_gui.PumpUntil([&] { return HasFinal(updates); }), ());
  TEST_EQUAL(updates.size(), 2, ());
  TEST(updates[0].m_refining, ());
  TEST_EQUAL(updates[0].m_requestId, id, ());
  TEST_EQUAL(updates[0].m_routeId, 7, ());
  TEST_EQUAL(updates[0].m_results.size(), 2, ());
  TEST(!updates[0].m_results[0].m_detourRefined, ());
  TEST_EQUAL(updates[1].m_status, AlongRouteSearch::Status::Ok, ());
  TEST_EQUAL(updates[1].m_results.size(), 2, ());
  TEST(updates[1].m_results[0].m_detourRefined, ());
  TEST_EQUAL(m_search->GetDistanceAlongRoute(), 1234.0, ());

  TEST_EQUAL(AlongRouteSearch::GetTitle(updates[1].m_results[0]), "Fuel 1", ());
  TEST_EQUAL(AlongRouteSearch::GetTitle(updates[1].m_results[1]), "Aral", ());
  auto unnamed = updates[1].m_results[1];
  unnamed.m_brand.clear();
  TEST(!AlongRouteSearch::GetTitle(unnamed).empty(), ());

  TEST(m_search->AddStop(updates[1].m_results[0]), ());
  TEST_EQUAL(m_source->m_stops.size(), 1, ());
  TEST_EQUAL(m_source->m_stops[0].m_title, "Fuel 1", ());
  TEST(m_source->m_stops[0].m_pointType == RouteMarkType::Intermediate, ());

  // Only the final update.
  updates.clear();
  auto request = MakeRequest(updates);
  request.m_onlyFinalUpdate = true;
  TEST_GREATER(m_search->Search(std::move(request)), id, ());
  TEST(m_gui.PumpUntil([&] { return HasFinal(updates); }), ());
  TEST_EQUAL(updates.size(), 1, ());
  TEST(updates[0].m_results[0].m_detourRefined, ());
}

UNIT_CLASS_TEST(AlongRouteSearchTest, CancelAndNewerRequests)
{
  // A newer request replaces an older one: only the newer one reports.
  std::vector<AlongRouteSearch::Update> first, second;
  auto const id1 = m_search->Search(MakeRequest(first));
  auto const id2 = m_search->Search(MakeRequest(second));
  TEST_GREATER(id2, id1, ());
  TEST(m_gui.PumpUntil([&] { return HasFinal(second); }), ());
  m_gui.PumpFor(std::chrono::milliseconds(300));
  TEST(first.empty(), ());
  for (auto const & u : second)
    TEST_EQUAL(u.m_requestId, id2, ());

  // Cancel(): the listener is not called any more.
  std::vector<AlongRouteSearch::Update> cancelled;
  m_search->Search(MakeRequest(cancelled));
  m_search->Cancel();
  m_gui.PumpFor(std::chrono::milliseconds(500));
  TEST(cancelled.empty(), ());

  // The UI's "cancel all searches" leaves search along the route alone.
  std::vector<AlongRouteSearch::Update> kept;
  m_search->Search(MakeRequest(kept));
  m_api.CancelAllSearches();
  TEST(m_gui.PumpUntil([&] { return HasFinal(kept); }), ());
  TEST_EQUAL(kept.back().m_status, AlongRouteSearch::Status::Ok, ());

  // Cancelling the engine's request from outside still ends the request with an update.
  std::vector<AlongRouteSearch::Update> external;
  m_search->Search(MakeRequest(external));
  m_api.CancelSearch(search::Mode::AlongRoute);
  TEST(m_gui.PumpUntil([&] { return HasFinal(external); }), ());
  auto const status = external.back().m_status;
  TEST(status == AlongRouteSearch::Status::Cancelled || status == AlongRouteSearch::Status::Ok, ());
}

UNIT_CLASS_TEST(AlongRouteSearchTest, RouteChangedAndNoCarRoute)
{
  // The route is replaced while searching: the request ends with RouteChanged and no results.
  std::vector<AlongRouteSearch::Update> updates;
  m_search->Search(MakeRequest(updates));
  auto const oldSnapshot = m_source->m_snapshot;
  m_source->m_snapshot = std::make_shared<sar::RouteSnapshot>(*oldSnapshot);
  m_source->m_snapshot->m_routeId = 8;
  TEST(m_gui.PumpUntil([&] { return HasFinal(updates); }), ());
  TEST_EQUAL(updates.size(), 1, ());
  TEST_EQUAL(updates[0].m_status, AlongRouteSearch::Status::RouteChanged, ());
  TEST(updates[0].m_results.empty(), ());

  // Not a car route, or no route: nothing to search along.
  m_source->m_car = false;
  TEST_EQUAL(m_search->Search(MakeRequest(updates)), 0, ());
  m_source->m_car = true;
  m_source->m_snapshot.reset();
  TEST_EQUAL(m_search->Search(MakeRequest(updates)), 0, ());
}

// A search that can't start (no car route) still cancels the previous one.
UNIT_CLASS_TEST(AlongRouteSearchTest, NoCarRouteCancelsThePreviousSearch)
{
  std::vector<AlongRouteSearch::Update> first;
  TEST_GREATER(m_search->Search(MakeRequest(first)), 0, ());
  m_source->m_car = false;
  std::vector<AlongRouteSearch::Update> second;
  TEST_EQUAL(m_search->Search(MakeRequest(second)), 0, ());
  m_gui.PumpFor(std::chrono::seconds(2));
  TEST(first.empty(), ());
  TEST(second.empty(), ());
}

// SearchAPI doesn't keep the request (the route snapshot, the callbacks) after the search.
UNIT_CLASS_TEST(AlongRouteSearchTest, RequestIsReleased)
{
  std::vector<AlongRouteSearch::Update> updates;
  std::weak_ptr<sar::RouteSnapshot const> snapshot = m_source->m_snapshot;
  m_search->Search(MakeRequest(updates));
  // The route stays the same, the source keeps another copy of it.
  m_source->m_snapshot = std::make_shared<sar::RouteSnapshot>(*m_source->m_snapshot);
  TEST(m_gui.PumpUntil([&] { return HasFinal(updates); }), ());
  TEST_EQUAL(updates.back().m_status, AlongRouteSearch::Status::Ok, ());
  // The search thread drops its copy when it is done with the request.
  auto const deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!snapshot.expired() && std::chrono::steady_clock::now() < deadline)
    m_gui.PumpFor(std::chrono::milliseconds(50));
  TEST(snapshot.expired(), ());
}

UNIT_CLASS_TEST(AlongRouteSearchTest, Lifetime)
{
  // Destroyed with results still to come: the queued GUI tasks do nothing.
  std::vector<AlongRouteSearch::Update> updates;
  m_search->Search(MakeRequest(updates));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  m_search.reset();
  m_gui.PumpFor(std::chrono::milliseconds(500));
  TEST(updates.empty(), ());
}
}  // namespace along_route_search_tests
