#include "testing/testing.hpp"

#include "routing/routing_integration_tests/routing_test_tools.hpp"

#include "map/along_route_search.hpp"

#include "search/along_route.hpp"

#include "routing/route.hpp"

#include "geometry/mercator.hpp"

#include "base/cancellable.hpp"
#include "base/logging.hpp"
#include "base/timer.hpp"

#include <algorithm>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

// Shortcut: search along the route on real maps (GitHub issue #359). Needs the maps along the
// routes: Upper Bavaria, Middle and Lower Franconia, Hesse (Darmstadt), Ile-de-France, Oise and
// Somme.
namespace along_route_integration_tests
{
using namespace integration;
using namespace search::along_route;
using Side = RouteCorridor::Side;

struct Trip
{
  std::shared_ptr<routing::Route> m_route;
  std::shared_ptr<RouteCorridor const> m_corridor;
};

Trip BuildTrip(ms::LatLon const & from, ms::LatLon const & to)
{
  auto & components = GetVehicleComponents(routing::VehicleType::Car);
  auto const [route, code] =
      CalculateRoute(components, mercator::FromLatLon(from), m2::PointD::Zero(), mercator::FromLatLon(to));
  TEST_EQUAL(code, routing::RouterResultCode::NoError, ());
  TEST(route, ());

  base::Timer timer;
  auto const snapshot = MakeAlongRouteSnapshot(*route, 0.0 /* fromDistM */);
  auto const snapshotMs = timer.ElapsedMilliseconds();
  timer.Reset();
  Trip trip;
  trip.m_route = route;
  trip.m_corridor = std::make_shared<RouteCorridor const>(snapshot->m_points);
  LOG(LINFO, ("Route of", static_cast<int>(route->GetTotalDistanceMeters() / 1000), "km,", snapshot->m_points.size(),
              "points: snapshot in", snapshotMs, "ms, corridor in", timer.ElapsedMilliseconds(), "ms"));
  return trip;
}

Results Search(Trip const & trip, Params const & params)
{
  base::Cancellable const cancellable;
  return SearchAlongRoute(GetVehicleComponents(routing::VehicleType::Car).GetDataSource(), trip.m_corridor, params,
                          cancellable);
}

void CheckOrder(std::vector<Result> const & results, Params const & params)
{
  size_t bestCount = 0;
  for (size_t i = 0; i < results.size(); ++i)
  {
    auto const & r = results[i];
    TEST_GREATER_OR_EQUAL(r.m_distAheadM, 0.0, (r));
    TEST_LESS_OR_EQUAL(r.m_distAheadM, params.m_aheadM, (r));
    bestCount += r.m_best ? 1 : 0;
    if (i == 0)
      continue;
    auto const & prev = results[i - 1];
    // Far-carriageway results go last; each group is ordered by distance ahead.
    TEST(!prev.m_farCarriageway || r.m_farCarriageway, (prev, r));
    if (prev.m_farCarriageway == r.m_farCarriageway)
      TEST_LESS_OR_EQUAL(prev.m_distAheadM, r.m_distAheadM, (prev, r));
  }
  TEST_LESS_OR_EQUAL(bestCount, 1, ());
}

bool IsMotorwayServices(Result const & r)
{
  return r.m_roadClass == RoadClass::Motorway && r.m_motorwayServices;
}

// Estimated against routed detours, by group, for calibrating the detour model.
void LogCalibration(std::vector<Result> const & results)
{
  std::map<std::string, std::vector<double>> ratios;
  for (auto const & r : results)
  {
    if (!r.m_detourRefined)
      continue;
    std::string group;
    if (r.m_roadClass == RoadClass::Motorway || r.m_roadClass == RoadClass::Trunk)
      if (r.m_motorwayServices)
        group = (r.m_farCarriageway || r.m_estimatedDetourS > 500) ? "services far side" : "services near side";
      else
        group =
            r.m_offsetM <= DetourModel().m_servicesOffsetM ? "town <=350 m off motorway" : "town >350 m off motorway";
    else
      group = "ordinary road";
    LOG(LINFO, ("CAL", group, static_cast<int>(r.m_estimatedDetourS), static_cast<int>(r.m_detourS), r));
    ratios[group].push_back(r.m_detourS / std::max(r.m_estimatedDetourS, 1.0));
  }
  for (auto & [group, rs] : ratios)
  {
    std::sort(rs.begin(), rs.end());
    LOG(LINFO, ("CAL summary:", group, rs.size(), "results, routed/estimate median", rs[rs.size() / 2], "min",
                rs.front(), "max", rs.back()));
  }
}

// The A9 northbound from Munich to Nuremberg. Its services are mapped per carriageway (Fürholzen
// Ost and West, Holledau, Köschinger Forst, Altmühltal...): the ones on the right are a short stop,
// the ones on the left need a turn at the next junction.
UNIT_TEST(AlongRoute_A9_MunichNuremberg_Fuel)
{
  auto const trip = BuildTrip({48.1765, 11.5935} /* München-Schwabing */, {49.4040, 11.1365} /* Nürnberg-Süd */);

  Params params;
  SetCategory(params, Category::Fuel);
  params.m_aheadM = 170000.0;
  // All of them, to check both carriageways.
  params.m_maxResults = 500;

  base::Timer timer;
  auto results = Search(trip, params);
  LOG(LINFO, ("A9 fuel search:", results.m_items.size(), "results in", timer.ElapsedMilliseconds(), "ms"));
  TEST_EQUAL(results.m_status, Results::Status::Ok, ());
  CheckOrder(results.m_items, params);

  size_t nearSide = 0;
  size_t farSide = 0;
  for (auto const & r : results.m_items)
  {
    if (!IsMotorwayServices(r))
      continue;
    (r.m_farCarriageway ? farSide : nearSide) += 1;
    // Northbound in right-hand traffic: the far carriageway is on the left.
    TEST_EQUAL(r.m_farCarriageway, r.m_side == Side::Left, (r));
  }
  TEST_GREATER(nearSide, 2, (results.m_items));
  TEST_GREATER(farSide, 2, (results.m_items));

  // Route all motorway services, so that both sides are refined.
  auto & router = GetVehicleComponents(routing::VehicleType::Car).GetRouter();
  AlongRouteRefineParams refineParams;
  refineParams.m_topN = results.m_items.size();
  timer.Reset();
  AlongRouteCancellable cancellable;
  size_t const candidates = results.m_items.size();
  size_t const refined =
      RefineAlongRouteDetours(router, *trip.m_corridor, 0.0, results.m_items, params, refineParams, cancellable);
  LOG(LINFO, ("Refined", refined, "of", candidates, "detours in", timer.ElapsedMilliseconds(), "ms;",
              results.m_items.size(), "results left under the detour cap or on the far carriageway"));
  for (auto const & r : results.m_items)
    LOG(LINFO, (r));
  LogCalibration(results.m_items);
  TEST_GREATER(refined, candidates / 2, ());
  CheckOrder(results.m_items, params);

  size_t cheapNearSide = 0;
  size_t expensiveFarSide = 0;
  for (auto const & r : results.m_items)
  {
    if (!IsMotorwayServices(r) || !r.m_detourRefined)
      continue;
    if (r.m_side == Side::Right)
    {
      cheapNearSide += r.m_detourS < 3 * 60 ? 1 : 0;
    }
    else
    {
      // The far side is either still flagged or found to be reachable cheaply (services that
      // serve both directions).
      TEST(r.m_farCarriageway || r.m_detourS < refineParams.m_farCarriagewayMinDetourS, (r));
      expensiveFarSide += r.m_detourS > 8 * 60 ? 1 : 0;
    }
  }
  TEST_GREATER(cheapNearSide, 2, ());
  TEST_GREATER(expensiveFarSide, 1, ());

  // The best result is a station the driver can reach directly.
  for (auto const & r : results.m_items)
    if (r.m_best)
      TEST(!r.m_farCarriageway, (r));
}

// Later in the trip: nothing behind the user, and the horizon holds.
UNIT_TEST(AlongRoute_A9_MunichNuremberg_FromTheMiddle)
{
  auto const trip = BuildTrip({48.1765, 11.5935}, {49.4040, 11.1365});

  Params params;
  SetCategory(params, Category::RestArea);
  params.m_fromDistM = 60000.0;
  params.m_aheadS = 30 * 60;
  params.m_aheadM = 1e6;
  auto const results = Search(trip, params);
  TEST(!results.m_items.empty(), ());
  double const fromTimeS = trip.m_corridor->GetTimeAtDist(params.m_fromDistM);
  for (auto const & r : results.m_items)
  {
    LOG(LINFO, (r));
    TEST_GREATER_OR_EQUAL(r.m_distAlongM, params.m_fromDistM, (r));
    TEST_LESS_OR_EQUAL(r.m_timeAlongS - fromTimeS, params.m_aheadS + 1.0, (r));
  }
}

// The A1 north from Paris into the Somme: EV chargers carry their socket data in maps 261105.
UNIT_TEST(AlongRoute_A1_ParisSomme_EvCharging)
{
  auto const trip = BuildTrip({48.8990, 2.3594} /* Porte de la Chapelle */, {49.9290, 2.9330} /* Péronne */);

  Params params;
  SetCategory(params, Category::EvCharging);
  params.m_aheadM = 160000.0;
  params.m_maxResults = 30;

  base::Timer timer;
  auto const results = Search(trip, params);
  LOG(LINFO, ("A1 EV search:", results.m_items.size(), "results in", timer.ElapsedMilliseconds(), "ms"));
  CheckOrder(results.m_items, params);

  size_t withSockets = 0;
  for (auto const & r : results.m_items)
  {
    LOG(LINFO, (r, r.m_chargeSockets));
    withSockets += r.m_chargeSockets.empty() ? 0 : 1;
  }
  TEST_GREATER(withSockets, 2, (results.m_items));
}

// A long route over several mwms: how long the snapshot, the corridor and the search take.
UNIT_TEST(AlongRoute_Timing_MunichFrankfurt)
{
  auto const trip = BuildTrip({48.1765, 11.5935} /* München */, {50.1040, 8.6730} /* Frankfurt */);
  TEST_GREATER(trip.m_route->GetTotalDistanceMeters(), 350000.0, ());

  // The first pass reads the mwms from disk, the second one finds them in the caches.
  for (char const * pass : {"cold", "warm"})
    for (auto const category : {Category::Fuel, Category::EvCharging, Category::RestArea, Category::Food})
    {
      Params params;
      SetCategory(params, category);

      params.m_aheadM = 1e7;
      base::Timer timer;
      auto const full = Search(trip, params);
      auto const fullMs = timer.ElapsedMilliseconds();

      params.m_aheadM = 150000.0;
      params.m_fromDistM = 100000.0;
      timer.Reset();
      auto const slice = Search(trip, params);
      auto const sliceMs = timer.ElapsedMilliseconds();

      LOG(LINFO, (pass, category, ": full route", fullMs, "ms,", full.m_items.size(), "results; 150 km slice", sliceMs,
                  "ms,", slice.m_items.size(), "results"));
      TEST_EQUAL(full.m_status, Results::Status::Ok, ());
      TEST(!full.m_items.empty(), (category));
    }
}

// The refiner thread with its own router, as the app uses it.
UNIT_TEST(AlongRoute_DetourRefinerThread)
{
  auto const trip = BuildTrip({48.1765, 11.5935}, {49.4040, 11.1365});
  Params params;
  SetCategory(params, Category::Fuel);
  auto const results = Search(trip, params);
  TEST(!results.m_items.empty(), ());

  auto & components = GetVehicleComponents(routing::VehicleType::Car);
  std::vector<platform::LocalCountryFile> localFiles;
  GetAllLocalFiles(localFiles);
  static traffic::TrafficCache const kNoTraffic;
  auto factory = [&components, localFiles]() -> std::unique_ptr<routing::IRouter>
  {
    return CreateVehicleRouter(components.GetDataSource(), components.GetCountryInfoGetter(), kNoTraffic, localFiles,
                               routing::VehicleType::Car);
  };

  std::mutex mutex;
  std::condition_variable cv;
  bool done = false;
  std::vector<Result> refined;
  size_t refinedCount = 0;

  AlongRouteDetourRefiner refiner(std::chrono::seconds(1) /* idleTimeout */);
  // The first request is replaced by the second one.
  refiner.Refine(factory, 0, trip.m_corridor, 0.0, results.m_items, params, {},
                 [](std::vector<Result> &&, size_t, bool) {});
  refiner.Refine(factory, 0, trip.m_corridor, 0.0, results.m_items, params, {},
                 [&](std::vector<Result> && rs, size_t count, bool cancelled)
  {
    TEST(!cancelled, ());
    std::lock_guard lock(mutex);
    refined = std::move(rs);
    refinedCount = count;
    done = true;
    cv.notify_one();
  });

  std::unique_lock lock(mutex);
  TEST(cv.wait_for(lock, std::chrono::seconds(120), [&] { return done; }), ());
  TEST_LESS_OR_EQUAL(refined.size(), results.m_items.size(), ());
  TEST_GREATER(refinedCount, 0, ());
  for (auto const & r : refined)
    LOG(LINFO, (r));
}
}  // namespace along_route_integration_tests
