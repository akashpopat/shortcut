#include "testing/testing.hpp"

#include "search/search_tests_support/helpers.hpp"

#include "generator/generator_tests_support/test_feature.hpp"
#include "generator/generator_tests_support/test_mwm_builder.hpp"

#include "search/along_route.hpp"
#include "search/search_params.hpp"

#include "indexer/classificator.hpp"
#include "indexer/feature_meta.hpp"

#include "geometry/mercator.hpp"

#include "base/cancellable.hpp"
#include "base/string_utils.hpp"

#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <vector>

namespace along_route_test
{
using namespace generator::tests_support;
using namespace search::along_route;
using Side = RouteCorridor::Side;

class AlongRouteTest : public search::tests_support::SearchTest
{
public:
  DataSource const & GetDataSource() const { return m_dataSource; }

  // Through the search engine, as the app runs it: Mode::AlongRoute.
  Results SearchWithEngine(std::shared_ptr<RouteCorridor const> const & corridor, Params const & params,
                           search::SearchParams::TimeDurationT timeout = search::SearchParams::kDefaultTimeout)
  {
    auto snapshot = std::make_shared<RouteSnapshot>();
    snapshot->m_points = corridor->GetPoints();
    snapshot->m_fromDistM = params.m_fromDistM;

    std::promise<Results> promise;
    auto future = promise.get_future();
    search::AlongRouteRequest request;
    request.m_snapshot = snapshot;
    request.m_params = std::make_shared<Params const>(params);
    request.m_onResults = [&promise](Results const & results) { promise.set_value(results); };

    search::SearchParams searchParams;
    searchParams.m_mode = search::Mode::AlongRoute;
    searchParams.m_timeout = timeout;
    searchParams.m_alongRoute = std::make_shared<search::AlongRouteRequest const>(std::move(request));
    m_engine.Search(searchParams);
    TEST(future.wait_for(std::chrono::seconds(30)) == std::future_status::ready, ());
    return future.get();
  }

  Results Search(std::shared_ptr<RouteCorridor const> const & corridor, Params const & params)
  {
    base::Cancellable const cancellable;
    return SearchAlongRoute(GetDataSource(), corridor, params, cancellable);
  }
};

m2::PointD At(double alongM, double northM)
{
  return mercator::FromLatLon(northM / 110574.0, alongM / 111319.49);
}

// 60 km eastbound at 25 m/s; the second half (from 30 km) is a motorway if asked.
std::shared_ptr<RouteCorridor const> MakeCorridor(bool motorwaySecondHalf = false)
{
  std::vector<RoutePoint> pts;
  for (double d = 0.0; d <= 60000.0; d += 500.0)
  {
    RoutePoint p;
    p.m_point = At(d, 0.0);
    p.m_distM = d;
    p.m_timeS = d / 25.0;
    p.m_roadClass = (motorwaySecondHalf && d > 30000.0) ? RoadClass::Motorway : RoadClass::Other;
    pts.push_back(p);
  }
  return std::make_shared<RouteCorridor const>(std::move(pts));
}

Params FuelParams()
{
  Params params;
  SetCategory(params, Category::Fuel);
  return params;
}

UNIT_CLASS_TEST(AlongRouteTest, FuelAndChargersAhead)
{
  TestPOI fuelNear(At(30000.0, 50.0), "Roadside fuel", "en");
  fuelNear.SetTypes({{"amenity", "fuel"}});
  fuelNear.GetMetadata().Set(feature::Metadata::FMD_BRAND, "Aral");
  TestPOI fuelSoonButOff(At(5000.0, 1200.0), "Village fuel", "en");
  fuelSoonButOff.SetTypes({{"amenity", "fuel"}});
  TestPOI fuelBehind(At(1000.0, 20.0), "Fuel behind", "en");
  fuelBehind.SetTypes({{"amenity", "fuel"}});
  TestPOI fuelTooFar(At(20000.0, 4000.0), "Fuel off the corridor", "en");
  fuelTooFar.SetTypes({{"amenity", "fuel"}});
  TestPOI fuelBeyond(At(59000.0, 0.0), "Fuel beyond the horizon", "en");
  fuelBeyond.SetTypes({{"amenity", "fuel"}});
  // Just beyond the 52 km horizon, but inside the slice rect, which is inflated by the corridor.
  TestPOI fuelJustBeyond(At(53000.0, 30.0), "Fuel just beyond the horizon", "en");
  fuelJustBeyond.SetTypes({{"amenity", "fuel"}});
  TestPOI cafe(At(10000.0, 10.0), "Cafe", "en");
  cafe.SetTypes({{"amenity", "cafe"}});

  TestPOI carCharger(At(15000.0, 100.0), "Car charger", "en");
  carCharger.SetTypes({{"amenity", "charging_station", "motorcar"}});
  carCharger.GetMetadata().Set(feature::Metadata::FMD_CHARGE_SOCKETS, "type2_combo|4|300;type2|2|22");
  TestPOI bikeCharger(At(16000.0, 100.0), "Bike charger", "en");
  bikeCharger.SetTypes({{"amenity", "charging_station", "bicycle"}, {"amenity", "charging_station", "small"}});
  // bicycle=yes + motorcar=yes gives both subtypes (see osm_type_test.cpp): it stays.
  TestPOI carAndBikeCharger(At(17000.0, 100.0), "Car and bike charger", "en");
  carAndBikeCharger.SetTypes({{"amenity", "charging_station", "bicycle"},
                              {"amenity", "charging_station", "motorcar"},
                              {"amenity", "charging_station", "small"}});
  TestPOI motorcycleCharger(At(18000.0, 100.0), "Motorcycle charger", "en");
  motorcycleCharger.SetTypes({{"amenity", "charging_station", "motorcycle"}});
  TestPOI noCarCharger(At(19000.0, 100.0), "Charger with motorcar=no", "en");
  noCarCharger.SetTypes({{"amenity", "charging_station", "carless"}});
  // No vehicle tags at all: for cars.
  TestPOI plainCharger(At(20000.0, 100.0), "Plain charger", "en");
  plainCharger.SetTypes({{"amenity", "charging_station"}});

  BuildCountry("Roadland", [&](TestMwmBuilder & builder)
  {
    for (auto const * poi :
         {&fuelNear, &fuelSoonButOff, &fuelBehind, &fuelTooFar, &fuelBeyond, &fuelJustBeyond, &cafe, &carCharger,
          &bikeCharger, &carAndBikeCharger, &motorcycleCharger, &noCarCharger, &plainCharger})
      builder.Add(*poi);
  });

  auto const corridor = MakeCorridor();

  {
    Params params = FuelParams();
    params.m_fromDistM = 2000.0;
    params.m_aheadM = 50000.0;
    params.m_maxOffsetM = 1500.0;

    auto const rs = Search(corridor, params);
    TEST_EQUAL(rs.m_status, Results::Status::Ok, ());
    auto const & items = rs.m_items;
    // fuelSoonButOff (3 km ahead, ~5 min detour) and fuelNear (28 km ahead, ~no detour), in
    // distance-ahead order.
    TEST_EQUAL(items.size(), 2, (items));

    TEST_ALMOST_EQUAL_ABS(items[0].m_distAheadM, 3000.0, 100.0, ());
    TEST_GREATER(items[0].m_detourS, 250.0, ());
    TEST_EQUAL(items[0].m_side, Side::Left, ());
    TEST_EQUAL(items[0].m_name, "Village fuel", ());
    TEST(!items[0].m_best, ());

    // Score: fuelNear = 0.1 * 1120 s + ~13 s = ~125; fuelSoonButOff = 0.1 * 120 + ~302 = ~314.
    TEST_ALMOST_EQUAL_ABS(items[1].m_distAheadM, 28000.0, 100.0, ());
    TEST_LESS(items[1].m_detourS, 30.0, ());
    TEST(items[1].m_best, ());
    TEST(!items[1].m_detourRefined, ());
    TEST_EQUAL(items[1].m_name, "Roadside fuel", ());
    TEST_EQUAL(items[1].m_brand, "Aral", ());
    TEST_EQUAL(items[1].m_type, classif().GetTypeByPath({"amenity", "fuel"}), ());

    // With a 3-minute detour cap only the roadside station is left.
    params.m_maxDetourS = 180.0;
    TEST_EQUAL(Search(corridor, params).m_items.size(), 1, ());

    // A 20-minute horizon (30 km at 25 m/s from 2 km): fuelNear at 30 km is just inside.
    params.m_maxDetourS = 15 * 60;
    params.m_aheadM = 1e6;
    params.m_aheadS = 20 * 60;
    TEST_EQUAL(Search(corridor, params).m_items.size(), 2, ());
    // 10 minutes: only the village station.
    params.m_aheadS = 10 * 60;
    auto const soon = Search(corridor, params).m_items;
    TEST_EQUAL(soon.size(), 1, ());
    TEST_EQUAL(soon[0].m_name, "Village fuel", ());
  }

  {
    Params params;
    SetCategory(params, Category::EvCharging);
    params.m_fromDistM = 0.0;

    auto const rs = Search(corridor, params).m_items;
    TEST_EQUAL(rs.size(), 3, (rs));
    TEST_ALMOST_EQUAL_ABS(rs[0].m_distAheadM, 15000.0, 100.0, ());
    TEST_EQUAL(rs[0].m_chargeSockets, "type2_combo|4|300;type2|2|22", ());
    TEST_EQUAL(rs[1].m_name, "Car and bike charger", ());
    TEST_EQUAL(rs[2].m_name, "Plain charger", ());
  }

  {
    // Cancelled before the start: nothing.
    base::Cancellable cancellable;
    cancellable.Cancel();
    auto const rs = SearchAlongRoute(GetDataSource(), corridor, FuelParams(), cancellable);
    TEST_EQUAL(rs.m_status, Results::Status::Cancelled, ());
    TEST(rs.m_items.empty(), ());
  }
}

UNIT_CLASS_TEST(AlongRouteTest, MotorwayCorridorAndCarriageways)
{
  // Ordinary road up to 30 km, motorway after it. 2 km off is outside the ordinary corridor
  // (1.5 km) but inside the motorway one (2.5 km).
  TestPOI townOffRoad(At(10000.0, 2000.0), "Town fuel by the road", "en");
  townOffRoad.SetTypes({{"amenity", "fuel"}});
  TestPOI townOffMotorway(At(40000.0, 2000.0), "Town fuel by the motorway", "en");
  townOffMotorway.SetTypes({{"amenity", "fuel"}});
  // Services directly on the motorway, on both sides (eastbound: right is south).
  TestPOI servicesRight(At(45000.0, -80.0), "Services south", "en");
  servicesRight.SetTypes({{"amenity", "fuel"}});
  TestPOI servicesLeft(At(46000.0, 80.0), "Services north", "en");
  servicesLeft.SetTypes({{"amenity", "fuel"}});

  BuildCountry("Motorwayland", [&](TestMwmBuilder & builder)
  {
    for (auto const * poi : {&townOffRoad, &townOffMotorway, &servicesRight, &servicesLeft})
      builder.Add(*poi);
  });

  auto const corridor = MakeCorridor(true /* motorwaySecondHalf */);
  Params params = FuelParams();
  params.m_aheadM = 60000.0;

  auto const rs = Search(corridor, params).m_items;
  TEST_EQUAL(rs.size(), 3, (rs));
  // Reachable ones by distance ahead, then the far carriageway.
  TEST_EQUAL(rs[0].m_name, "Town fuel by the motorway", ());
  TEST_EQUAL(rs[0].m_roadClass, RoadClass::Motorway, ());
  TEST_GREATER(rs[0].m_detourS, params.m_detour.m_motorwayExitPenaltyS, ());
  TEST(!rs[0].m_farCarriageway, ());

  TEST_EQUAL(rs[1].m_name, "Services south", ());
  TEST_EQUAL(rs[1].m_side, Side::Right, ());
  TEST_LESS(rs[1].m_detourS, 180.0, ());
  TEST(!rs[1].m_farCarriageway, ());
  TEST(rs[1].m_best, ());

  TEST_EQUAL(rs[2].m_name, "Services north", ());
  TEST_EQUAL(rs[2].m_side, Side::Left, ());
  TEST(rs[2].m_farCarriageway, ());
  TEST_GREATER(rs[2].m_detourS, params.m_detour.m_farCarriagewayPenaltyS, ());

  // A narrower motorway corridor drops the town.
  params.m_maxOffsetMotorwayM = 1500.0;
  TEST_EQUAL(Search(corridor, params).m_items.size(), 2, ());
}

UNIT_CLASS_TEST(AlongRouteTest, LeftHandTraffic)
{
  TestPOI servicesSouth(At(45000.0, -80.0), "Services south", "en");
  servicesSouth.SetTypes({{"highway", "services"}});
  TestPOI servicesNorth(At(46000.0, 80.0), "Services north", "en");
  servicesNorth.SetTypes({{"highway", "rest_area"}});

  BuildCountry("Lefthandland", [&](TestMwmBuilder & builder)
  {
    builder.SetLeftHandTraffic(true);
    builder.Add(servicesSouth);
    builder.Add(servicesNorth);
  });

  Params params;
  SetCategory(params, Category::RestArea);
  auto const rs = Search(MakeCorridor(true /* motorwaySecondHalf */), params).m_items;
  TEST_EQUAL(rs.size(), 2, (rs));
  // Driving on the left: the north side (left of an eastbound road) is the near one.
  TEST_EQUAL(rs[0].m_name, "Services north", ());
  TEST(rs[0].m_leftHandTraffic, ());
  TEST(!rs[0].m_farCarriageway, ());
  TEST(rs[0].m_best, ());
  TEST_EQUAL(rs[1].m_name, "Services south", ());
  TEST(rs[1].m_farCarriageway, ());
}
UNIT_CLASS_TEST(AlongRouteTest, Engine)
{
  TestPOI fuel(At(30000.0, 50.0), "Roadside fuel", "en");
  fuel.SetTypes({{"amenity", "fuel"}});
  BuildCountry("Engineland", [&](TestMwmBuilder & builder) { builder.Add(fuel); });

  auto const corridor = MakeCorridor();
  auto const rs = SearchWithEngine(corridor, FuelParams());
  TEST_EQUAL(rs.m_status, Results::Status::Ok, ());
  TEST_EQUAL(rs.m_items.size(), 1, ());
  TEST_EQUAL(rs.m_items[0].m_name, "Roadside fuel", ());
  TEST(rs.m_corridor, ());

  // No time at all: the search stops at once and says so.
  auto const timedOut = SearchWithEngine(corridor, FuelParams(), std::chrono::milliseconds(0));
  TEST_EQUAL(timedOut.m_status, Results::Status::TimedOut, ());
  TEST(timedOut.m_items.empty(), ());
}

UNIT_CLASS_TEST(AlongRouteTest, ParkingExclusions)
{
  std::vector<TestPOI> lots;
  std::vector<std::vector<std::string>> const kept = {
      {"amenity", "parking"}, {"amenity", "parking", "fee"}, {"amenity", "parking", "underground"}};
  std::vector<std::vector<std::string>> const dropped = {
      {"amenity", "parking", "private"},
      {"amenity", "parking", "no-access"},
      {"amenity", "parking", "customers"},
      {"amenity", "parking", "underground", "private"},
      {"amenity", "parking", "street_side", "private"},
      {"amenity", "parking", "lane", "private"},
  };
  lots.reserve(kept.size() + dropped.size());
  double along = 1000.0;
  for (auto const * group : {&kept, &dropped})
  {
    for (auto const & path : *group)
    {
      lots.emplace_back(At(along, 50.0), strings::JoinStrings(path, "-"), "en");
      lots.back().SetTypes({classif().GetTypeByPath(path)});
      along += 1000.0;
    }
  }
  BuildCountry("Parkingland", [&](TestMwmBuilder & builder)
  {
    for (auto const & lot : lots)
      builder.Add(lot);
  });

  Params params;
  SetCategory(params, Category::Parking);
  auto const rs = Search(MakeCorridor(), params).m_items;
  std::vector<std::string> names;
  for (auto const & r : rs)
    names.push_back(r.m_name);
  TEST_EQUAL(names, (std::vector<std::string>{"amenity-parking", "amenity-parking-fee", "amenity-parking-underground"}),
             ());
}

UNIT_CLASS_TEST(AlongRouteTest, ServicesOrTownByTheMotorway)
{
  // Both 200 m north of the motorway (the far side when driving east on the right). One is at a
  // services area: services on the other carriageway. The other is in a town behind a junction:
  // reachable from both carriageways, with the exit penalty.
  TestPOI services(At(40000.0, 250.0), "Services", "en");
  services.SetTypes({{"highway", "services"}});
  TestPOI servicesFuel(At(40100.0, 200.0), "Services fuel", "en");
  servicesFuel.SetTypes({{"amenity", "fuel"}});
  TestPOI townFuel(At(50000.0, 200.0), "Town fuel", "en");
  townFuel.SetTypes({{"amenity", "fuel"}});

  BuildCountry("Junctionland", [&](TestMwmBuilder & builder)
  {
    builder.Add(services);
    builder.Add(servicesFuel);
    builder.Add(townFuel);
  });

  Params params = FuelParams();
  params.m_aheadM = 60000.0;
  auto const rs = Search(MakeCorridor(true /* motorwaySecondHalf */), params).m_items;
  TEST_EQUAL(rs.size(), 2, (rs));
  TEST_EQUAL(rs[0].m_name, "Town fuel", ());
  TEST(!rs[0].m_motorwayServices, ());
  TEST(!rs[0].m_farCarriageway, ());
  TEST_GREATER(rs[0].m_detourS, params.m_detour.m_motorwayExitPenaltyS, ());
  TEST_EQUAL(rs[1].m_name, "Services fuel", ());
  TEST(rs[1].m_motorwayServices, ());
  TEST(rs[1].m_farCarriageway, ());
}
}  // namespace along_route_test
