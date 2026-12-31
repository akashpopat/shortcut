#include "testing/testing.hpp"

#include "search/along_route.hpp"

#include "geometry/mercator.hpp"

#include <set>
#include <string>
#include <vector>

namespace along_route_tests
{
using namespace search::along_route;
using Side = RouteCorridor::Side;

// A straight route heading east along a parallel near the equator, |lengthM| long, at 25 m/s.
std::vector<RoutePoint> MakeEastboundRoute(double lengthM, double stepM, RoadClass roadClass)
{
  std::vector<RoutePoint> pts;
  for (double d = 0.0; d <= lengthM + 1e-6; d += stepM)
  {
    RoutePoint p;
    p.m_point = mercator::FromLatLon(0.0, d / 111319.49);  // ~111.3 km per degree at the equator.
    p.m_distM = d;
    p.m_timeS = d / 25.0;
    p.m_roadClass = roadClass;
    pts.push_back(p);
  }
  return pts;
}

m2::PointD At(double alongM, double northM)
{
  return mercator::FromLatLon(northM / 110574.0, alongM / 111319.49);
}

UNIT_TEST(AlongRoute_ProjectStraightRoute)
{
  RouteCorridor const corridor(MakeEastboundRoute(100000.0, 1000.0, RoadClass::Other));

  auto const p = corridor.Project(At(42300.0, 500.0), 2000.0 /* maxOffsetM */, 0.0 /* minDistAlongM */);
  TEST(p, ());
  TEST_ALMOST_EQUAL_ABS(p->m_distAlongM, 42300.0, 50.0, ());
  TEST_ALMOST_EQUAL_ABS(p->m_offsetM, 500.0, 10.0, ());
  TEST_ALMOST_EQUAL_ABS(p->m_timeAlongS, 42300.0 / 25.0, 5.0, ());
  TEST_EQUAL(p->m_side, Side::Left, ());  // North of an eastbound road.

  auto const right = corridor.Project(At(10000.0, -300.0), 2000.0, 0.0);
  TEST(right, ());
  TEST_EQUAL(right->m_side, Side::Right, ());

  // Too far from the road.
  TEST(!corridor.Project(At(42300.0, 2500.0), 2000.0, 0.0), ());
  // Behind the user.
  TEST(!corridor.Project(At(42300.0, 100.0), 2000.0, 50000.0), ());
  // Ahead of the user on the same segment counts, behind on the same segment does not.
  TEST(corridor.Project(At(50600.0, 100.0), 2000.0, 50500.0), ());
  TEST(!corridor.Project(At(50400.0, 100.0), 2000.0, 50500.0), ());
}

UNIT_TEST(AlongRoute_ProjectPrefersNearestPassThenEarliest)
{
  // East for 10 km, then back west 200 m further north: an out-and-back route.
  std::vector<RoutePoint> pts;
  auto add = [&](double alongM, double northM, double distM)
  {
    RoutePoint p;
    p.m_point = At(alongM, northM);
    p.m_distM = distM;
    p.m_timeS = distM / 25.0;
    pts.push_back(p);
  };
  add(0.0, 0.0, 0.0);
  add(10000.0, 0.0, 10000.0);
  add(10000.0, 200.0, 10200.0);
  add(0.0, 200.0, 20200.0);
  RouteCorridor const corridor(std::move(pts));

  // 50 m north of the outbound leg: the outbound leg is nearer.
  auto const p = corridor.Project(At(3000.0, 50.0), 1000.0, 0.0);
  TEST(p, ());
  TEST_ALMOST_EQUAL_ABS(p->m_distAlongM, 3000.0, 50.0, ());

  // Once the outbound leg is behind the user, the same POI projects onto the return leg.
  auto const back = corridor.Project(At(3000.0, 50.0), 1000.0, 12000.0);
  TEST(back, ());
  TEST_ALMOST_EQUAL_ABS(back->m_distAlongM, 10200.0 + 7000.0, 50.0, ());
  TEST_EQUAL(back->m_side, Side::Left, ());  // South of a westbound road is its left.
}

UNIT_TEST(AlongRoute_SliceRect)
{
  RouteCorridor const corridor(MakeEastboundRoute(100000.0, 1000.0, RoadClass::Other));
  auto const r = corridor.GetSliceRect(20000.0, 30000.0, 1000.0);
  TEST(r.IsPointInside(At(25000.0, 900.0)), ());
  TEST(!r.IsPointInside(At(25000.0, 1500.0)), ());
  TEST(!r.IsPointInside(At(40000.0, 0.0)), ());
  TEST(!r.IsPointInside(At(10000.0, 0.0)), ());
}

UNIT_TEST(AlongRoute_DetourEstimate)
{
  DetourModel const model;
  RouteCorridor::Projection p;
  bool const services = true;

  // On an ordinary road, a POI at the roadside costs nothing.
  p.m_offsetM = 0.0;
  p.m_side = Side::On;
  TEST_ALMOST_EQUAL_ABS(EstimateDetourS(p, false /* leftHandTraffic */, !services, model), 0.0, 1e-9, ());

  // 1 km away from an ordinary road: there and back at 40 km/h with 1.4 tortuosity, about 4 min.
  p.m_offsetM = 1000.0;
  p.m_side = Side::Left;
  TEST_ALMOST_EQUAL_ABS(EstimateDetourS(p, false, !services, model), 2 * 1000.0 * 1.4 / (40.0 / 3.6), 1e-6, ());

  // Motorway services on the driving side are cheap; on the other carriageway they are not.
  p.m_roadClass = RoadClass::Motorway;
  p.m_offsetM = 150.0;
  p.m_side = Side::Right;
  double const sameSide = EstimateDetourS(p, false, services, model);
  p.m_side = Side::Left;
  double const otherSide = EstimateDetourS(p, false, services, model);
  TEST_ALMOST_EQUAL_ABS(sameSide, 2 * 150.0 * 1.4 / (40.0 / 3.6) + model.m_servicesPenaltyS, 1e-6, ());
  TEST_GREATER(otherSide, sameSide + 500.0, ());
  TEST(IsMotorwayServices(p, services, model), ());
  TEST(IsOnFarCarriageway(p, false, services, model), ());
  // In left-hand traffic it's the other way round.
  TEST_ALMOST_EQUAL_ABS(EstimateDetourS(p, true /* leftHandTraffic */, services, model), sameSide, 1e-6, ());
  TEST(!IsOnFarCarriageway(p, true, services, model), ());

  // 150 m from the motorway but not at services: a town behind a junction, reachable from both
  // carriageways.
  TEST(!IsMotorwayServices(p, !services, model), ());
  TEST(!IsOnFarCarriageway(p, false, !services, model), ());
  double const townBySide = EstimateDetourS(p, false, !services, model);
  TEST_ALMOST_EQUAL_ABS(townBySide, 2 * 150.0 * 1.4 / (40.0 / 3.6) + model.m_motorwayExitPenaltyS, 1e-6, ());
  // Right next to the carriageway it is services even without a services area.
  p.m_offsetM = 60.0;
  TEST(IsMotorwayServices(p, !services, model), ());
  TEST(IsOnFarCarriageway(p, false, !services, model), ());
  p.m_offsetM = 150.0;

  // A trunk road may be a single carriageway: no far-carriageway penalty.
  p.m_roadClass = RoadClass::Trunk;
  TEST(!IsOnFarCarriageway(p, false, services, model), ());
  TEST_ALMOST_EQUAL_ABS(EstimateDetourS(p, false, services, model), sameSide, 1e-6, ());
  p.m_roadClass = RoadClass::Motorway;

  // A POI in a town 1.5 km from a motorway: exit penalty applies whatever the side.
  p.m_offsetM = 1500.0;
  p.m_side = Side::Left;
  double const town = EstimateDetourS(p, false, services, model);
  TEST_GREATER(town, model.m_motorwayExitPenaltyS, ());
  TEST(!IsOnFarCarriageway(p, false, services, model), ());
  p.m_side = Side::Right;
  TEST_ALMOST_EQUAL_ABS(EstimateDetourS(p, false, services, model), town, 1e-6, ());
}

UNIT_TEST(AlongRoute_RankResults)
{
  Params params;
  params.m_maxResults = 2;
  params.m_maxDetourS = 600.0;

  std::vector<Result> rs(4);
  // Close but with a 5-minute detour.
  rs[0].m_timeAheadS = 60.0;
  rs[0].m_detourS = 300.0;
  rs[0].m_distAheadM = 1500.0;
  // 20 minutes ahead, no detour: wins (0 + 0.1 * 1200 = 120 < 306).
  rs[1].m_timeAheadS = 1200.0;
  rs[1].m_detourS = 0.0;
  rs[1].m_distAheadM = 30000.0;
  // Too big a detour, dropped.
  rs[2].m_timeAheadS = 10.0;
  rs[2].m_detourS = 900.0;
  // Far ahead, small detour: loses to the first two.
  rs[3].m_timeAheadS = 5400.0;
  rs[3].m_detourS = 30.0;
  rs[3].m_distAheadM = 140000.0;

  RankResults(rs, params);
  TEST_EQUAL(rs.size(), 2, ());
  TEST_EQUAL(rs[0].m_distAheadM, 30000.0, ());
  TEST_EQUAL(rs[1].m_distAheadM, 1500.0, ());

  // For display: by distance ahead, the best score marked.
  OrderResults(rs, params);
  TEST_EQUAL(rs[0].m_distAheadM, 1500.0, ());
  TEST(!rs[0].m_best, ());
  TEST_EQUAL(rs[1].m_distAheadM, 30000.0, ());
  TEST(rs[1].m_best, ());
}

UNIT_TEST(AlongRoute_RankResultsSpreadsAlongTheHorizon)
{
  // 20 POIs in the first 10 km with no detour, and 4 more further on with a small one: the global
  // top 5 would all be in the first 10 km.
  Params params;
  params.m_maxResults = 5;
  params.m_distanceBands = 5;
  std::vector<Result> rs;
  for (int i = 0; i < 20; ++i)
  {
    Result r;
    r.m_distAlongM = r.m_distAheadM = 500.0 * i;
    r.m_timeAheadS = r.m_distAheadM / 25.0;
    rs.push_back(r);
  }
  for (double const d : {25000.0, 45000.0, 65000.0, 85000.0})
  {
    Result r;
    r.m_distAlongM = r.m_distAheadM = d;
    r.m_timeAheadS = d / 25.0;
    r.m_detourS = 30.0;
    rs.push_back(r);
  }

  auto global = rs;
  RankResults(global, params);
  TEST_EQUAL(global.size(), 5, ());
  for (auto const & r : global)
    TEST_LESS(r.m_distAheadM, 10000.0, ());

  // One per 20 km band.
  RankResults(rs, params, 0.0 /* fromDistM */, 100000.0 /* toDistM */);
  TEST_EQUAL(rs.size(), 5, ());
  std::set<int> bands;
  for (auto const & r : rs)
    bands.insert(static_cast<int>(r.m_distAheadM / 20000.0));
  TEST_EQUAL(bands, (std::set<int>{0, 1, 2, 3, 4}), ());
}

UNIT_TEST(AlongRoute_OrderResultsPutsFarCarriagewayLast)
{
  Params params;
  std::vector<Result> rs(3);
  // Far-carriageway services right ahead with the 10-minute penalty: the best score, but not
  // reachable directly, so not "best" and shown last.
  rs[0].m_distAheadM = 2000.0;
  rs[0].m_timeAheadS = 80.0;
  rs[0].m_detourS = 20.0;
  rs[0].m_farCarriageway = true;
  rs[1].m_distAheadM = 40000.0;
  rs[1].m_timeAheadS = 1600.0;
  rs[1].m_detourS = 30.0;
  rs[2].m_distAheadM = 10000.0;
  rs[2].m_timeAheadS = 400.0;
  rs[2].m_detourS = 400.0;

  OrderResults(rs, params);
  TEST_EQUAL(rs[0].m_distAheadM, 10000.0, ());
  TEST_EQUAL(rs[1].m_distAheadM, 40000.0, ());
  TEST(rs[1].m_best, ());  // 30 + 160 < 400 + 40.
  TEST_EQUAL(rs[2].m_distAheadM, 2000.0, ());
  TEST(rs[2].m_farCarriageway, ());
  TEST(!rs[2].m_best, ());
}

UNIT_TEST(AlongRoute_MergeDuplicates)
{
  auto const make =
      [](std::string name, std::string brand, double distAlongM, double score, Side side, bool far = false)
  {
    Result r;
    r.m_name = std::move(name);
    r.m_brand = std::move(brand);
    r.m_distAlongM = r.m_distAheadM = distAlongM;
    r.m_score = score;
    r.m_side = side;
    r.m_farCarriageway = far;
    return r;
  };
  std::vector<Result> rs = {
      // A services station mapped twice (node and area): the better score is kept.
      make("Q8", "Q8", 10000.0, 200.0, Side::Right),
      make("Q8", "Q8", 10150.0, 150.0, Side::Right),
      // Same brand, other name, 200 m on: the same place.
      make("Aire de Capellen", "Q8", 10350.0, 180.0, Side::Right),
      // Same brand on the other carriageway: another place.
      make("Q8", "Q8", 10100.0, 900.0, Side::Left, true /* far */),
      // Same brand and side, but on the far carriageway (e.g. services reached only by turning around): another place.
      make("Q8", "Q8", 10120.0, 950.0, Side::Right, true /* far */),
      // Same brand on the other side of an ordinary road: another place.
      make("Q8", "Q8", 10050.0, 300.0, Side::Left),
      // Same brand 2 km further: another place.
      make("Q8", "Q8", 12000.0, 250.0, Side::Right),
      // No name and no brand: never merged.
      make("", "", 10000.0, 400.0, Side::Right),
      make("", "", 10010.0, 410.0, Side::Right),
      // Same name, no brand, within 250 m: merged.
      make("Rest", "", 20000.0, 100.0, Side::Right),
      make("Rest", "", 20240.0, 110.0, Side::Right),
  };

  MergeDuplicates(rs);
  std::vector<double> scores;
  for (auto const & r : rs)
    scores.push_back(r.m_score);
  // In score order; 200 and 180 merged into 150, 110 into 100.
  TEST_EQUAL(scores, (std::vector<double>{100.0, 150.0, 250.0, 300.0, 400.0, 410.0, 900.0, 950.0}), ());
}

UNIT_TEST(AlongRoute_MergeDuplicatesKeepsDetails)
{
  // The area has the better score, the node the opening hours and the sockets.
  Result area;
  area.m_brand = "Ionity";
  area.m_distAlongM = area.m_distAheadM = 5000.0;
  area.m_score = 100.0;
  area.m_type = 7;
  Result node = area;
  node.m_name = "Ionity Capellen";
  node.m_openingHours = "24/7";
  node.m_chargeSockets = "type2_combo|4|350";
  node.m_type = 9;
  node.m_score = 120.0;
  std::vector<Result> rs = {node, area};

  MergeDuplicates(rs);
  TEST_EQUAL(rs.size(), 1, ());
  TEST_EQUAL(rs[0].m_score, 100.0, ());
  TEST_EQUAL(rs[0].m_type, 7, ());
  TEST_EQUAL(rs[0].m_name, "Ionity Capellen", ());
  TEST_EQUAL(rs[0].m_openingHours, "24/7", ());
  TEST_EQUAL(rs[0].m_chargeSockets, "type2_combo|4|350", ());
}

UNIT_TEST(AlongRoute_ProjectTieGoesToTheEarlierPass)
{
  // Out and back on the same road: both passes are exactly as far from a POI beside it.
  std::vector<RoutePoint> pts;
  auto add = [&](double alongM, double distM)
  {
    RoutePoint p;
    p.m_point = At(alongM, 0.0);
    p.m_distM = distM;
    p.m_timeS = distM / 25.0;
    pts.push_back(p);
  };
  add(0.0, 0.0);
  add(10000.0, 10000.0);
  add(0.0, 20000.0);
  RouteCorridor const corridor(std::move(pts));

  auto const p = corridor.Project(At(3000.0, 50.0), 1000.0, 0.0);
  TEST(p, ());
  TEST_ALMOST_EQUAL_ABS(p->m_distAlongM, 3000.0, 20.0, ());
  TEST_EQUAL(p->m_side, Side::Left, ());
  // The way back only.
  auto const back = corridor.Project(At(3000.0, 50.0), 1000.0, 10500.0);
  TEST(back, ());
  TEST_ALMOST_EQUAL_ABS(back->m_distAlongM, 17000.0, 20.0, ());
  TEST_EQUAL(back->m_side, Side::Right, ());
  // The way out only, up to a horizon before the way back.
  auto const out = corridor.Project(At(3000.0, 50.0), 1000.0, 0.0, 9000.0);
  TEST(out, ());
  TEST_ALMOST_EQUAL_ABS(out->m_distAlongM, 3000.0, 20.0, ());
}

UNIT_TEST(AlongRoute_ProjectWithinTheHorizon)
{
  // A loop: out east 10 km, north 300 m, back west. With a horizon of 15 km, a POI by the way back
  // at 3 km (24.6 km along the route) projects onto the nearer part of the way out within the
  // horizon instead of being dropped.
  std::vector<RoutePoint> pts;
  auto add = [&](double alongM, double northM, double distM)
  {
    RoutePoint p;
    p.m_point = At(alongM, northM);
    p.m_distM = distM;
    p.m_timeS = distM / 25.0;
    pts.push_back(p);
  };
  add(0.0, 0.0, 0.0);
  add(10000.0, 0.0, 10000.0);
  add(10000.0, 300.0, 10300.0);
  add(0.0, 300.0, 20300.0);
  RouteCorridor const corridor(std::move(pts));

  auto const pt = At(3000.0, 250.0);
  auto const nearest = corridor.Project(pt, 1500.0, 0.0);
  TEST(nearest, ());
  TEST_GREATER(nearest->m_distAlongM, 15000.0, ());
  auto const withinHorizon = corridor.Project(pt, 1500.0, 0.0, 15000.0);
  TEST(withinHorizon, ());
  TEST_ALMOST_EQUAL_ABS(withinHorizon->m_distAlongM, 3000.0, 20.0, ());
  TEST_ALMOST_EQUAL_ABS(withinHorizon->m_offsetM, 250.0, 10.0, ());
  // Nothing within a 2 km horizon.
  TEST(!corridor.Project(pt, 1500.0, 0.0, 2000.0), ());
}

UNIT_TEST(AlongRoute_BehindTheUserNeverSnapsAhead)
{
  // The user is at 50.5 km. A POI 300 m behind, 200 m off the road, is nearest to the segment
  // the user is on, behind them: it must not snap to the start of the next segment.
  RouteCorridor const corridor(MakeEastboundRoute(100000.0, 1000.0, RoadClass::Other));
  TEST(!corridor.Project(At(50200.0, 200.0), 2000.0, 50500.0), ());
  // A POI that lies beside the start of the next segment, but before it, belongs to the current
  // segment and is behind as well.
  TEST(!corridor.Project(At(50990.0, -600.0), 2000.0, 50995.0), ());
  // Just ahead counts.
  auto const ahead = corridor.Project(At(51200.0, 200.0), 2000.0, 50500.0);
  TEST(ahead, ());
  TEST_ALMOST_EQUAL_ABS(ahead->m_distAlongM, 51200.0, 20.0, ());
}

UNIT_TEST(AlongRoute_TimeAndDistanceLookups)
{
  RouteCorridor const corridor(MakeEastboundRoute(100000.0, 1000.0, RoadClass::Other));
  TEST_ALMOST_EQUAL_ABS(corridor.GetTimeAtDist(42500.0), 1700.0, 1e-6, ());
  TEST_ALMOST_EQUAL_ABS(corridor.GetDistAtTime(1700.0), 42500.0, 1e-6, ());
  TEST_ALMOST_EQUAL_ABS(corridor.GetDistAtTime(1e9), 100000.0, 1e-6, ());
  TEST_ALMOST_EQUAL_ABS(corridor.GetDistAtTime(-5.0), 0.0, 1e-6, ());
  auto const p = corridor.GetPointAtDist(42500.0);
  TEST_ALMOST_EQUAL_ABS(mercator::DistanceOnEarth(p, At(42500.0, 0.0)), 0.0, 1.0, ());
  auto const dir = corridor.GetDirectionAtDist(42500.0);
  TEST_GREATER(dir.x, 0.0, ());
  TEST_ALMOST_EQUAL_ABS(dir.y, 0.0, 1e-12, ());
}

UNIT_TEST(AlongRoute_DetourLeg)
{
  RouteCorridor const corridor(MakeEastboundRoute(100000.0, 1000.0, RoadClass::Other));
  Result r;
  r.m_distAlongM = 40000.0;

  auto leg = GetDetourLeg(corridor, r, 10000.0 /* fromDistM */);
  TEST_ALMOST_EQUAL_ABS(mercator::DistanceOnEarth(leg.m_from, At(37000.0, 0.0)), 0.0, 1.0, ());
  TEST_ALMOST_EQUAL_ABS(mercator::DistanceOnEarth(leg.m_to, At(45000.0, 0.0)), 0.0, 1.0, ());
  TEST_ALMOST_EQUAL_ABS(leg.m_routeTimeS, 8000.0 / 25.0, 1e-6, ());

  // A never lies behind the user, B never beyond the destination.
  leg = GetDetourLeg(corridor, r, 39000.0);
  TEST_ALMOST_EQUAL_ABS(leg.m_routeDistM, 6000.0, 1e-6, ());
  r.m_distAlongM = 98000.0;
  leg = GetDetourLeg(corridor, r, 0.0);
  TEST_ALMOST_EQUAL_ABS(leg.m_routeDistM, 5000.0, 1e-6, ());
}

UNIT_TEST(AlongRoute_FerryAndHighLatitude)
{
  // Near Tromsø (69.6 N) a 2 km grid cell is only ~0.7 km of longitude: the grid must still find
  // segments within the offset.
  std::vector<RoutePoint> pts;
  for (int i = 0; i <= 100; ++i)
  {
    RoutePoint p;
    double const d = i * 1000.0;
    p.m_point = mercator::FromLatLon(69.6, 18.9 + d / 38800.0);  // ~38.8 km per degree there.
    p.m_distM = d;
    p.m_timeS = d / 20.0;
    // A ferry between 40 and 60 km.
    p.m_roadClass = (d > 40000.0 && d <= 60000.0) ? RoadClass::Ferry : RoadClass::Other;
    pts.push_back(p);
  }
  RouteCorridor const corridor(std::move(pts));

  auto const north = [](double alongM, double northM)
  { return mercator::FromLatLon(69.6 + northM / 111000.0, 18.9 + alongM / 38800.0); };

  auto const p = corridor.Project(north(20000.0, 1200.0), 1500.0, 0.0);
  TEST(p, ());
  TEST_ALMOST_EQUAL_ABS(p->m_distAlongM, 20000.0, 150.0, ());
  TEST_ALMOST_EQUAL_ABS(p->m_offsetM, 1200.0, 30.0, ());
  // Next to the ferry: not reachable from the route.
  TEST(!corridor.Project(north(50000.0, 300.0), 1500.0, 0.0), ());
}
}  // namespace along_route_tests
