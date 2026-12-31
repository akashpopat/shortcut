#include "testing/testing.hpp"

#include "routing/routing_integration_tests/routing_test_tools.hpp"

#include "routing/checkpoints.hpp"
#include "routing/faster_route.hpp"
#include "routing/index_router.hpp"
#include "routing/route.hpp"
#include "routing/router_delegate.hpp"
#include "routing/traffic_stash.hpp"

#include "routing_common/num_mwm_id.hpp"

#include "storage/country_parent_getter.hpp"
#include "storage/storage.hpp"

#include "traffic/speed_groups.hpp"
#include "traffic/traffic_cache.hpp"
#include "traffic/traffic_info.hpp"

#include "platform/location.hpp"

#include "geometry/mercator.hpp"

#include "base/logging.hpp"

#include <map>
#include <memory>
#include <optional>
#include <set>
#include <vector>

// Shortcut (#362): faster route offers on real maps. A jam on the route makes the router of the searches find
// another one, and the policy offers it; without the jam it finds the same route.
namespace faster_route_integration_tests
{
using namespace integration;
using namespace routing;
using namespace std;

// Traffic which a test sets, like the traffic which RoutingSession keeps.
class TestTrafficCache : public traffic::TrafficCache
{
public:
  using TrafficCache::Clear;
  using TrafficCache::Set;
};

// The NumMwmIds of CreateVehicleRouter(): the same files in the same order.
shared_ptr<NumMwmIds> MakeNumMwmIds(DataSource & dataSource, vector<platform::LocalCountryFile> const & localFiles)
{
  storage::CountryParentGetter countryParentGetter;
  auto numMwmIds = make_shared<NumMwmIds>();
  for (auto const & f : localFiles)
  {
    auto const & countryFile = f.GetCountryFile();
    if (dataSource.GetMwmIdByCountryFile(countryFile).IsAlive() &&
        countryParentGetter.GetStorageForTesting().IsLeaf(countryFile.GetName()))
    {
      numMwmIds->RegisterFile(countryFile);
    }
  }
  return numMwmIds;
}

optional<Route> Calculate(IRouter & router, m2::PointD const & from, ms::LatLon const & to)
{
  RouterDelegate delegate;
  RoutesResult result;
  auto const code = router.CalculateRoute(Checkpoints(from, mercator::FromLatLon(to)), m2::PointD::Zero(),
                                          false /* adjust */, false /* needAlternatives */, delegate, result);
  if (code != RouterResultCode::NoError || !result.IsValid())
    return nullopt;
  Route route(result.GetActive());
  route.SetRoutingSettings(GetRoutingSettings(VehicleType::Car));
  return route;
}

// A heavy jam on the real segments of |route| between |fromShare| and |toShare| of its length.
set<Segment> SetJam(TestTrafficCache & cache, DataSource & dataSource, NumMwmIds const & numMwmIds, Route const & route,
                    double fromShare, double toShare)
{
  set<Segment> jammed;
  map<MwmSet::MwmId, traffic::TrafficInfo::Coloring> colorings;
  double const length = route.GetTotalDistanceMeters();
  for (auto const & routeSegment : route.GetRouteSegments())
  {
    double const dist = routeSegment.GetDistFromBeginningMeters();
    auto const & segment = routeSegment.GetSegment();
    if (dist < fromShare * length || dist > toShare * length || !segment.IsRealSegment())
      continue;
    auto const mwmId = dataSource.GetMwmIdByCountryFile(numMwmIds.GetFile(segment.GetMwmId()));
    TEST(mwmId.IsAlive(), ());
    traffic::TrafficInfo::RoadSegmentId const id(segment.GetFeatureId(), segment.GetSegmentIdx(),
                                                 segment.IsForward()
                                                     ? traffic::TrafficInfo::RoadSegmentId::kForwardDirection
                                                     : traffic::TrafficInfo::RoadSegmentId::kReverseDirection);
    colorings[mwmId].m_unconditional[id] = traffic::SpeedGroup::G1;
    jammed.insert(segment);
  }
  for (auto & [mwmId, coloring] : colorings)
    cache.Set(mwmId, make_shared<traffic::TrafficInfo::Coloring>(std::move(coloring)));
  return jammed;
}

// The user is on the route |userShare| of its length from the start, and the search starts there. A jam on the middle
// of the route makes the router of the searches find another route, which the policy offers.
void TestJamMakesFasterRoute(ms::LatLon const & from, ms::LatLon const & to, double userShare = 0.0)
{
  auto & components = GetVehicleComponents(VehicleType::Car);
  auto & dataSource = components.GetDataSource();
  vector<platform::LocalCountryFile> localFiles;
  GetAllLocalFiles(localFiles);
  TestTrafficCache cache;
  // A second router, as RoutingSession runs one for the searches, with the traffic of the session.
  auto router = CreateVehicleRouter(dataSource, components.GetCountryInfoGetter(), cache, localFiles, VehicleType::Car);
  auto const numMwmIds = MakeNumMwmIds(dataSource, localFiles);

  auto current = Calculate(*router, mercator::FromLatLon(from), to);
  TEST(current, ());
  // Where the user is: a point of the route.
  m2::PointD user = mercator::FromLatLon(from);
  double userDistM = 0.0;
  if (userShare > 0.0)
  {
    for (auto const & routeSegment : current->GetRouteSegments())
    {
      if (routeSegment.GetDistFromBeginningMeters() >= userShare * current->GetTotalDistanceMeters())
      {
        user = routeSegment.GetJunction().GetPoint();
        userDistM = routeSegment.GetDistFromBeginningMeters();
        break;
      }
    }
    location::GpsInfo info;
    info.m_latitude = mercator::YToLat(user.y);
    info.m_longitude = mercator::XToLon(user.x);
    info.m_horizontalAccuracy = 5.0;
    info.m_speed = 20.0;
    TEST(current->MoveIterator(info), ());
    TEST_ALMOST_EQUAL_ABS(current->GetCurrentDistanceFromBeginMeters(), userDistM, 1.0, ());
  }
  size_t const userSegIdx = current->GetCurrentIter().m_ind;

  // Without traffic, the search finds the followed route.
  auto const same = Calculate(*router, user, to);
  TEST(same, ());
  auto const noJam = EvaluateFasterRoute(*current, userSegIdx, *same, userDistM);
  TEST_EQUAL(noJam.m_verdict, FasterRouteEvaluation::Verdict::SameRoute, ());

  // A jam on the middle of the route.
  auto const jammed = SetJam(cache, dataSource, *numMwmIds, *current, 0.3, 0.7);
  TEST(!jammed.empty(), ());
  // Like RoutingSession::OnTrafficChanged(): the ETA of the followed route takes the jam.
  auto const stash = make_shared<TrafficStash>(cache, numMwmIds);
  {
    TrafficStash::Guard const guard(stash);
    auto const update = current->UpdateTraffic([&stash](Segment const & segment, optional<double> etaFromNowSec)
    { return stash->GetSpeedGroup(segment, etaFromNowSec); });
    LOG(LINFO, ("Time to the end:", update.m_oldTimeToEndSec, "->", update.m_newTimeToEndSec, "s"));
    TEST_GREATER(update.m_newTimeToEndSec, update.m_oldTimeToEndSec + 600, ());
  }

  auto const candidate = Calculate(*router, user, to);
  TEST(candidate, ());
  auto const evaluation = EvaluateFasterRoute(*current, userSegIdx, *candidate, userDistM);
  LOG(LINFO,
      ("Faster route:", evaluation.m_verdict, "saves", evaluation.m_savingSec, "s of", evaluation.m_replacedTimeSec,
       "s replaced,", evaluation.m_currentTimeToEndSec, "s left, leaves the route in",
       evaluation.m_distanceToDivergenceM, "m,", evaluation.m_timeToDivergenceSec, "s"));
  TEST_EQUAL(evaluation.m_verdict, FasterRouteEvaluation::Verdict::Faster, ());
  TEST_GREATER_OR_EQUAL(evaluation.m_savingSec, faster_route::kMinSavingSec, ());
  TEST_GREATER_OR_EQUAL(evaluation.m_timeToDivergenceSec, faster_route::kMinTimeToDivergenceSec, ());

  // The faster route avoids most of the jam.
  size_t jammedOnCandidate = 0;
  for (auto const & routeSegment : candidate->GetRouteSegments())
    if (jammed.count(routeSegment.GetSegment()) != 0)
      ++jammedOnCandidate;
  TEST_LESS(jammedOnCandidate * 2, jammed.size(), (jammedOnCandidate, jammed.size()));
}

// Luxembourg city to Esch-sur-Alzette, with the A4 motorway jammed.
UNIT_TEST(FasterRoute_Luxembourg_JamOnTheWayToEsch)
{
  TestJamMakesFasterRoute({49.6116, 6.1319}, {49.4958, 5.9806});
}

// The same, searched from 15 % along the route, as while driving.
UNIT_TEST(FasterRoute_Luxembourg_JamOnTheWayToEsch_FromMidRoute)
{
  TestJamMakesFasterRoute({49.6116, 6.1319}, {49.4958, 5.9806}, 0.15 /* userShare */);
}

// Munich to Stuttgart, across mwm borders (Upper Bavaria, Swabia, Baden-Wurttemberg), from 15 % along the route.
UNIT_TEST(FasterRoute_MunichStuttgart_CrossMwm)
{
  TestJamMakesFasterRoute({48.1372, 11.5755}, {48.7758, 9.1829}, 0.15 /* userShare */);
}
}  // namespace faster_route_integration_tests
