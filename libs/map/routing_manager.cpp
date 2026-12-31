#include "routing_manager.hpp"

#include "base/thread_checker.hpp"
#include "drape_frontend/my_position_controller.hpp"
#include "map/along_route_search.hpp"
#include "map/bookmark_manager.hpp"
#include "map/chart_generator.hpp"
#include "map/routing_mark.hpp"
#include "map/transit/transit_reader.hpp"
#include "map/user_mark.hpp"

#include "routing/absent_regions_finder.hpp"
#include "routing/checkpoint_predictor.hpp"
#include "routing/checkpoints.hpp"
#include "routing/data_source.hpp"
#include "routing/features_road_graph.hpp"
#include "routing/following_info.hpp"
#include "routing/index_router.hpp"
#include "routing/maxspeeds.hpp"
#include "routing/route.hpp"
#include "routing/routing_callbacks.hpp"
#include "routing/routing_settings.hpp"
#include "routing/ruler_router.hpp"
#include "routing/segment.hpp"
#include "routing/speed_camera.hpp"
#include "routing/vehicle_mask.hpp"

#include "storage/country_info_getter.hpp"
#include "storage/routing_helpers.hpp"

#include "drape_frontend/drape_engine.hpp"
#include "drape_frontend/route_renderer.hpp"
#include "drape_frontend/route_shape.hpp"
#include "drape_frontend/visual_params.hpp"

#include "routing_common/num_mwm_id.hpp"
#include "routing_common/car_model.hpp"

#include "search/along_route.hpp"

#include "traffic/traffic_cache.hpp"

#include "indexer/data_source.hpp"
#include "indexer/feature_algo.hpp"
#include "indexer/feature_meta.hpp"
#include "indexer/map_style_reader.hpp"

#include "i18n/duration.hpp"

#include "platform/country_file.hpp"
#include "platform/distance.hpp"
#include "platform/duration.hpp"
#include "platform/location.hpp"
#include "platform/measurement_utils.hpp"
#include "platform/platform.hpp"
#include "platform/settings.hpp"

#include "geometry/mercator.hpp"  // kPointEqualityEps
#include "geometry/parametrized_segment.hpp"
#include "geometry/polyline2d.hpp"
#include "geometry/simplification.hpp"

#include "coding/file_writer.hpp"
#include "coding/point_coding.hpp"
#include "coding/reader.hpp"

#include "base/exception.hpp"
#include "base/logging.hpp"
#include "base/math.hpp"
#include "base/scope_guard.hpp"
#include "base/stl_helpers.hpp"
#include "base/string_utils.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <numbers>

#include "cppjansson/cppjansson.hpp"

using namespace routing;
using namespace std;

namespace
{
std::string_view constexpr kRouterTypeKey = "router";
// Shortcut (#362): switch to faster routes without asking.
std::string_view constexpr kFasterRouteAutoAcceptKey = "FasterRouteAutoAccept";

double constexpr kRouteScaleMultiplier = 1.5;

// Multiplier applied to the alpha channel of subroute colors for alternative (non-active) routes.
float constexpr kAlternativeRouteAlphaMul = 0.5f;

string const kRoutePointsFile = "route_points.dat";

uint32_t constexpr kInvalidTransactionId = 0;

void FillTurnsDistancesForRendering(vector<RouteSegment> const & segments, double baseDistance, vector<double> & turns)
{
  using namespace routing::turns;
  turns.clear();
  turns.reserve(segments.size());
  for (auto const & s : segments)
  {
    auto const & t = s.GetTurn();
    CHECK_NOT_EQUAL(t.m_turn, CarDirection::Count, ());
    // We do not render some of the turn directions.
    if (t.m_turn == CarDirection::None || t.m_turn == CarDirection::StartAtEndOfStreet ||
        t.m_turn == CarDirection::StayOnRoundAbout || t.m_turn == CarDirection::ReachedYourDestination)
    {
      continue;
    }
    turns.push_back(s.GetDistFromBeginningMerc() - baseDistance);
  }
}

void FillTrafficForRendering(vector<RouteSegment> const & segments, vector<traffic::SpeedGroup> & traffic)
{
  traffic.clear();
  traffic.reserve(segments.size());
  for (auto const & s : segments)
    traffic.push_back(s.GetTraffic());
}

RouteMarkData GetLastPassedPoint(BookmarkManager * bmManager, vector<RouteMarkData> const & points)
{
  ASSERT_GREATER_OR_EQUAL(points.size(), 2, ());
  ASSERT(points[0].m_pointType == RouteMarkType::Start, ());
  RouteMarkData data = points[0];

  for (int i = static_cast<int>(points.size()) - 1; i >= 0; i--)
  {
    if (points[i].m_isPassed)
    {
      data = points[i];
      break;
    }
  }

  // Last passed point will be considered as start point.
  data.m_pointType = RouteMarkType::Start;
  data.m_intermediateIndex = 0;
  if (data.m_isMyPosition)
  {
    data.m_position = bmManager->MyPositionMark().GetPivot();
    data.m_isMyPosition = false;
    data.m_replaceWithMyPositionAfterRestart = true;
  }

  return data;
}

void SerializeRoutePoint(json_t * node, RouteMarkData const & data)
{
  ASSERT(node != nullptr, ());
  ToJSONObject(*node, "type", static_cast<int>(data.m_pointType));
  ToJSONObject(*node, "title", data.m_title);
  ToJSONObject(*node, "subtitle", data.m_subTitle);
  ToJSONObject(*node, "x", data.m_position.x);
  ToJSONObject(*node, "y", data.m_position.y);
  ToJSONObject(*node, "replaceWithMyPosition", data.m_replaceWithMyPositionAfterRestart);
}

RouteMarkData DeserializeRoutePoint(json_t * node)
{
  ASSERT(node != nullptr, ());
  RouteMarkData data;

  int type = 0;
  FromJSONObject(node, "type", type);
  data.m_pointType = static_cast<RouteMarkType>(type);

  FromJSONObject(node, "title", data.m_title);
  FromJSONObject(node, "subtitle", data.m_subTitle);

  FromJSONObject(node, "x", data.m_position.x);
  FromJSONObject(node, "y", data.m_position.y);

  FromJSONObject(node, "replaceWithMyPosition", data.m_replaceWithMyPositionAfterRestart);

  return data;
}

string SerializeRoutePoints(vector<RouteMarkData> const & points)
{
  ASSERT_GREATER_OR_EQUAL(points.size(), 2, ());
  auto pointsNode = base::NewJSONArray();
  for (auto const & p : points)
  {
    auto pointNode = base::NewJSONObject();
    SerializeRoutePoint(pointNode.get(), p);
    json_array_append_new(pointsNode.get(), pointNode.release());
  }
  unique_ptr<char, JSONFreeDeleter> buffer(json_dumps(pointsNode.get(), JSON_COMPACT));
  return string(buffer.get());
}

vector<RouteMarkData> DeserializeRoutePoints(string const & data)
{
  try
  {
    base::Json root(data.c_str());

    if (root.get() == nullptr || !json_is_array(root.get()))
      return {};

    size_t const sz = json_array_size(root.get());
    if (sz == 0)
      return {};

    vector<RouteMarkData> result;
    result.reserve(sz);
    for (size_t i = 0; i < sz; ++i)
    {
      auto pointNode = json_array_get(root.get(), i);
      if (pointNode == nullptr)
        continue;

      auto point = DeserializeRoutePoint(pointNode);
      if (point.m_position.EqualDxDy(m2::PointD::Zero(), mercator::kPointEqualityEps))
        continue;

      result.push_back(std::move(point));
    }

    if (result.size() < 2)
      return {};

    return result;
  }
  catch (base::Json::Exception const &)
  {
    return {};
  }
}

VehicleType GetVehicleType(RouterType routerType)
{
  switch (routerType)
  {
  case RouterType::Pedestrian: return VehicleType::Pedestrian;
  case RouterType::Bicycle: return VehicleType::Bicycle;
  case RouterType::Vehicle: return VehicleType::Car;
  case RouterType::Transit: return VehicleType::Transit;
  case RouterType::Ruler: return VehicleType::Transit;
  case RouterType::Count: CHECK(false, ("Invalid type", routerType)); return VehicleType::Count;
  }
  UNREACHABLE();
}

RoadWarningMarkType GetRoadType(RoutingOptions::Option road)
{
  if (road == RoutingOptions::Option::Toll)
    return RoadWarningMarkType::Toll;
  if (road == RoutingOptions::Option::Ferry)
    return RoadWarningMarkType::Ferry;
  if (road == RoutingOptions::Option::Dirty)
    return RoadWarningMarkType::Dirty;

  CHECK(false, ("Invalid road type to avoid:", road));
  return RoadWarningMarkType::Count;
}

drape_ptr<df::Subroute> CreateDrapeSubroute(vector<RouteSegment> const & segments, m2::PointD const & startPt,
                                            double baseDistance, double baseDepth, routing::RouterType routerType)
{
  auto subroute = make_unique_dp<df::Subroute>();
  subroute->m_baseDistance = baseDistance;
  subroute->m_baseDepthIndex = baseDepth;

  auto constexpr kBias = 1.0;

  if (routerType == RouterType::Transit)
  {
    subroute->m_headFakeDistance = -kBias;
    subroute->m_tailFakeDistance = kBias;
    subroute->m_polyline.Add(startPt);
    return subroute;
  }

  vector<m2::PointD> points;
  points.reserve(segments.size() + 1);
  points.push_back(startPt);
  for (auto const & s : segments)
    points.push_back(s.GetJunction().GetPoint());

  if (points.size() < 2)
  {
    LOG(LWARNING, ("Invalid subroute. Points number =", points.size()));
    return nullptr;
  }

  if (routerType == RouterType::Ruler)
  {
    auto const subrouteLen = segments.back().GetDistFromBeginningMerc() - baseDistance;
    subroute->m_headFakeDistance = -kBias;
    subroute->m_tailFakeDistance = subrouteLen + kBias;
    subroute->m_polyline = m2::PolylineD(std::move(points));
    return subroute;
  }

  // We support visualization of fake edges only in the head and in the tail of subroute.
  auto constexpr kInvalidId = std::numeric_limits<size_t>::max();
  auto firstReal = kInvalidId;
  auto lastReal = kInvalidId;
  for (size_t i = 0; i < segments.size(); ++i)
  {
    if (!segments[i].GetSegment().IsRealSegment())
      continue;

    if (firstReal == kInvalidId)
      firstReal = i;
    lastReal = i;
  }

  if (firstReal == kInvalidId)
  {
    // All segments are fake.
    subroute->m_headFakeDistance = 0.0;
    subroute->m_tailFakeDistance = 0.0;
  }
  else
  {
    CHECK_NOT_EQUAL(firstReal, kInvalidId, ());
    CHECK_NOT_EQUAL(lastReal, kInvalidId, ());

    auto constexpr kEps = 1e-5;

    // To prevent visual artefacts, in the case when all head segments are real
    // m_headFakeDistance must be less than 0.0.
    auto const headLen = (firstReal > 0) ? segments[firstReal - 1].GetDistFromBeginningMerc() - baseDistance : 0.0;
    if (AlmostEqualAbs(headLen, 0.0, kEps))
      subroute->m_headFakeDistance = -kBias;
    else
      subroute->m_headFakeDistance = headLen;

    // To prevent visual artefacts, in the case when all tail segments are real
    // m_tailFakeDistance must be greater than the length of the subroute.
    auto const subrouteLen = segments.back().GetDistFromBeginningMerc() - baseDistance;
    auto const tailLen = segments[lastReal].GetDistFromBeginningMerc() - baseDistance;
    if (AlmostEqualAbs(tailLen, subrouteLen, kEps))
      subroute->m_tailFakeDistance = subrouteLen + kBias;
    else
      subroute->m_tailFakeDistance = tailLen;
  }

  subroute->m_polyline = m2::PolylineD(std::move(points));
  return subroute;
}
}  // namespace

struct RoutingManager::RoadSpeedLimitState
{
  RoadSpeedLimitState(DataSource & ds, routing::CountryParentNameGetterFn const & parentGetter)
    : m_dataSource(ds, nullptr /* numMwmIds */)
    , m_graph(m_dataSource, routing::IRoadGraph::Mode::ObeyOnewayTag,
              std::make_shared<routing::CarModelFactory>(parentGetter))
  {}

  routing::Maxspeeds const * GetMaxspeeds(MwmSet::MwmId const & mwmId)
  {
    if (mwmId != m_mwmId)
    {
      m_maxspeeds.reset();
      m_mwmId = mwmId;
      try { m_maxspeeds = routing::LoadMaxspeeds(m_dataSource.GetHandle(mwmId)); }
      catch (RootException const &) {}  // GetHandle throws if the mwm can't be loaded
    }
    return m_maxspeeds.get();
  }

  routing::MwmDataSource m_dataSource;   // declared before m_graph: the graph holds a reference
  routing::FeaturesRoadGraphBase m_graph;
  MwmSet::MwmId m_mwmId;
  std::unique_ptr<routing::Maxspeeds> m_maxspeeds;
};

double RoutingManager::GetRoadSpeedLimitMps(double lat, double lon, double bearingDeg)
{
  double constexpr kMatchRadiusM = 25.0;  // tune on-device

  if (!m_roadSpeedLimit)
    m_roadSpeedLimit = std::make_unique<RoadSpeedLimitState>(m_callbacks.m_dataSourceGetter(),
                                                             m_callbacks.m_countryParentNameGetterFn);
  auto & s = *m_roadSpeedLimit;

  m2::PointD const point = mercator::FromLatLon(lat, lon);
  double const rad = bearingDeg * std::numbers::pi / 180.0;  // bearing: clockwise from north
  m2::PointD const direction(std::sin(rad), std::cos(rad));

  std::vector<std::pair<routing::Edge, geometry::PointWithAltitude>> candidates;
  s.m_graph.FindClosestEdges(mercator::RectByCenterXYAndSizeInMeters(point, kMatchRadiusM), 4, candidates);

  // Same selection as IndexRouter::PointsOnEdgesSnapping::FindClosestCodirectionalEdge (private there).
  routing::IndexRouter::BestEdgeComparator cmp(point, direction);
  routing::Edge const * best = nullptr;
  double bestDist = std::numeric_limits<double>::max();
  for (auto const & c : candidates)
  {
    if (!cmp.IsAlmostCodirectional(c.first))
      continue;
    double const d = cmp.GetSquaredDist(c.first);
    if (d < bestDist)
    {
      bestDist = d;
      best = &c.first;
    }
  }
  if (!best)
    return -1;

  FeatureID const & fid = best->GetFeatureId();
  auto const * maxspeeds = s.GetMaxspeeds(fid.m_mwmId);
  if (!maxspeeds)
    return -1;

  auto const ms = maxspeeds->GetMaxspeed(fid.m_index);
  routing::SpeedInUnits const limit(ms.GetSpeedInUnits(best->IsForward()), ms.GetUnits());

  // Same mapping as RoutingSession::GetCurrentSpeedLimit.
  if (limit.IsNumeric())
    return measurement_utils::KmphToMps(limit.GetSpeedKmPH());
  if (limit.GetSpeed() == routing::kNoneMaxSpeed)
    return 0;
  return -1;
}

void RoutingManager::ResetRoadSpeedLimitCache()
{
  m_roadSpeedLimit.reset();
}

RoutingManager::RoutingManager(Callbacks && callbacks, Delegate & delegate)
  : m_callbacks(std::move(callbacks))
  , m_delegate(delegate)
  , m_extrapolator([this](location::GpsInfo const & gpsInfo) { this->OnExtrapolatedLocationUpdate(gpsInfo); })
{
  m_extrapolator.Enable(true);  // Keeps smooth arrow movement whether routing or not
  m_routingSession.Init(
#ifdef SHOW_ROUTE_DEBUG_MARKS
      [this](m2::PointD const & pt)
  {
    if (m_bmManager == nullptr)
      return;
    auto editSession = m_bmManager->GetEditSession();
    editSession.SetIsVisible(UserMark::Type::DEBUG_MARK, true);
    editSession.CreateUserMark<DebugMarkPoint>(pt);
  }
#else
      nullptr
#endif
  );

  m_routingSession.SetRoutingCallbacks([this](RoutesResult const & result, RouterResultCode code)
  { OnBuildRouteReady(result, code); }, [this](RoutesResult const & result, RouterResultCode code)
  { OnRebuildRouteReady(result, code); }, [this](uint64_t routeId, storage::CountriesSet const & absentCountries)
  { OnNeedMoreMaps(routeId, absentCountries); }, [this](RouterResultCode code) { OnRemoveRoute(code); });

  m_routingSession.SetChangeSessionStateCallback([this](SessionState, SessionState state)
  {
    if (state == SessionState::RouteBuilding || state == SessionState::RouteRebuilding)
      ClearAlternativeRoutes();
  });

  m_routingSession.SetCheckpointCallback([this](size_t /* passedCheckpointIdx */)
  { GetPlatform().RunTask(Platform::Thread::Gui, [this]() { SyncPassedMarks(); }); });

  m_routingSession.SetPendingCheckpointsFailedCallback([this](RouterResultCode code)
  { OnStopEditRebuildFailed(code); });

  m_routingSession.SetFasterRouteCallback([this](FasterRouteEvent event, FasterRouteOffer const & offer)
  { OnFasterRouteEvent(event, offer); });
  bool fasterRouteAutoAccept = false;
  if (settings::Get(kFasterRouteAutoAcceptKey, fasterRouteAutoAccept))
    m_routingSession.SetFasterRouteAutoAccept(fasterRouteAutoAccept);

  m_routingSession.SetSpeedCamShowCallback([this](m2::PointD const & point, double cameraSpeedKmPH)
  {
    GetPlatform().RunTask(Platform::Thread::Gui, [this, point, cameraSpeedKmPH]()
    {
      if (m_routeSpeedCamShowCallback)
        m_routeSpeedCamShowCallback(point, cameraSpeedKmPH);

      auto editSession = m_bmManager->GetEditSession();
      auto mark = editSession.CreateUserMark<SpeedCameraMark>(point);

      mark->SetIndex(0);
      if (cameraSpeedKmPH == SpeedCameraOnRoute::kNoSpeedInfo)
        return;

      double speed = cameraSpeedKmPH;
      if (measurement_utils::GetMeasurementUnits() == measurement_utils::Units::Imperial)
        speed = measurement_utils::KmphToMiph(cameraSpeedKmPH);

      mark->SetTitle(strings::to_string(static_cast<int>(speed + 0.5)));
    });
  });

  m_routingSession.SetSpeedCamClearCallback([this]()
  {
    GetPlatform().RunTask(Platform::Thread::Gui, [this]()
    {
      m_bmManager->GetEditSession().ClearGroup(UserMark::Type::SPEED_CAM);
      if (m_routeSpeedCamsClearCallback)
        m_routeSpeedCamsClearCallback();
    });
  });
}

RoutingManager::~RoutingManager() = default;

void RoutingManager::SetBookmarkManager(BookmarkManager * bmManager)
{
  m_bmManager = bmManager;
}

void RoutingManager::SetTransitManager(TransitReadManager * transitManager)
{
  m_transitReadManager = transitManager;
}

void RoutingManager::OnBuildRouteReady(RoutesResult const & result, RouterResultCode code)
{
  // @TODO(bykoianko) Remove |code| from callback signature.
  CHECK_EQUAL(code, RouterResultCode::NoError, ());
  HidePreviewSegments();

  auto const hasWarnings = InsertRoute(result);
  m_drapeEngine.SafeCall(&df::DrapeEngine::StopLocationFollow);

  // Validate route (in case of bicycle routing it can be invalid).
  ASSERT(result.IsValid(), ());
  auto const & active = result.GetActive();
  // Do not show the full route if one or more stops were added, for easier multi-stop trip planning.
  if (active.IsValid() && active.GetSubrouteCount() < 2 && m_currentRouterType != routing::RouterType::Ruler)
  {
    m2::RectD routeRect = active.GetLimitRect();
    routeRect.Scale(kRouteScaleMultiplier);
    m_drapeEngine.SafeCall(&df::DrapeEngine::SetModelViewRect, routeRect, true /* applyRotation */, -1 /* zoom */,
                           true /* isAnim */, true /* useVisibleViewport */);
  }

  CallRouteBuilded(hasWarnings ? RouterResultCode::HasWarnings : code, storage::CountriesSet());
}

void RoutingManager::OnRebuildRouteReady(RoutesResult const & result, RouterResultCode code)
{
  HidePreviewSegments();

  // A failed rebuild of a stop edit is reported by OnStopEditRebuildFailed().
  if (code != RouterResultCode::NoError)
    return;

  // The new route goes through the checkpoints of a stop edit: update the route marks to match.
  if (m_pendingStopEdit && !m_routingSession.HasPendingCheckpoints())
    ApplyPendingStopEdit();

  auto const hasWarnings = InsertRoute(result);
  CallRouteBuilded(hasWarnings ? RouterResultCode::HasWarnings : code, storage::CountriesSet());
}

void RoutingManager::OnNeedMoreMaps(uint64_t routeId, storage::CountriesSet const & absentCountries)
{
  // No need to inform user about maps needed for the route if the method is called
  // when RoutingSession contains a new route.
  if (m_routingSession.IsRouteValid() && !m_routingSession.IsRouteId(routeId))
    return;

  HidePreviewSegments();
  CallRouteBuilded(RouterResultCode::NeedMoreMaps, absentCountries);
}

void RoutingManager::OnRemoveRoute(routing::RouterResultCode code)
{
  HidePreviewSegments();
  RemoveRoute(true /* deactivateFollowing */);
  CallRouteBuilded(code, storage::CountriesSet());
}

void RoutingManager::OnRoutePointPassed(RouteMarkType type, size_t intermediateIndex)
{
  // Remove route point.
  ASSERT(m_bmManager != nullptr, ());
  RoutePointsLayout routePoints(*m_bmManager);
  routePoints.PassRoutePoint(type, intermediateIndex);

  if (type == RouteMarkType::Finish)
    RemoveRoute(false /* deactivateFollowing */);

  SaveRoutePoints();
}

void RoutingManager::OnLocationUpdate(location::GpsInfo const & info)
{
  m_extrapolator.OnLocationUpdate(info);
}

RouterType RoutingManager::GetBestRouter(m2::PointD const & startPoint, m2::PointD const & finalPoint) const
{
  // todo Implement something more sophisticated here (or delete the method).
  return routing::GetLastUsedRouter();
}

RouterType routing::GetLastUsedRouter()
{
  string routerTypeStr;
  if (!settings::Get(kRouterTypeKey, routerTypeStr))
    return RouterType::Vehicle;

  auto const routerType = FromString(routerTypeStr);

  switch (routerType)
  {
  case RouterType::Pedestrian:
  case RouterType::Bicycle:
  case RouterType::Transit:
  case RouterType::Ruler: return routerType;
  default: return RouterType::Vehicle;
  }
}

void RoutingManager::Init(std::shared_ptr<routing::NumMwmIds> ptr)
{
  m_numMwmIDs = std::move(ptr);
  m_numMwmTree = MakeNumMwmTree(*m_numMwmIDs, m_callbacks.m_countryInfoGetter());
  m_routingSession.SetNumMwmIds(m_numMwmIDs);

  SetRouterImpl(GetLastUsedRouter());
}

void RoutingManager::SetRouterImpl(RouterType type)
{
  // Setting the router resets the session and drops its changed checkpoints.
  m_pendingStopEdit.reset();
  VehicleType const vehicleType = GetVehicleType(type);

  m_loadAltitudes = (vehicleType != VehicleType::Car) && (vehicleType != VehicleType::Decoder);

  std::unique_ptr<IRouter> router;
  std::unique_ptr<AbsentRegionsFinder> absentFinder;

  if (type == RouterType::Ruler)
    router = make_unique<RulerRouter>();
  else
  {
    auto & dataSource = m_callbacks.m_dataSourceGetter();

    auto const countryFileGetter = [this](m2::PointD const & p)
    { return m_callbacks.m_countryInfoGetter().GetRegionCountryId(p); };

    auto const localFileChecker = [this, &dataSource](string const & countryFile)
    {
      MwmSet::MwmId mwmId = dataSource.GetMwmIdByCountryFile(platform::CountryFile(countryFile));
      if (!mwmId.IsAlive())
      {
        /// @todo Temporary hack, works only for splitted regions.
        /// Should delegate "old" (outdated) countries check to the Framework.
        platform::CountryFile parent(m_callbacks.m_countryParentNameGetterFn(countryFile));
        if (!parent.IsEmpty())
          mwmId = dataSource.GetMwmIdByCountryFile(parent);
      }

      return mwmId.IsAlive();
    };

    auto const getMwmRectByName = [this](string const & countryId)
    { return m_callbacks.m_countryInfoGetter().GetLimitRectForLeaf(countryId); };

    router = make_unique<IndexRouter>(vehicleType, m_loadAltitudes, m_callbacks.m_countryParentNameGetterFn,
                                      countryFileGetter, getMwmRectByName, m_numMwmIDs, m_numMwmTree, m_routingSession,
                                      dataSource);
    absentFinder = make_unique<AbsentRegionsFinder>(countryFileGetter, localFileChecker, m_numMwmIDs, dataSource);
  }

  m_routingSession.SetRoutingSettings(GetRoutingSettings(vehicleType));
  m_routingSession.SetRouter(std::move(router), std::move(absentFinder));
  m_currentRouterType = type;
  // Faster routes are searched for car routes only: the others don't use traffic.
  m_routingSession.SetFasterRouteRouterFactory(type == RouterType::Vehicle ? GetFasterRouteRouterFactory()
                                                                           : FasterRouteRouterFactory());
}

FasterRouteRouterFactory RoutingManager::GetFasterRouteRouterFactory() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("GetFasterRouteRouterFactory"));
  if (!m_numMwmIDs)
    return {};
  auto & dataSource = m_callbacks.m_dataSourceGetter();
  auto const & infoGetter = m_callbacks.m_countryInfoGetter();
  // The session outlives its routers: its traffic is the live traffic of the followed route.
  traffic::TrafficCache const & trafficCache = m_routingSession;
  return [vehicleType = GetVehicleType(m_currentRouterType), loadAltitudes = m_loadAltitudes,
          parentNameGetter = m_callbacks.m_countryParentNameGetterFn, numMwmIds = m_numMwmIDs,
          numMwmTree = m_numMwmTree, &dataSource, &infoGetter, &trafficCache]() -> std::unique_ptr<IRouter>
  {
    auto const countryFileGetter = [&infoGetter](m2::PointD const & p) { return infoGetter.GetRegionCountryId(p); };
    auto const getMwmRectByName = [&infoGetter](string const & countryId)
    { return infoGetter.GetLimitRectForLeaf(countryId); };
    return make_unique<IndexRouter>(vehicleType, loadAltitudes, parentNameGetter, countryFileGetter, getMwmRectByName,
                                    numMwmIds, numMwmTree, trafficCache, dataSource);
  };
}

void RoutingManager::OnFasterRouteEvent(FasterRouteEvent event, FasterRouteOffer const & offer)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("OnFasterRouteEvent"));
  if (event == FasterRouteEvent::Offered)
    ShowFasterRoutePreview(offer);
  else
    HideFasterRoutePreview();
  if (m_fasterRouteCallback)
    m_fasterRouteCallback(event, offer);
}

void RoutingManager::ShowFasterRoutePreview(FasterRouteOffer const & offer)
{
  HideFasterRoutePreview();
  if (!m_drapeEngine || !offer.m_route)
    return;
  auto const & segments = offer.m_route->GetRouteSegments();
  if (offer.m_divergenceSegIdx == 0 || offer.m_divergenceSegIdx >= segments.size())
    return;

  // Only the part which differs, from the divergence point on.
  vector<RouteSegment> const tail(segments.begin() + offer.m_divergenceSegIdx, segments.end());
  auto subroute = CreateDrapeSubroute(tail, offer.m_divergencePoint,
                                      segments[offer.m_divergenceSegIdx - 1].GetDistFromBeginningMerc(),
                                      0.0 /* baseDepth */, RouterType::Vehicle);
  if (!subroute)
    return;
  // In the distances of the followed route, so that the part the user passes is hidden like on the route.
  subroute->m_baseDistance = offer.m_divergenceMercFromBegin;
  subroute->m_routeType = df::RouteType::Car;
  subroute->AddStyle(df::SubrouteStyle(df::kRouteColor, df::kRouteOutlineColor));
  subroute->m_alphaMul = kAlternativeRouteAlphaMul;
  subroute->m_isFollowingPreview = true;
  m_fasterRoutePreviewId =
      m_drapeEngine.SafeCallWithResult(&df::DrapeEngine::AddSubroute, df::SubrouteConstPtr(subroute.release()));
}

void RoutingManager::HideFasterRoutePreview()
{
  if (m_fasterRoutePreviewId == 0)
    return;
  m_drapeEngine.SafeCall(&df::DrapeEngine::RemoveSubroute, m_fasterRoutePreviewId, false /* deactivateFollowing */);
  m_fasterRoutePreviewId = 0;
}

bool RoutingManager::AcceptFasterRoute(uint64_t offerId)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("AcceptFasterRoute"));
  return m_routingSession.AcceptFasterRoute(offerId);
}

bool RoutingManager::DeclineFasterRoute(uint64_t offerId)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("DeclineFasterRoute"));
  return m_routingSession.DeclineFasterRoute(offerId);
}

bool RoutingManager::MarkFasterRouteOfferShown(uint64_t offerId)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("MarkFasterRouteOfferShown"));
  return m_routingSession.MarkFasterRouteOfferShown(offerId);
}

std::optional<FasterRouteOffer> RoutingManager::GetFasterRouteOffer() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("GetFasterRouteOffer"));
  return m_routingSession.GetFasterRouteOffer();
}

void RoutingManager::SetFasterRouteAutoAccept(bool autoAccept)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("SetFasterRouteAutoAccept"));
  settings::Set(kFasterRouteAutoAcceptKey, autoAccept);
  m_routingSession.SetFasterRouteAutoAccept(autoAccept);
}

bool RoutingManager::GetFasterRouteAutoAccept() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("GetFasterRouteAutoAccept"));
  return m_routingSession.GetFasterRouteAutoAccept();
}

void RoutingManager::DropFasterRouteRouter()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("DropFasterRouteRouter"));
  m_routingSession.DropFasterRouteRouter();
}

std::shared_ptr<search::along_route::RouteSnapshot const> RoutingManager::GetRouteSnapshot() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("GetRouteSnapshot"));
  if (m_currentRouterType == RouterType::Transit || m_currentRouterType == RouterType::Ruler)
    return nullptr;

  std::shared_ptr<search::along_route::RouteSnapshot> snapshot;
  m_routingSession.FollowedRouteCall([&snapshot](Route const & route)
  {
    snapshot = MakeAlongRouteSnapshot(route, route.GetCurrentDistanceFromBeginMeters());
    snapshot->m_routeId = route.GetRouteId();
  });
  return snapshot;
}

RoutingManager::RouterFactory RoutingManager::GetDetourRouterFactory() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("GetDetourRouterFactory"));
  if (m_currentRouterType == RouterType::Transit || m_currentRouterType == RouterType::Ruler ||
      m_currentRouterType == RouterType::Count || !m_numMwmIDs)
  {
    return {};
  }

  // Everything is copied, so that the factory doesn't touch the RoutingManager on another thread.
  auto & dataSource = m_callbacks.m_dataSourceGetter();
  auto const & infoGetter = m_callbacks.m_countryInfoGetter();
  return [vehicleType = GetVehicleType(m_currentRouterType), loadAltitudes = m_loadAltitudes,
          parentNameGetter = m_callbacks.m_countryParentNameGetterFn, numMwmIds = m_numMwmIDs,
          numMwmTree = m_numMwmTree, &dataSource, &infoGetter]() -> std::unique_ptr<IRouter>
  {
    // No live traffic: detours are short, traffic changes them little. The detour of a stop doesn't count the jams
    // and closures which TrafficManager knows (#373).
    static traffic::TrafficCache const kNoTraffic;
    auto const countryFileGetter = [&infoGetter](m2::PointD const & p) { return infoGetter.GetRegionCountryId(p); };
    auto const getMwmRectByName = [&infoGetter](string const & countryId)
    { return infoGetter.GetLimitRectForLeaf(countryId); };
    return make_unique<IndexRouter>(vehicleType, loadAltitudes, parentNameGetter, countryFileGetter, getMwmRectByName,
                                    numMwmIds, numMwmTree, kNoTraffic, dataSource);
  };
}

void RoutingManager::RemoveRoute(bool deactivateFollowing)
{
  ClearPreviewedTurn();

  GetPlatform().RunTask(Platform::Thread::Gui, [this, deactivateFollowing]()
  {
    {
      auto es = m_bmManager->GetEditSession();
      es.ClearGroup(UserMark::Type::TRANSIT);
      es.ClearGroup(UserMark::Type::SPEED_CAM);
      es.ClearGroup(UserMark::Type::TRAFFIC_LIGHT);
      es.ClearGroup(UserMark::Type::ROAD_WARNING);
      es.ClearGroup(UserMark::Type::ROUTE_ALT);
    }
    if (deactivateFollowing)
      SetPointsFollowingMode(false /* enabled */);
  });

  RemovePassedPoints();

  if (deactivateFollowing)
  {
    m_transitReadManager->BlockTransitSchemeMode(false /* isBlocked */);
    // Remove all subroutes.
    m_drapeEngine.SafeCall(&df::DrapeEngine::RemoveSubroute, dp::DrapeID(), true /* deactivateFollowing */);
    m_fasterRoutePreviewId = 0;
  }
  else
  {
    df::DrapeEngineLockGuard lock(m_drapeEngine);
    if (lock)
    {
      lock_guard<mutex> lockSubroutes(m_drapeSubroutesMutex);
      for (auto const & subrouteId : m_drapeSubroutes)
        lock.Get()->RemoveSubroute(subrouteId, false /* deactivateFollowing */);
    }
  }

  {
    lock_guard<mutex> lock(m_drapeSubroutesMutex);
    m_drapeSubroutes.clear();
    m_transitRouteInfo = TransitRouteInfo();
  }
}

void RoutingManager::ClearAlternativeRoutes()
{
  // Synchronously clear ETA balloons. RemoveRoute uses RunTask(Gui) which only fires after
  // the current GUI flow returns, leaving stale marks briefly visible; we call the same path
  // directly since RoutingManager is GUI-thread-only.
  m_bmManager->GetEditSession().ClearGroup(UserMark::Type::ROUTE_ALT);

  m_drapeEngine.SafeCall(&df::DrapeEngine::RemoveAlternativeSubroutes);
}

void RoutingManager::CollectFeaturesAlongRoute(vector<RouteSegment> const & segments, m2::PointD const & startPt,
                                               uint32_t featureType,
                                               vector<std::pair<m2::PointD, FeatureID>> & outFeatures)
{
  ASSERT(!segments.empty(), ());
  ASSERT_NOT_EQUAL(featureType, Classificator::INVALID_TYPE, ());

  double constexpr kSearchRadiusM = 0.3;  // radius (in meters)
  double const kSearchRadiusMercator = mercator::MetersToMercator(kSearchRadiusM);
  double const kChunkSizeMercator = mercator::MetersToMercator(2000.0);

  auto & dataSource = m_callbacks.m_dataSourceGetter();

  auto processChunk = [&](m2::RectD const & r)
  {
    m2::RectD queryRect = r;
    queryRect.Inflate(kSearchRadiusMercator, kSearchRadiusMercator);

    dataSource.ForEachInRect([&](FeatureType & ft)
    {
      if (ft.GetGeomType() != feature::GeomType::Point)
        return;

      feature::TypesHolder types(ft);
      // Does this feature match the type we passed in?
      if (!types.Has(featureType))
        return;

      m2::PointD const pt = feature::GetCenter(ft);

      // Find the closest route segment and record whether the route
      // travels in the forward direction along the underlying road way.
      double minSqDist = numeric_limits<double>::max();
      bool closestSegIsForward = true;
      m2::PointD prev = startPt;
      for (auto const & s : segments)
      {
        m2::PointD const curr = s.GetJunction().GetPoint();
        m2::ParametrizedSegment<m2::PointD> seg(prev, curr);
        double const d = seg.SquaredDistanceToPoint(pt);
        if (d < minSqDist)
        {
          minSqDist = d;
          closestSegIsForward = s.GetSegment().IsForward();
        }
        if (minSqDist < kSearchRadiusMercator * kSearchRadiusMercator)
          break;

        prev = curr;
      }

      if (minSqDist >= kSearchRadiusMercator * kSearchRadiusMercator)
        return;

      // If the signal has a direction hwtag, only include it when it
      // faces the direction the route is travelling on that road.
      static uint32_t const kForwardType = classif().GetTypeByPath({"hwtag", "traffic_signals_forward"});
      static uint32_t const kBackwardType = classif().GetTypeByPath({"hwtag", "traffic_signals_backward"});
      if (types.Has(kForwardType) && !closestSegIsForward)
        return;
      if (types.Has(kBackwardType) && closestSegIsForward)
        return;

      outFeatures.emplace_back(pt, ft.GetID());
    }, queryRect, scales::GetUpperScale());
  };

  m2::RectD currentRect;
  currentRect.Add(startPt);

  for (auto const & s : segments)
  {
    currentRect.Add(s.GetJunction().GetPoint());
    if (currentRect.SizeX() > kChunkSizeMercator || currentRect.SizeY() > kChunkSizeMercator)
    {
      processChunk(currentRect);
      currentRect = m2::RectD();
      currentRect.Add(s.GetJunction().GetPoint());
    }
  }
  if (currentRect.IsValid())
    processChunk(currentRect);

  base::SortUnique(outFeatures);
}

void RoutingManager::CollectRoadWarnings(vector<routing::RouteSegment> const & segments, m2::PointD const & startPt,
                                         double baseDistance, RoadWarningsCollection & roadWarnings)
{
  auto const isWarnedType = [](RoutingOptions::Option roadType)
  {
    return (roadType == RoutingOptions::Option::Toll || roadType == RoutingOptions::Option::Ferry ||
            roadType == RoutingOptions::Option::Dirty);
  };

  bool const isCarRouter = (m_currentRouterType == RouterType::Vehicle);

  double currentDistance = baseDistance;
  double startDistance = baseDistance;
  RoutingOptions::Option lastType = RoutingOptions::Option::Usual;
  for (size_t i = 0; i < segments.size(); ++i)
  {
    auto const currentType = ChooseMainRoutingOption(segments[i].GetRoadTypes(), isCarRouter);
    if (currentType != lastType)
    {
      if (isWarnedType(lastType))
      {
        ASSERT(!roadWarnings[lastType].empty(), ());
        roadWarnings[lastType].back().m_distance = segments[i].GetDistFromBeginningMeters() - startDistance;
      }

      if (isWarnedType(currentType))
      {
        startDistance = currentDistance;
        auto const featureId =
            FeatureID(GetMwmId(segments[i].GetSegment().GetMwmId()), segments[i].GetSegment().GetFeatureId());
        auto const markPoint = i == 0 ? startPt : segments[i - 1].GetJunction().GetPoint();
        roadWarnings[currentType].push_back(RoadInfo(markPoint, featureId));
      }
      lastType = currentType;
    }
    currentDistance = segments[i].GetDistFromBeginningMeters();
  }
  if (isWarnedType(lastType))
    roadWarnings[lastType].back().m_distance = segments.back().GetDistFromBeginningMeters() - startDistance;
}

void RoutingManager::CreateRoadWarningMarks(RoadWarningsCollection && roadWarnings)
{
  if (roadWarnings.empty())
    return;

  GetPlatform().RunTask(Platform::Thread::Gui, [this, roadWarnings = std::move(roadWarnings)]()
  {
    auto es = m_bmManager->GetEditSession();
    for (auto const & typeInfo : roadWarnings)
    {
      auto const type = GetRoadType(typeInfo.first);
      for (size_t i = 0; i < typeInfo.second.size(); ++i)
      {
        auto const & routeInfo = typeInfo.second[i];
        auto mark = es.CreateUserMark<RoadWarningMark>(routeInfo.m_startPoint);
        mark->SetIndex(static_cast<uint32_t>(i));
        mark->SetRoadWarningType(type);
        mark->SetFeatureId(routeInfo.m_featureId);
        std::string distanceStr = platform::Distance::CreateFormatted(routeInfo.m_distance).ToString();
        mark->SetDistance(distanceStr);
      }
    }
  });
}

void RoutingManager::CollectTrafficLights(vector<RouteSegment> const & segments, m2::PointD const & startPt,
                                          vector<std::pair<m2::PointD, FeatureID>> & trafficLights)
{
  static uint32_t const type = classif().GetTypeByPath({"highway", "traffic_signals"});
  CollectFeaturesAlongRoute(segments, startPt, type, trafficLights);
}

void RoutingManager::CreateTrafficLightMarks(vector<std::pair<m2::PointD, FeatureID>> && trafficLights)
{
  ASSERT(!trafficLights.empty(), ());

  GetPlatform().RunTask(Platform::Thread::Gui, [this, trafficLights = std::move(trafficLights)]()
  {
    auto es = m_bmManager->GetEditSession();
    for (auto const & item : trafficLights)
    {
      auto mark = es.CreateUserMark<TrafficLightMark>(item.first);
      mark->SetFeatureId(item.second);
    }
  });
}

void RoutingManager::CreateRouteAltMarks(routing::RoutesResult const & result)
{
  if (result.m_routes.empty())
    return;

  // Snapshot the data we need so the Gui-thread task doesn't depend on |result|'s lifetime.
  struct AltMarkInfo
  {
    m2::PointD m_pt;
    std::string m_eta;
    size_t m_idx;
    bool m_isActive;
  };
  std::vector<AltMarkInfo> infos;
  infos.reserve(result.m_routes.size());

  for (size_t i = 0; i < result.m_routes.size(); ++i)
  {
    auto const & r = result.m_routes[i];
    if (!r.IsValid())
      continue;

    // Alts carry a divergence midpoint (set by IndexRouter::CalculateRoute) so the balloon lands
    // where the alt actually differs from the active route. Active route has no diff — fall back
    // to the geometric midpoint of the whole route.
    auto const & diffMid = r.GetDiffMidpoint();
    m2::PointD const pivot = diffMid ? *diffMid : r.GetMidpoint();
    infos.push_back({pivot, platform::GetHoursMinutesString(platform::Duration(std::lround(r.GetTotalTimeSec()))), i,
                     i == result.m_activeIdx});
  }

  GetPlatform().RunTask(Platform::Thread::Gui, [this, routesId = result.m_routesId, infos = std::move(infos)]()
  {
    // A rebuild or navigation can hide choices before this queued task runs.
    bool hasAlternatives = false;
    m_routingSession.RouteCall([&](RoutesResult const & current)
    { hasAlternatives = current.m_routesId == routesId && current.m_routes.size() > 1; });
    if (!hasAlternatives || m_routingSession.IsFollowing())
      return;

    // Place each balloon up or down based on the midpoint's latitude relative to the others:
    // the northern midpoint (larger mercator y) gets the up balloon, the southern one goes down.
    // +y in drape vertex-normal space is downward, so (0, -N) lifts the body above the pivot.
    float constexpr kAltMarkOffsetPx = 50.0f;
    double avgY = 0.0;
    for (auto const & info : infos)
      avgY += info.m_pt.y;
    avgY /= static_cast<double>(infos.size());

    auto es = m_bmManager->GetEditSession();
    for (auto const & info : infos)
    {
      auto mark = es.CreateUserMark<RouteAltMark>(info.m_pt);
      mark->SetEta(info.m_eta);
      mark->SetRouteIdx(info.m_idx);
      mark->SetIsActive(info.m_isActive);
      float const sign = (info.m_pt.y >= avgY) ? -1.0f : 1.0f;
      mark->SetPixelOffset({0.0f, sign * kAltMarkOffsetPx});
    }
  });
}

MwmSet::MwmId RoutingManager::GetMwmId(routing::NumMwmId numMwmId) const
{
  return m_callbacks.m_dataSourceGetter().GetMwmIdByCountryFile(m_numMwmIDs->GetFile(numMwmId));
}

bool RoutingManager::InsertRoute(RoutesResult const & result)
{
  if (!m_drapeEngine || result.m_routes.empty())
    return false;

  // TODO: Now we always update whole route, so we need to remove previous one.
  RemoveRoute(false /* deactivateFollowing */);

  RoadWarningsCollection roadWarnings;
  vector<std::pair<m2::PointD, FeatureID>> trafficLights;

  bool const isTransitRoute = (m_currentRouterType == RouterType::Transit);
  shared_ptr<TransitRouteDisplay> transitRouteDisplay;
  if (isTransitRoute)
  {
    // clang-format off
    transitRouteDisplay = std::make_shared<TransitRouteDisplay>(*m_transitReadManager,
          [this](routing::NumMwmId numMwmId) { return GetMwmId(numMwmId); },
          m_callbacks.m_stringsBundleGetter, m_bmManager, m_transitSymbolSizes);
    // clang-format on
  }

  // In follow (navigation) mode only the active route is drawn — alternatives and ETA balloons
  // would clutter the moving map and the ETA is shown in the navigation UI instead.
  bool const isFollowing = m_routingSession.IsFollowing();
  if (!isFollowing)
  {
    for (size_t i = 0; i < result.m_routes.size(); ++i)
      if (i != result.m_activeIdx)
        InsertSingleRoute(result.m_routes[i], false /* isActive */, 0.0 /* depthOffset */, transitRouteDisplay,
                          roadWarnings, trafficLights);
  }
  // Lift the active route by 10 so it stays above alternative subroutes even when polylines overlap.
  // The offset must exceed the per-route subroute count (count is typically 1, so 10 is plenty).
  InsertSingleRoute(result.GetActive(), true /* isActive */, 10.0 /* depthOffset */, transitRouteDisplay, roadWarnings,
                    trafficLights);

  if (!isFollowing && m_currentRouterType != RouterType::Ruler && result.m_routes.size() >= 2)
    CreateRouteAltMarks(result);

  {
    lock_guard<mutex> lock(m_drapeSubroutesMutex);
    m_transitRouteInfo = isTransitRoute ? transitRouteDisplay->GetRouteInfo() : TransitRouteInfo();
  }

  if (isTransitRoute)
  {
    GetPlatform().RunTask(Platform::Thread::Gui, [transitRouteDisplay = std::move(transitRouteDisplay)]()
    { transitRouteDisplay->CreateTransitMarks(); });
  }

  bool const hasWarnings = !roadWarnings.empty();
  if (hasWarnings && m_currentRouterType == RouterType::Vehicle)
    CreateRoadWarningMarks(std::move(roadWarnings));

  if (!trafficLights.empty() && m_currentRouterType == RouterType::Vehicle)
    CreateTrafficLightMarks(std::move(trafficLights));

  return hasWarnings;
}

void RoutingManager::GetRouteFollowingInfo(routing::FollowingInfo & info) const
{
  m_routingSession.GetRouteFollowingInfo(info);
  if (!info.IsValid())
    return;

  // Driving side is route-level: read from the region of the route's start point. This is correct
  // for any route that does not cross a left/right-driving border.
  // Per-maneuver L/R (routes crossing such a border) would need the driving side stamped on
  // each RouteSegment.
  auto const countryId = m_callbacks.m_countryInfoGetter().GetRegionCountryId(m_routingSession.GetStartPoint());
  if (countryId.empty())
    return;

  auto const mwmId = m_callbacks.m_dataSourceGetter().GetMwmIdByCountryFile(platform::CountryFile(countryId));
  if (mwmId.IsAlive())
    info.m_isLeftHandTraffic = mwmId.GetInfo()->GetRegionData().Get(feature::RegionData::RD_DRIVING) == "l";
}

void RoutingManager::InsertSingleRoute(RouteBase const & route, bool isActive, double depthOffset,
                                       std::shared_ptr<TransitRouteDisplay> const & transitRouteDisplay,
                                       RoadWarningsCollection & roadWarnings,
                                       std::vector<std::pair<m2::PointD, FeatureID>> & trafficLights)
{
  if (!route.IsValid())
    return;

  float const alphaMul = isActive ? 1.0f : kAlternativeRouteAlphaMul;

  std::vector<RouteSegment> segments;
  double distance = 0.0;
  auto const subroutesCount = route.GetSubrouteCount();
  for (size_t subrouteIndex = route.GetCurrentSubrouteIdx(); subrouteIndex < subroutesCount; ++subrouteIndex)
  {
    route.GetSubrouteInfo(subrouteIndex, segments);

    auto const startPt = route.GetSubrouteAttrs(subrouteIndex).GetStart().GetPoint();
    auto subroute =
        CreateDrapeSubroute(segments, startPt, distance,
                            static_cast<double>(subroutesCount - subrouteIndex - 1) + depthOffset, m_currentRouterType);
    if (!subroute)
      continue;
    subroute->m_alphaMul = alphaMul;
    distance = segments.back().GetDistFromBeginningMerc();
    switch (m_currentRouterType)
    {
    case RouterType::Vehicle:
    {
      subroute->m_routeType = df::RouteType::Car;
      subroute->AddStyle(df::SubrouteStyle(df::kRouteColor, df::kRouteOutlineColor));
      // Skip traffic colors on alternatives — keep them visually muted and easy to distinguish.
      if (isActive)
      {
        FillTrafficForRendering(segments, subroute->m_traffic);
        FillTurnsDistancesForRendering(segments, subroute->m_baseDistance, subroute->m_turns);
      }
      break;
    }
    case RouterType::Transit:
    {
      subroute->m_routeType = df::RouteType::Transit;
      if (!transitRouteDisplay->ProcessSubroute(segments, *subroute.get()))
        continue;
      break;
    }
    case RouterType::Pedestrian:
    {
      subroute->m_routeType = df::RouteType::Pedestrian;
      subroute->AddStyle(df::SubrouteStyle(df::kRoutePedestrian, df::RoutePattern(4.0, 2.0)));
      break;
    }
    case RouterType::Bicycle:
    {
      subroute->m_routeType = df::RouteType::Bicycle;
      subroute->AddStyle(df::SubrouteStyle(df::kRouteBicycle, df::RoutePattern(8.0, 2.0)));
      if (isActive)
        FillTurnsDistancesForRendering(segments, subroute->m_baseDistance, subroute->m_turns);
      break;
    }
    case RouterType::Ruler:
    {
      subroute->m_routeType = df::RouteType::Ruler;
      subroute->AddStyle(df::SubrouteStyle(df::kRouteRuler, df::RoutePattern(16.0, 2.0)));
      break;
    }
    default: CHECK(false, ("Unknown router type"));
    }

    if (isActive)
    {
      CollectRoadWarnings(segments, startPt, subroute->m_baseDistance, roadWarnings);
      if (m_currentRouterType == RouterType::Vehicle)
        CollectTrafficLights(segments, startPt, trafficLights);
    }

    auto const subrouteId =
        m_drapeEngine.SafeCallWithResult(&df::DrapeEngine::AddSubroute, df::SubrouteConstPtr(subroute.release()));

    std::lock_guard<std::mutex> lock(m_drapeSubroutesMutex);
    m_drapeSubroutes.push_back(subrouteId);
  }
}

void RoutingManager::FollowRoute()
{
  if (!m_routingSession.EnableFollowMode())
    return;

  ClearPreviewedTurn();

  m_transitReadManager->BlockTransitSchemeMode(true /* isBlocked */);

  m_delegate.OnRouteFollow(m_currentRouterType);

  m_bmManager->GetEditSession().ClearGroup(UserMark::Type::ROAD_WARNING);
  HideRoutePoint(RouteMarkType::Start);
  SetPointsFollowingMode(true /* enabled */);

  ClearAlternativeRoutes();

  CancelRecommendation(Recommendation::RebuildAfterPointsLoading);
}

bool RoutingManager::SwapActiveAlternative(size_t idx)
{
  if (!m_routingSession.SwapActiveAlternative(idx))
    return false;

  // Re-render drape with the new active variant and notify platform UI (elevation profile,
  // route info, etc.) via the same RouteBuilded callback path used by the initial build, so
  // any cached route data on the Android/iOS side is refreshed for the new active route.
  bool hasWarnings = false;
  m_routingSession.RouteCall([this, &hasWarnings](routing::RoutesResult const & result)
  { hasWarnings = InsertRoute(result); });
  CallRouteBuilded(hasWarnings ? RouterResultCode::HasWarnings : RouterResultCode::NoError, storage::CountriesSet());
  return true;
}

bool RoutingManager::TryTapOnAlternativeRoute(m2::PointD const & mercator, double mercatorPerPixel)
{
  // Alts aren't drawn during navigation and the active route shouldn't be tap-swappable.
  if (!IsRoutingActive() || m_routingSession.IsFollowing() || !m_routingSession.IsRouteValid())
    return false;

  // Pixel-radius for the tap area. Matches the visual half-width the routes are drawn with;
  // closer than this and we treat the tap as hitting that polyline.
  double constexpr kTapPixels = 16.0;
  double const tapMerc = kTapPixels * df::VisualParams::Instance().GetVisualScale() * mercatorPerPixel;
  double const tapMercSq = tapMerc * tapMerc;
  m2::RectD tapRect(mercator, mercator);
  tapRect.Inflate(tapMerc, tapMerc);

  int targetIdx = -1;
  double bestSq = tapMercSq;
  m_routingSession.RouteCall([&](routing::RoutesResult const & result)
  {
    for (size_t i = 0; i < result.m_routes.size(); ++i)
    {
      if (i == result.m_activeIdx)
        continue;

      std::optional<m2::PointD> prev;
      result.m_routes[i].ForEachPoint([&](geometry::PointWithAltitude const & p)
      {
        if (prev)
        {
          auto const & p2 = p.GetPoint();
          if (m2::RectD(*prev, p2).IsIntersect(tapRect))
          {
            m2::ParametrizedSegment<m2::PointD> seg(*prev, p2);
            double const distSq = seg.SquaredDistanceToPoint(mercator);
            if (distSq < bestSq)
            {
              bestSq = distSq;
              targetIdx = i;
            }
          }
        }
        prev = p.GetPoint();
      });
    }
  });

  return targetIdx >= 0 ? SwapActiveAlternative(targetIdx) : false;
}

void RoutingManager::CloseRouting(bool removeRoutePoints)
{
  // Hide preview.
  HidePreviewSegments();
  m_pendingStopEdit.reset();

  if (m_routingSession.IsBuilt())
    m_routingSession.EmitCloseRoutingEvent();
  m_routingSession.Reset();
  RemoveRoute(true /* deactivateFollowing */);

  if (removeRoutePoints)
  {
    m_bmManager->GetEditSession().ClearGroup(UserMark::Type::ROUTING);
    CancelRecommendation(Recommendation::RebuildAfterPointsLoading);
  }
}

void RoutingManager::SetLastUsedRouter(RouterType type)
{
  settings::Set(kRouterTypeKey, ToString(type));
}

void RoutingManager::HideRoutePoint(RouteMarkType type, size_t intermediateIndex)
{
  RoutePointsLayout routePoints(*m_bmManager);
  RouteMarkPoint * mark = routePoints.GetRoutePointForEdit(type, intermediateIndex);
  if (mark != nullptr)
    mark->SetIsVisible(false);
}

bool RoutingManager::IsMyPosition(RouteMarkType type, size_t intermediateIndex)
{
  RoutePointsLayout routePoints(*m_bmManager);
  RouteMarkPoint const * mark = routePoints.GetRoutePoint(type, intermediateIndex);
  return mark != nullptr && mark->IsMyPosition();
}

vector<RouteMarkData> RoutingManager::GetRoutePoints() const
{
  vector<RouteMarkData> result;
  RoutePointsLayout routePoints(*m_bmManager);
  for (auto const & p : routePoints.GetRoutePoints())
    result.push_back(p->GetMarkData());
  return result;
}

size_t RoutingManager::GetRoutePointsCount() const
{
  RoutePointsLayout routePoints(*m_bmManager);
  return routePoints.GetRoutePointsCount();
}

bool RoutingManager::CouldAddIntermediatePoint() const
{
  if (!IsRoutingActive())
    return false;

  return m_bmManager->GetUserMarkIds(UserMark::Type::ROUTING).size() <
         RoutePointsLayout::kMaxIntermediatePointsCount + 2;
}

void RoutingManager::AddRoutePoint(RouteMarkData && markData, bool reorderIntermediatePoints)
{
  ASSERT(m_bmManager != nullptr, ());
  RoutePointsLayout routePoints(*m_bmManager);

  // Always replace start and finish points.
  if (markData.m_pointType == RouteMarkType::Start || markData.m_pointType == RouteMarkType::Finish)
    routePoints.RemoveRoutePoint(markData.m_pointType);

  if (markData.m_isMyPosition)
  {
    RouteMarkPoint const * mark = routePoints.GetMyPositionPoint();
    if (mark != nullptr)
      routePoints.RemoveRoutePoint(mark->GetRoutePointType(), mark->GetIntermediateIndex());
  }

  markData.m_isVisible = !markData.m_isMyPosition;
  routePoints.AddRoutePoint(std::move(markData));

  if (reorderIntermediatePoints)
    ReorderIntermediatePoints();
}

bool RoutingManager::CanEditStopsWhileNavigating() const
{
  return IsRoutingActive() && IsRoutingFollowing() && m_routingSession.IsRouteValid() && !IsRouteFinished() &&
         m_currentRouterType != RouterType::Transit && m_currentRouterType != RouterType::Ruler;
}

bool RoutingManager::IsStopEditBusy(bool isAdd)
{
  // The session drops its changed checkpoints on a reset, without a callback.
  if (m_pendingStopEdit && !m_routingSession.HasPendingCheckpoints())
    m_pendingStopEdit.reset();
  if (!m_pendingStopEdit && !m_routingSession.HasPendingCheckpoints())
    return false;

  // One edit at a time: a second one would need the route of the first. Report it rather than make
  // the caller rebuild the route as in planning, which would drop the first edit and navigation.
  LOG(LINFO, ("A stop edit is still building, try again"));
  if (m_stopEditFailedCallback)
    m_stopEditFailedCallback(isAdd, RouterResultCode::Cancelled);
  return true;
}

bool RoutingManager::AddStopWhileNavigating(RouteMarkData && markData)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("AddStopWhileNavigating"));
  ASSERT(m_bmManager != nullptr, ());
  if (!CanEditStopsWhileNavigating() || markData.m_isMyPosition)
    return false;
  if (IsStopEditBusy(true /* isAdd */))
    return true;

  RoutePointsLayout const routePoints(*m_bmManager);
  auto const & checkpoints = m_routingSession.GetCheckpoints();
  auto const & points = checkpoints.GetPoints();
  size_t const pointsAhead = points.size() - 1 - checkpoints.GetPassedIdx();
  size_t const marksCount = routePoints.GetRoutePointsCount();
  // Every checkpoint ahead must have its mark, and there must be room for another one.
  if (marksCount < pointsAhead + 1 || marksCount >= RoutePointsLayout::kMaxIntermediatePointsCount + 2)
    return false;

  // A stop at a point the route already goes to adds nothing.
  for (size_t i = checkpoints.GetPassedIdx() + 1; i < points.size(); ++i)
    if (points[i].EqualDxDy(markData.m_position, mercator::kPointEqualityEps))
      return true;

  size_t const stopIdx = m_routingSession.PredictStopPositionAlongRoute(markData.m_position);
  LOG(LINFO, ("Adding a stop while navigating before checkpoint", stopIdx, "of", points.size()));
  m2::PointD const position = markData.m_position;
  size_t const pointsAfter = points.size() - stopIdx;
  // The same path as a reroute after leaving the route: following, voice and the dashboard stay.
  // A failure is reported through the callback of SetPendingCheckpointsFailedCallback().
  if (!m_routingSession.InsertCheckpointAndRebuild(stopIdx, position, GetStopEditReadyCallback(),
                                                   nullptr /* needMoreMapsCallback */,
                                                   nullptr /* removeRouteCallback */))
  {
    return false;
  }
  m_pendingStopEdit = PendingStopEdit{std::move(markData), pointsAfter};
  return true;
}

bool RoutingManager::RemoveStopWhileNavigating(RouteMarkType type, size_t intermediateIndex)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("RemoveStopWhileNavigating"));
  ASSERT(m_bmManager != nullptr, ());
  if (type != RouteMarkType::Intermediate || !CanEditStopsWhileNavigating())
    return false;
  if (IsStopEditBusy(false /* isAdd */))
    return true;

  RoutePointsLayout routePoints(*m_bmManager);
  auto const pointsAfter = routePoints.GetPointsAfter(type, intermediateIndex);
  if (!pointsAfter)
    return false;

  auto const & checkpoints = m_routingSession.GetCheckpoints();
  size_t const pointsCount = checkpoints.GetPoints().size();
  size_t const pointsAhead = pointsCount - 1 - checkpoints.GetPassedIdx();
  if (*pointsAfter >= pointsAhead)
  {
    // The stop is passed: the route doesn't go there any more.
    routePoints.RemoveRoutePoint(type, intermediateIndex);
    SaveRoutePoints();
    return true;
  }

  size_t const stopIdx = pointsCount - 1 - *pointsAfter;
  LOG(LINFO, ("Removing a stop while navigating, checkpoint", stopIdx, "of", pointsCount));
  if (!m_routingSession.RemoveCheckpointAndRebuild(
          stopIdx, GetStopEditReadyCallback(), nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */))
  {
    return false;
  }
  m_pendingStopEdit = PendingStopEdit{std::nullopt, *pointsAfter};
  return true;
}

ReadyCallback RoutingManager::GetStopEditReadyCallback()
{
  return [this](RoutesResult const & result, RouterResultCode code) { OnRebuildRouteReady(result, code); };
}

void RoutingManager::ApplyPendingStopEdit()
{
  CHECK(m_pendingStopEdit, ());
  PendingStopEdit edit = std::move(*m_pendingStopEdit);
  m_pendingStopEdit.reset();

  {
    RoutePointsLayout routePoints(*m_bmManager);
    if (edit.m_addedStop)
    {
      if (!routePoints.InsertIntermediatePoint(std::move(*edit.m_addedStop), edit.m_pointsAfter))
        LOG(LWARNING, ("Can't add the stop mark with", edit.m_pointsAfter, "points after it"));
    }
    else
    {
      RouteMarkPoint const * mark = routePoints.GetRoutePointFromEnd(edit.m_pointsAfter);
      if (mark != nullptr && mark->GetRoutePointType() == RouteMarkType::Intermediate)
        routePoints.RemoveRoutePoint(RouteMarkType::Intermediate, mark->GetIntermediateIndex());
    }
    routePoints.SetFollowingMode(true /* enabled */);
  }
  // The user may have passed checkpoints while the route was built: don't save their marks as ahead.
  SyncPassedMarks();
  SaveRoutePoints();
}

void RoutingManager::SyncPassedMarks()
{
  if (!IsRoutingActive())
    return;

  // The route marks of the checkpoints ahead match them from the end. Passed intermediate marks may
  // already be removed (see RemoveRoute()) and the checkpoints may have changed since a checkpoint was
  // passed (see AddStopWhileNavigating()), so pass every mark before the checkpoints ahead.
  auto const & checkpoints = m_routingSession.GetCheckpoints();
  size_t const pointsAhead = checkpoints.GetPoints().size() - 1 - checkpoints.GetPassedIdx();
  auto const passed = RoutePointsLayout(*m_bmManager).GetPointsToPass(pointsAhead);
  for (auto const & [type, intermediateIndex] : passed)
    OnRoutePointPassed(type, intermediateIndex);
}

void RoutingManager::OnStopEditRebuildFailed(RouterResultCode code)
{
  // The session has dropped the changed checkpoints and goes on along the current route.
  if (!m_pendingStopEdit)
    return;
  bool const isAdd = m_pendingStopEdit->m_addedStop.has_value();
  m_pendingStopEdit.reset();
  LOG(LWARNING, ("Can't rebuild the route with the changed stops:", code, ". Following the current route."));
  if (m_stopEditFailedCallback)
    m_stopEditFailedCallback(isAdd, code);
}

void RoutingManager::ContinueRouteToPoint(RouteMarkData && markData)
{
  ASSERT(m_bmManager != nullptr, ());
  ASSERT(markData.m_pointType == RouteMarkType::Finish, ("New route point should have type RouteMarkType::Finish"));
  RoutePointsLayout routePoints(*m_bmManager);

  // Finish point is now Intermediate point
  RouteMarkPoint * finishMarkData = routePoints.GetRoutePointForEdit(RouteMarkType::Finish);
  finishMarkData->SetRoutePointType(RouteMarkType::Intermediate);
  finishMarkData->SetIntermediateIndex(routePoints.GetRoutePointsCount() - 2);

  if (markData.m_isMyPosition)
  {
    RouteMarkPoint const * mark = routePoints.GetMyPositionPoint();
    if (mark)
      routePoints.RemoveRoutePoint(mark->GetRoutePointType(), mark->GetIntermediateIndex());
  }

  markData.m_intermediateIndex = routePoints.GetRoutePointsCount() - 1;
  markData.m_isVisible = !markData.m_isMyPosition;
  routePoints.AddRoutePoint(std::move(markData));
}

void RoutingManager::RemoveRoutePoint(RouteMarkType type, size_t intermediateIndex)
{
  ASSERT(m_bmManager != nullptr, ());
  RoutePointsLayout routePoints(*m_bmManager);
  routePoints.RemoveRoutePoint(type, intermediateIndex);
}

void RoutingManager::RemoveRoutePoints()
{
  ASSERT(m_bmManager != nullptr, ());
  RoutePointsLayout routePoints(*m_bmManager);
  routePoints.RemoveRoutePoints();
}

void RoutingManager::RemoveIntermediateRoutePoints()
{
  ASSERT(m_bmManager != nullptr, ());
  RoutePointsLayout routePoints(*m_bmManager);
  routePoints.RemoveIntermediateRoutePoints();
}

void RoutingManager::MoveRoutePoint(RouteMarkType currentType, size_t currentIntermediateIndex,
                                    RouteMarkType targetType, size_t targetIntermediateIndex)
{
  ASSERT(m_bmManager != nullptr, ());
  RoutePointsLayout routePoints(*m_bmManager);
  routePoints.MoveRoutePoint(currentType, currentIntermediateIndex, targetType, targetIntermediateIndex);
}

void RoutingManager::MoveRoutePoint(size_t currentIndex, size_t targetIndex)
{
  ASSERT(m_bmManager != nullptr, ());

  RoutePointsLayout routePoints(*m_bmManager);
  size_t const sz = routePoints.GetRoutePointsCount();
  auto const convertIndex = [sz](RouteMarkType & type, size_t & index)
  {
    if (index == 0)
    {
      type = RouteMarkType::Start;
      index = 0;
    }
    else if (index + 1 == sz)
    {
      type = RouteMarkType::Finish;
      index = 0;
    }
    else
    {
      type = RouteMarkType::Intermediate;
      --index;
    }
  };
  RouteMarkType currentType;
  RouteMarkType targetType;

  convertIndex(currentType, currentIndex);
  convertIndex(targetType, targetIndex);

  routePoints.MoveRoutePoint(currentType, currentIndex, targetType, targetIndex);
}

void RoutingManager::SetPointsFollowingMode(bool enabled)
{
  ASSERT(m_bmManager != nullptr, ());
  RoutePointsLayout routePoints(*m_bmManager);
  routePoints.SetFollowingMode(enabled);
}

void RoutingManager::RemovePassedPoints()
{
  ASSERT(m_bmManager != nullptr, ());
  RoutePointsLayout routePoints(*m_bmManager);
  routePoints.RemovePassedPoints();
}

void RoutingManager::ReorderIntermediatePoints()
{
  vector<RouteMarkPoint *> prevPoints;
  vector<m2::PointD> prevPositions;
  prevPoints.reserve(RoutePointsLayout::kMaxIntermediatePointsCount);
  prevPositions.reserve(RoutePointsLayout::kMaxIntermediatePointsCount);
  RoutePointsLayout routePoints(*m_bmManager);

  RouteMarkPoint * addedPoint = nullptr;
  m2::PointD addedPosition;

  for (auto const & p : routePoints.GetRoutePoints())
  {
    CHECK(p, ());
    if (p->GetRoutePointType() == RouteMarkType::Intermediate)
    {
      // Note. An added (new) intermediate point is the first intermediate point at |routePoints.GetRoutePoints()|.
      // The other intermediate points are former ones.
      if (addedPoint == nullptr)
      {
        addedPoint = p;
        addedPosition = p->GetPivot();
      }
      else
      {
        prevPoints.push_back(p);
        prevPositions.push_back(p->GetPivot());
      }
    }
  }
  if (addedPoint == nullptr)
    return;

  CheckpointPredictor predictor(m_routingSession.GetStartPoint(), m_routingSession.GetEndPoint());

  size_t const insertIndex = predictor.PredictPosition(prevPositions, addedPosition);
  addedPoint->SetIntermediateIndex(insertIndex);
  for (size_t i = 0; i < prevPoints.size(); ++i)
    prevPoints[i]->SetIntermediateIndex(i < insertIndex ? i : i + 1);
}

void RoutingManager::GenerateNotifications(vector<string> & turnNotifications, bool announceStreets)
{
  m_routingSession.GenerateNotifications(turnNotifications, announceStreets);
}

void RoutingManager::BuildRoute(uint32_t timeoutSec)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("BuildRoute"));
  ClearPreviewedTurn();

  m_bmManager->GetEditSession().ClearGroup(UserMark::Type::TRANSIT);

  auto routePoints = GetRoutePoints();
  if (routePoints.size() < 2)
  {
    CallRouteBuilded(RouterResultCode::Cancelled, storage::CountriesSet());
    CloseRouting(false /* remove route points */);
    return;
  }

  // Update my position.
  for (auto & p : routePoints)
  {
    if (!p.m_isMyPosition)
      continue;

    auto const & myPosition = m_bmManager->MyPositionMark();
    if (!myPosition.HasPosition())
    {
      CallRouteBuilded(RouterResultCode::NoCurrentPosition, storage::CountriesSet());
      return;
    }
    p.m_position = myPosition.GetPivot();
  }

  // Check for equal points.
  for (size_t i = 0; i < routePoints.size(); i++)
  {
    for (size_t j = i + 1; j < routePoints.size(); j++)
    {
      if (routePoints[i].m_position.EqualDxDy(routePoints[j].m_position, mercator::kPointEqualityEps))
      {
        CallRouteBuilded(RouterResultCode::Cancelled, storage::CountriesSet());
        CloseRouting(false /* remove route points */);
        return;
      }
    }
  }

  if (IsRoutingActive())
    CloseRouting(false /* remove route points */);

  ShowPreviewSegments(routePoints);

  // Route points preview.
  // Disabled preview zoom to fix https://github.com/organicmaps/organicmaps/issues/5409.
  // Uncomment next lines to enable back zoom on route point add/remove.

  // m2::RectD rect = ShowPreviewSegments(routePoints);
  // rect.Scale(kRouteScaleMultiplier);
  // m_drapeEngine.SafeCall(&df::DrapeEngine::SetModelViewRect, rect, true /* applyRotation */,
  //                        -1 /* zoom */, true /* isAnim */, true /* useVisibleViewport */);

  m_routingSession.ClearPositionAccumulator();
  m_routingSession.SetUserCurrentPosition(routePoints.front().m_position);

  vector<m2::PointD> points;
  points.reserve(routePoints.size());
  for (auto const & point : routePoints)
    points.push_back(point.m_position);

  m_routingSession.BuildRoute(Checkpoints(std::move(points)), timeoutSec);
}

void RoutingManager::SetUserCurrentPosition(m2::PointD const & position)
{
  m_routingSession.PushPositionAccumulator(position);

  if (IsRoutingActive())
    m_routingSession.SetUserCurrentPosition(position);

  if (m_routeRecommendCallback != nullptr)
  {
    // Check if we've found my position almost immediately after route points loading.
    auto constexpr kFoundLocationInterval = 2.0;
    auto const elapsed = chrono::steady_clock::now() - m_loadRoutePointsTimestamp;
    auto const sec = chrono::duration_cast<chrono::duration<double>>(elapsed).count();
    if (sec <= kFoundLocationInterval)
    {
      m_routeRecommendCallback(Recommendation::RebuildAfterPointsLoading);
      CancelRecommendation(Recommendation::RebuildAfterPointsLoading);
    }
  }
}

static std::string GetNameFromPoint(RouteMarkData const & rmd)
{
  if (rmd.m_subTitle.empty())
    return "";
  return rmd.m_title;
}

kml::TrackId RoutingManager::SaveRoute()
{
  std::vector<geometry::PointWithAltitude> junctions;
  if (!RoutingSession().GetRouteJunctionPoints(junctions))
    return kml::kInvalidTrackId;

  base::Unique(junctions, [](geometry::PointWithAltitude const & p1, geometry::PointWithAltitude const & p2)
  { return AlmostEqualAbs(p1, p2, kMwmPointAccuracy); });

  auto const routePoints = GetRoutePoints();
  std::string const from = GetNameFromPoint(routePoints.front());
  std::string const to = GetNameFromPoint(routePoints.back());

  return m_bmManager->SaveRoute(std::move(junctions), from, to);
}

bool RoutingManager::DisableFollowMode()
{
  bool const disabled = m_routingSession.DisableFollowMode();
  if (disabled)
  {
    m_transitReadManager->BlockTransitSchemeMode(false /* isBlocked */);
    m_drapeEngine.SafeCall(&df::DrapeEngine::DeactivateRouteFollowing);
  }
  return disabled;
}

void RoutingManager::CheckLocationForRouting(location::GpsInfo const & info)
{
  if (!IsRoutingActive())
    return;

  SessionState const state = m_routingSession.OnLocationPositionChanged(info);
  if (state == SessionState::RouteNeedsRebuild)
  {
    m_routingSession.RebuildRoute(mercator::FromLatLon(info.m_latitude, info.m_longitude),
                                  [this](RoutesResult const & result, RouterResultCode code)
    { OnRebuildRouteReady(result, code); }, nullptr /* needMoreMapsCallback */, nullptr /* removeRouteCallback */,
                                  RouterDelegate::kNoTimeout, SessionState::RouteRebuilding,
                                  true /* adjustToPrevRoute */);
  }
}

void RoutingManager::CallRouteBuilded(RouterResultCode code, storage::CountriesSet const & absentCountries)
{
  m_routingBuildingCallback(code, absentCountries);
}

void RoutingManager::MatchLocationToRoute(location::GpsInfo & location, location::RouteMatchingInfo & routeMatchingInfo)
{
  if (!IsRoutingActive())
    return;

  bool const matchedToRoute = m_routingSession.MatchLocationToRoute(location, routeMatchingInfo);

  if (!matchedToRoute && m_currentRouterType == RouterType::Vehicle)
    m_routingSession.MatchLocationToRoadGraph(location);
}

location::RouteMatchingInfo RoutingManager::GetRouteMatchingInfo(location::GpsInfo & info)
{
  CheckLocationForRouting(info);

  location::RouteMatchingInfo routeMatchingInfo;
  MatchLocationToRoute(info, routeMatchingInfo);
  return routeMatchingInfo;
}

double RoutingManager::GetSpeedLimitForRenderer() const
{
  // -1 means an unknown speed limit, as RoutingSession::GetCurrentSpeedLimit() returns without one.
  if (m_currentRouterType != RouterType::Vehicle)
    return -1.0;
  return m_routingSession.GetCurrentSpeedLimit();
}

void RoutingManager::SetDrapeEngine(ref_ptr<df::DrapeEngine> engine, bool is3dAllowed)
{
  m_drapeEngine.Set(engine);
  if (engine == nullptr)
    return;

  // Apply gps info which was set before drape engine creation.
  if (m_gpsInfoCache != nullptr)
  {
    auto routeMatchingInfo = GetRouteMatchingInfo(*m_gpsInfoCache);
    auto const route = m_routingSession.GetRouteForTests();
    auto subPoly = route ? route->GetFollowedPolyline().ExtractSubPolyline(df::NavigationContext::kSubPolylineDistanceM)
                         : std::vector<m2::PointD>();
    m2::PointD const routePt = route ? route->GetFollowedPolyline().GetCurrentIter().m_pt : m2::PointD::Zero();
    df::NavigationContext navigationContext(m_routingSession.IsNavigable(), m_routingSession.GetDistanceToNextTurn(),
                                            GetSpeedLimitForRenderer(), routePt, std::move(subPoly));
    m_drapeEngine.SafeCall(&df::DrapeEngine::SetGpsInfo, *m_gpsInfoCache, navigationContext, routeMatchingInfo);
    m_gpsInfoCache.reset();
  }

  vector<string> symbols;
  symbols.reserve(kTransitSymbols.size() * 2);
  for (auto const & typePair : kTransitSymbols)
  {
    symbols.push_back(typePair.second + "-s");
    symbols.push_back(typePair.second + "-m");
  }
  m_drapeEngine.SafeCall(&df::DrapeEngine::RequestSymbolsSize, symbols,
                         [this, is3dAllowed](map<string, m2::PointF> && sizes)
  {
    GetPlatform().RunTask(Platform::Thread::Gui, [this, is3dAllowed, sizes = std::move(sizes)]() mutable
    {
      m_transitSymbolSizes = std::move(sizes);

      // In case of the engine reinitialization recover route.
      if (IsRoutingActive())
      {
        m_routingSession.RouteCall([this](RoutesResult const & result) { InsertRoute(result); });

        if (is3dAllowed && m_routingSession.IsFollowing())
          m_drapeEngine.SafeCall(&df::DrapeEngine::EnablePerspective);
      }
    });
  });
}

bool RoutingManager::HasRouteAltitude() const
{
  return m_loadAltitudes && m_routingSession.HasRouteAltitude();
}

bool RoutingManager::GetRouteAltitudesAndDistancesM(DistanceAltitude & da) const
{
  return m_routingSession.GetRouteAltitudesAndDistancesM(da.m_distances, da.m_altitudes);
}

void RoutingManager::DistanceAltitude::Simplify(double altitudeDeviation)
{
  class IterT
  {
    DistanceAltitude const & m_da;
    size_t m_ind = 0;

  public:
    IterT(DistanceAltitude const & da, bool isBeg) : m_da(da) { m_ind = isBeg ? 0 : m_da.GetSize(); }

    IterT(IterT const & rhs) = default;
    IterT & operator=(IterT const & rhs)
    {
      m_ind = rhs.m_ind;
      return *this;
    }

    bool operator!=(IterT const & rhs) const { return m_ind != rhs.m_ind; }

    IterT & operator++()
    {
      ++m_ind;
      return *this;
    }
    IterT operator+(size_t inc) const
    {
      IterT res = *this;
      res.m_ind += inc;
      return res;
    }
    int64_t operator-(IterT const & rhs) const { return int64_t(m_ind) - int64_t(rhs.m_ind); }

    m2::PointD operator*() const { return {m_da.m_distances[m_ind], double(m_da.m_altitudes[m_ind])}; }
  };

  std::vector<m2::PointD> out;

  // 1. Deviation from approximated altitude.
  //  double constexpr eps = 1.415; // ~sqrt(2)
  //  struct DeviationFromApproxY
  //  {
  //    double operator()(m2::PointD const & a, m2::PointD const & b, m2::PointD const & x) const
  //    {
  //      double f = (x.x - a.x) / (b.x - a.x);
  //      ASSERT(0 <= f && f <= 1, (f));  // distance is an icreasing function
  //      double const approxY = (1 - f) * a.y + f * b.y;
  //      return fabs(approxY - x.y);
  //    }
  //  } distFn;
  //  SimplifyNearOptimal(20 /* maxFalseLookAhead */, IterT(*this, true), IterT(*this, false),
  //                      eps, distFn, AccumulateSkipSmallTrg(distFn, out, eps));

  // 2. Default square distance from segment.
  SimplifyDefault(IterT(*this, true), IterT(*this, false), math::Pow2(altitudeDeviation), out);

  size_t const count = out.size();
  m_distances.resize(count);
  m_altitudes.resize(count);
  for (size_t i = 0; i < count; ++i)
  {
    m_distances[i] = out[i].x;
    m_altitudes[i] = geometry::Altitude(out[i].y);
  }
}

bool RoutingManager::DistanceAltitude::GenerateRouteAltitudeChart(uint32_t width, uint32_t height,
                                                                  vector<uint8_t> & imageRGBAData) const
{
  if (GetSize() == 0)
    return false;

  return maps::GenerateChart(width, height, m_distances, m_altitudes, GetStyleReader().GetCurrentStyle(),
                             imageRGBAData);
}

void RoutingManager::DistanceAltitude::CalculateAscentDescent(uint32_t & totalAscentM, uint32_t & totalDescentM) const
{
  totalAscentM = 0;
  totalDescentM = 0;
  for (size_t i = 1; i < m_altitudes.size(); i++)
  {
    int16_t const delta = m_altitudes[i] - m_altitudes[i - 1];
    if (delta > 0)
      totalAscentM += delta;
    else
      totalDescentM += -delta;
  }
}

std::string DebugPrint(RoutingManager::DistanceAltitude const & da)
{
  return DebugPrint(da.m_altitudes);
}

void RoutingManager::SetRouter(RouterType type)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("SetRouter"));

  if (m_currentRouterType == type)
    return;

  // Hide preview.
  HidePreviewSegments();

  SetLastUsedRouter(type);
  SetRouterImpl(type);
}

// static
uint32_t RoutingManager::InvalidRoutePointsTransactionId()
{
  return kInvalidTransactionId;
}

uint32_t RoutingManager::GenerateRoutePointsTransactionId() const
{
  static uint32_t id = kInvalidTransactionId + 1;
  return id++;
}

uint32_t RoutingManager::OpenRoutePointsTransaction()
{
  auto const id = GenerateRoutePointsTransactionId();
  m_routePointsTransactions[id].m_routeMarks = GetRoutePoints();
  return id;
}

void RoutingManager::ApplyRoutePointsTransaction(uint32_t transactionId)
{
  if (m_routePointsTransactions.find(transactionId) == m_routePointsTransactions.end())
    return;

  // If we apply a transaction we can remove all earlier transactions.
  // All older transactions must be kept since they can be applied or cancelled later.
  for (auto it = m_routePointsTransactions.begin(); it != m_routePointsTransactions.end();)
    if (it->first <= transactionId)
      it = m_routePointsTransactions.erase(it);
    else
      ++it;
}

void RoutingManager::CancelRoutePointsTransaction(uint32_t transactionId)
{
  auto const it = m_routePointsTransactions.find(transactionId);
  if (it == m_routePointsTransactions.end())
    return;
  auto routeMarks = it->second.m_routeMarks;

  // If we cancel a transaction we must remove all later transactions.
  for (auto it = m_routePointsTransactions.begin(); it != m_routePointsTransactions.end();)
    if (it->first >= transactionId)
      it = m_routePointsTransactions.erase(it);
    else
      ++it;

  // Revert route points.
  ASSERT(m_bmManager != nullptr, ());
  auto editSession = m_bmManager->GetEditSession();
  editSession.ClearGroup(UserMark::Type::ROUTING);
  RoutePointsLayout routePoints(*m_bmManager);
  for (auto & markData : routeMarks)
    routePoints.AddRoutePoint(std::move(markData));
}

bool RoutingManager::HasSavedRoutePoints() const
{
  auto const fileName = GetPlatform().SettingsPathForFile(kRoutePointsFile);
  return GetPlatform().IsFileExistsByFullPath(fileName);
}

void RoutingManager::LoadRoutePoints(LoadRouteHandler const & handler)
{
  GetPlatform().RunTask(Platform::Thread::File, [this, handler]()
  {
    if (!HasSavedRoutePoints())
    {
      if (handler)
        handler(false /* success */);
      return;
    }

    // Delete file after loading.
    auto const fileName = GetPlatform().SettingsPathForFile(kRoutePointsFile);
    SCOPE_GUARD(routePointsFileGuard, bind(&FileWriter::DeleteFileX, cref(fileName)));

    string data;
    try
    {
      ReaderPtr<Reader>(GetPlatform().GetReader(fileName)).ReadAsString(data);
    }
    catch (RootException const & ex)
    {
      LOG(LWARNING, ("Loading road points failed:", ex.Msg()));
      if (handler)
        handler(false /* success */);
      return;
    }

    auto points = DeserializeRoutePoints(data);
    if (handler && points.empty())
    {
      handler(false /* success */);
      return;
    }

    GetPlatform().RunTask(Platform::Thread::Gui, [this, handler, points = std::move(points)]() mutable
    {
      ASSERT(m_bmManager != nullptr, ());
      // If we have found my position and the saved route used the user's position, we use my position as start point.
      bool routeUsedPosition = false;
      auto const & myPosMark = m_bmManager->MyPositionMark();
      auto editSession = m_bmManager->GetEditSession();
      editSession.ClearGroup(UserMark::Type::ROUTING);
      // Saved points are already in route order, but the intermediate index isn't serialized.
      // Restore it from the position in the file and don't let the predictor reorder the points.
      size_t intermediateIndex = 0;
      for (auto & p : points)
      {
        // Check if the saved route used the user's position
        if (p.m_replaceWithMyPositionAfterRestart && p.m_pointType == RouteMarkType::Start)
          routeUsedPosition = true;

        if (p.m_replaceWithMyPositionAfterRestart && p.m_pointType == RouteMarkType::Start && myPosMark.HasPosition())
        {
          RouteMarkData startPt;
          startPt.m_pointType = RouteMarkType::Start;
          startPt.m_isMyPosition = true;
          startPt.m_position = myPosMark.GetPivot();
          AddRoutePoint(std::move(startPt), false /* reorderIntermediatePoints */);
        }
        else
        {
          if (p.m_pointType == RouteMarkType::Intermediate)
            p.m_intermediateIndex = intermediateIndex++;
          AddRoutePoint(std::move(p), false /* reorderIntermediatePoints */);
        }
      }

      // If we don't have my position and the saved route used it, save loading timestamp.
      // Probably we will get my position soon.
      if (routeUsedPosition && !myPosMark.HasPosition())
        m_loadRoutePointsTimestamp = chrono::steady_clock::now();

      if (handler)
        handler(true /* success */);
    });
  });
}

void RoutingManager::SaveRoutePoints()
{
  auto points = GetRoutePointsToSave();
  if (points.empty())
  {
    DeleteSavedRoutePoints();
    return;
  }

  GetPlatform().RunTask(Platform::Thread::File, [points = std::move(points)]()
  {
    try
    {
      auto const fileName = GetPlatform().SettingsPathForFile(kRoutePointsFile);
      FileWriter writer(fileName);
      string const pointsData = SerializeRoutePoints(points);
      writer.Write(pointsData.c_str(), pointsData.length());
    }
    catch (RootException const & ex)
    {
      LOG(LWARNING, ("Saving road points failed:", ex.Msg()));
    }
  });
}

vector<RouteMarkData> RoutingManager::GetRoutePointsToSave() const
{
  auto points = GetRoutePoints();
  if (points.size() < 2 || points.back().m_isPassed)
    return {};

  vector<RouteMarkData> result;
  result.reserve(points.size());

  // Save last passed point. It will be used on points loading if my position
  // isn't determined.
  result.emplace_back(GetLastPassedPoint(m_bmManager, points));

  for (auto & p : points)
  {
    // Here we skip passed points and the start point.
    if (p.m_isPassed || p.m_pointType == RouteMarkType::Start)
      continue;

    result.push_back(std::move(p));
  }

  if (result.size() < 2)
    return {};

  return result;
}

void RoutingManager::OnExtrapolatedLocationUpdate(location::GpsInfo const & info)
{
  location::GpsInfo gpsInfo(info);
  if (!m_drapeEngine)
    m_gpsInfoCache = make_unique<location::GpsInfo>(gpsInfo);

  auto routeMatchingInfo = GetRouteMatchingInfo(gpsInfo);
  auto const route = m_routingSession.GetRouteForTests();
  auto subPoly = route ? route->GetFollowedPolyline().ExtractSubPolyline(df::NavigationContext::kSubPolylineDistanceM)
                       : std::vector<m2::PointD>();
  m2::PointD const routePt = route ? route->GetFollowedPolyline().GetCurrentIter().m_pt : m2::PointD::Zero();
  df::NavigationContext navigationContext(m_routingSession.IsNavigable(), m_routingSession.GetDistanceToNextTurn(),
                                          GetSpeedLimitForRenderer(), routePt, std::move(subPoly));
  m_drapeEngine.SafeCall(&df::DrapeEngine::SetGpsInfo, gpsInfo, navigationContext, routeMatchingInfo);
}

void RoutingManager::DeleteSavedRoutePoints()
{
  if (!HasSavedRoutePoints())
    return;

  GetPlatform().RunTask(Platform::Thread::File, []()
  {
    auto const fileName = GetPlatform().SettingsPathForFile(kRoutePointsFile);
    FileWriter::DeleteFileX(fileName);
  });
}

void RoutingManager::UpdatePreviewMode()
{
  SetSubroutesVisibility(false /* visible */);
  HidePreviewSegments();
  ShowPreviewSegments(GetRoutePoints());
}

void RoutingManager::CancelPreviewMode()
{
  SetSubroutesVisibility(true /* visible */);
  HidePreviewSegments();
}

m2::RectD RoutingManager::ShowPreviewSegments(vector<RouteMarkData> const & routePoints)
{
  df::DrapeEngineLockGuard lock(m_drapeEngine);
  if (!lock)
    return mercator::Bounds::FullRect();

  m2::RectD rect;
  for (size_t pointIndex = 0; pointIndex + 1 < routePoints.size(); pointIndex++)
  {
    rect.Add(routePoints[pointIndex].m_position);
    rect.Add(routePoints[pointIndex + 1].m_position);
    lock.Get()->AddRoutePreviewSegment(routePoints[pointIndex].m_position, routePoints[pointIndex + 1].m_position);
  }
  return rect;
}

void RoutingManager::HidePreviewSegments()
{
  m_drapeEngine.SafeCall(&df::DrapeEngine::RemoveAllRoutePreviewSegments);
}

void RoutingManager::CancelRecommendation(Recommendation recommendation)
{
  if (recommendation == Recommendation::RebuildAfterPointsLoading)
    m_loadRoutePointsTimestamp = chrono::steady_clock::time_point();
}

void RoutingManager::SetPreviewedTurn(uint32_t segmentIndex)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("SetPreviewedTurn"));
  if (m_currentPreviewedTurnIndex.has_value() && *m_currentPreviewedTurnIndex == segmentIndex)
    return;

  m_currentPreviewedTurnIndex = segmentIndex;
  NotifyPreviewedTurnChanged();
}

void RoutingManager::ClearPreviewedTurn()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("ClearPreviewedTurn"));
  if (!m_currentPreviewedTurnIndex.has_value())
    return;

  m_currentPreviewedTurnIndex.reset();
  NotifyPreviewedTurnChanged();
}

void RoutingManager::SetPreviewedTurnChangedCallback(PreviewedTurnChangedCallback callback)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ("SetPreviewedTurnChangedCallback"));
  m_previewedTurnChangedCallback = std::move(callback);
  NotifyPreviewedTurnChanged();
}

void RoutingManager::NotifyPreviewedTurnChanged() const
{
  if (m_previewedTurnChangedCallback)
    m_previewedTurnChangedCallback(m_currentPreviewedTurnIndex.has_value(), m_currentPreviewedTurnIndex.value_or(0));
}

TransitRouteInfo RoutingManager::GetTransitRouteInfo() const
{
  lock_guard<mutex> lock(m_drapeSubroutesMutex);
  return m_transitRouteInfo;
}

void RoutingManager::SetSubroutesVisibility(bool visible)
{
  df::DrapeEngineLockGuard lock(m_drapeEngine);
  if (!lock)
    return;

  lock_guard<mutex> lockSubroutes(m_drapeSubroutesMutex);
  for (auto const & subrouteId : m_drapeSubroutes)
    lock.Get()->SetSubrouteVisibility(subrouteId, visible);
}

bool RoutingManager::IsSpeedCamLimitExceeded() const
{
  return m_routingSession.IsSpeedCamLimitExceeded();
}

std::optional<routing::RoutePlan> RoutingManager::GetRoutePlan(std::string const & locale) const
{
  return m_routingSession.GetRoutePlan(locale);
}

m2::PointD RoutingManager::GetJunctionPointForUpcomingTurn(uint32_t segmentIndex) const
{
  auto const route = m_routingSession.GetRouteForTests();
  return route ? route->GetJunctionPointForTurn(segmentIndex) : m2::PointD();
}

double RoutingManager::GetDirectionForUpcomingTurn(uint32_t segmentIndex) const
{
  auto const route = m_routingSession.GetRouteForTests();
  return route ? route->GetDirectionForTurn(segmentIndex) : 0.0;
}
