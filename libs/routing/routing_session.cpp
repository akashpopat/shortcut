#include "routing/routing_session.hpp"

#include "routing/checkpoint_predictor.hpp"

#include "routing/base/followed_polyline.hpp"
#include "routing/following_info.hpp"
#include "routing/route.hpp"
#include "routing/router_delegate.hpp"
#include "routing/traffic_stash.hpp"
#include "routing/turns.hpp"
#include "routing/vehicle_mask.hpp"

#include "routing_common/maxspeed_conversion.hpp"

#include "platform/distance.hpp"
#include "platform/location.hpp"
#include "platform/measurement_utils.hpp"
#include "platform/platform.hpp"

#include "geometry/angles.hpp"
#include "geometry/mercator.hpp"

#include "base/assert.hpp"
#include "base/logging.hpp"
#include "base/math.hpp"
#include "base/stl_helpers.hpp"

#include <algorithm>
#include <set>
#include <utility>

namespace
{
int constexpr kOnRouteMissedCount = 10;
int constexpr kAnnounceRouteMissedCount = 20;

double constexpr kShowLanesMinDistInMeters = 500.0;

// @TODO The distance may depend on the current speed.
double constexpr kShowPedestrianTurnInMeters = 20.0;

double constexpr kRunawayDistanceSensitivityMeters = 0.01;

double constexpr kCompletionPercentAccuracy = 5;

double constexpr kMinimumETASec = 60.0;
}  // namespace

namespace routing
{
using namespace location;
using namespace traffic;

void SyncSubrouteIdxOfVariants(RoutesResult & result, size_t subrouteIdx)
{
  // All variants go through the same checkpoints, so they have the same subroutes.
  for (auto & variant : result.m_routes)
    if (subrouteIdx < variant.GetSubrouteCount())
      variant.SetCurrentSubrouteIdx(subrouteIdx);
}

void FormatDistance(double dist, std::string & value, std::string & suffix)
{
  platform::Distance d = platform::Distance::CreateFormatted(dist);
  value = d.GetDistanceString();
  suffix = d.GetUnitsString();
}

RoutingSession::RoutingSession()
  : m_router(nullptr)
  , m_route(nullptr)
  , m_lastResult(nullptr)
  , m_state(SessionState::NoValidRoute)
  , m_isFollowing(false)
  , m_speedCameraManager(m_turnNotificationsMgr)
  , m_routingSettings(GetRoutingSettings(VehicleType::Car))
  , m_passedDistanceOnRouteMeters(0.0)
  , m_lastCompletionPercent(0.0)
{
  // To call |m_changeSessionStateCallback| on |m_state| initialization.
  SetState(SessionState::NoValidRoute);
  m_speedCameraManager.SetRoute(m_route);
}

void RoutingSession::Init(PointCheckCallback const & pointCheckCallback)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  CHECK(!m_router, ());
  m_router = std::make_unique<AsyncRouter>(pointCheckCallback);
}

void RoutingSession::BuildRoute(Checkpoints const & checkpoints, uint32_t timeoutSec)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  CHECK(m_router, ());
  m_checkpoints = checkpoints;
  m_pendingCheckpoints.reset();
  m_router->ClearState();
  // ClearState() makes the router build the default variant again.
  m_followsOtherVariant = false;
  m_noAdjustToPrevRoute = false;

  m_isFollowing = false;
  m_routingRebuildCount = -1;  // -1 for the first rebuild.
  m_routingRebuildAnnounceCount = 0;

  RebuildRoute(checkpoints.GetStart(), m_buildReadyCallback, m_needMoreMapsCallback, m_removeRouteCallback, timeoutSec,
               SessionState::RouteBuilding, false /* adjust */);
}

void RoutingSession::RebuildRoute(m2::PointD const & startPoint, ReadyCallback const & readyCallback,
                                  NeedMoreMapsCallback const & needMoreMapsCallback,
                                  RemoveRouteCallback const & removeRouteCallback, uint32_t timeoutSec,
                                  SessionState routeRebuildingState, bool adjustToPrevRoute)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  // A build which is not a reroute around a closure: a failure is not a failed traffic reroute.
  m_stateBeforeTrafficReroute.reset();
  ++m_routingRebuildCount;
  StartBuild(BuildRequest{startPoint, readyCallback, needMoreMapsCallback, removeRouteCallback, timeoutSec,
                          routeRebuildingState, adjustToPrevRoute, GetPassedDistanceForRebuild(routeRebuildingState),
                          routeRebuildingState == SessionState::RouteRebuilding /* fromUserPosition */});
}

double RoutingSession::GetPassedDistanceForRebuild(SessionState routeRebuildingState) const
{
  // A rebuild starts where the user is on the followed route (or where they left it), a new route at its start.
  if (routeRebuildingState != SessionState::RouteRebuilding || !IsRouteValid())
    return 0.0;
  return m_route->GetCurrentDistanceFromBeginMeters();
}

void RoutingSession::StartBuild(BuildRequest const & request)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  CHECK(m_router, ());
  // The new route replaces the one a faster route was searched for.
  CancelFasterRoute();
  // Rebuilds replace adjustment caches, so the retained result must expose only the followed
  // variant until a new result supplies usable alternatives.
  if (m_lastResult && m_lastResult->m_routes.size() > 1)
  {
    if (m_lastResult->m_activeIdx != 0)
      m_lastResult->m_routes.front() = std::move(m_lastResult->GetActive());
    m_lastResult->m_routes.resize(1);
    m_lastResult->m_activeIdx = 0;
  }
  SetState(request.m_state);
  // Recorded with the callbacks as passed, before the wrapping below: a restart wraps them once again, never twice.
  m_lastBuildRequest = request;
  if (m_lastBuildRequest->m_firstStartTime == std::chrono::steady_clock::time_point())
    m_lastBuildRequest->m_firstStartTime = std::chrono::steady_clock::now();
  // Not the session state: it goes back to OnRoute when the user drives along the old route during a rebuild.
  m_buildInFlight = true;

  auto const & direction =
      m_routingSettings.m_useDirectionForRouteBuilding ? m_positionAccumulator.GetDirection() : m2::PointD::Zero();

  bool const hasPendingCheckpoints = m_pendingCheckpoints.has_value();
  Checkpoints checkpoints(hasPendingCheckpoints ? *m_pendingCheckpoints : m_checkpoints);
  checkpoints.SetPointFrom(request.m_startPoint);

  // The callbacks of a cancelled build are not called: these are about this build. Whichever rebuild builds the
  // changed checkpoints, drop them if it fails.
  NeedMoreMapsCallback const onNeedMoreMaps =
      [this, hasPendingCheckpoints, needMoreMapsCallback = request.m_needMoreMapsCallback](
          uint64_t routeId, std::set<std::string> const & absentCountries)
  {
    // Also called after a route was found, when more maps may give a better one.
    OnBuildFinished();
    if (hasPendingCheckpoints)
      OnPendingCheckpointsFailed(RouterResultCode::NeedMoreMaps);
    if (needMoreMapsCallback)
      needMoreMapsCallback(routeId, absentCountries);
  };
  RemoveRouteCallback const onRemoveRoute =
      [this, hasPendingCheckpoints, removeRouteCallback = request.m_removeRouteCallback](RouterResultCode code)
  {
    OnBuildFinished();
    if (hasPendingCheckpoints)
      OnPendingCheckpointsFailed(code);
    if (removeRouteCallback)
      removeRouteCallback(code);
  };

  // The previous route has the subroutes of the current checkpoints: don't adjust a route through the
  // changed ones to it.
  // RoutingManager::InsertRoute draws alternatives only outside navigation, don't pay for them (this also keeps
  // reroutes around closures while following to a single route).
  ReadyCallback const readyCallback = request.m_readyCallback;
  // Nor after a switch to a faster route, which the router didn't build.
  m_router->CalculateRoute(checkpoints, direction,
                           request.m_adjustToPrevRoute && !hasPendingCheckpoints && !m_noAdjustToPrevRoute,
                           !m_isFollowing /* needAlternatives */,
                           [this, readyCallback](std::shared_ptr<RoutesResult> const & result, RouterResultCode code)
  {
    AssignRoute(result, code);
    if (readyCallback)
      readyCallback(result ? *result : RoutesResult{}, code);
  }, onNeedMoreMaps, onRemoveRoute, m_progressCallback, request.m_timeoutSec);
}

bool RoutingSession::InsertCheckpointAndRebuild(size_t pointIdx, m2::PointD const & point,
                                                ReadyCallback const & readyCallback,
                                                NeedMoreMapsCallback const & needMoreMapsCallback,
                                                RemoveRouteCallback const & removeRouteCallback)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  // After the finish there is no checkpoint ahead to insert before (Checkpoints::InsertPoint() CHECKs it).
  if (m_state == SessionState::RouteFinished || m_checkpoints.IsFinished() ||
      pointIdx <= m_checkpoints.GetPassedIdx() || pointIdx >= m_checkpoints.GetPoints().size())
  {
    LOG(LWARNING, ("Can't insert a checkpoint before", pointIdx, "into", m_checkpoints, "in state", m_state));
    return false;
  }
  m_pendingCheckpoints = m_checkpoints;
  m_pendingCheckpoints->InsertPoint(pointIdx, point);
  m_pendingEditIdx = pointIdx;
  m_pendingEditIsInsertion = true;
  RebuildRouteWithPendingCheckpoints(readyCallback, needMoreMapsCallback, removeRouteCallback);
  return true;
}

bool RoutingSession::RemoveCheckpointAndRebuild(size_t pointIdx, ReadyCallback const & readyCallback,
                                                NeedMoreMapsCallback const & needMoreMapsCallback,
                                                RemoveRouteCallback const & removeRouteCallback)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (m_state == SessionState::RouteFinished || m_checkpoints.IsFinished() ||
      pointIdx <= m_checkpoints.GetPassedIdx() || pointIdx + 1 >= m_checkpoints.GetPoints().size())
  {
    LOG(LWARNING, ("Can't remove the checkpoint", pointIdx, "from", m_checkpoints, "in state", m_state));
    return false;
  }
  m_pendingCheckpoints = m_checkpoints;
  m_pendingCheckpoints->RemovePoint(pointIdx);
  m_pendingEditIdx = pointIdx;
  m_pendingEditIsInsertion = false;
  RebuildRouteWithPendingCheckpoints(readyCallback, needMoreMapsCallback, removeRouteCallback);
  return true;
}

void RoutingSession::RebuildRouteWithPendingCheckpoints(ReadyCallback const & readyCallback,
                                                        NeedMoreMapsCallback const & needMoreMapsCallback,
                                                        RemoveRouteCallback const & removeRouteCallback)
{
  // Start from where the user is, like a reroute after leaving the route.
  m2::PointD const startPoint = m_userCurrentPositionValid ? m_userCurrentPosition : m_checkpoints.GetPointFrom();
  // DiscardPendingCheckpoints() goes back to it, e.g. to OffRoute without automatic rerouting.
  m_stateBeforePendingRebuild = m_state;
  RebuildRoute(startPoint, readyCallback, needMoreMapsCallback, removeRouteCallback, RouterDelegate::kNoTimeout,
               SessionState::RouteRebuilding, false /* adjustToPrevRoute */);
}

size_t RoutingSession::ToPendingCheckpointIdx(size_t idx) const
{
  if (idx < m_pendingEditIdx)
    return idx;
  return m_pendingEditIsInsertion ? idx + 1 : idx - 1;
}

bool RoutingSession::HasPendingCheckpoints() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return m_pendingCheckpoints.has_value();
}

void RoutingSession::DiscardPendingCheckpoints()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_pendingCheckpoints.reset();
  // Nothing else will leave the rebuilding state: go on along the current route, in the state the edit started in.
  if (m_state == SessionState::RouteRebuilding)
  {
    SessionState stateBefore = SessionState::OnRoute;
    switch (m_stateBeforePendingRebuild)
    {
    case SessionState::RouteNotStarted:
    case SessionState::OnRoute:
    case SessionState::OffRoute:
    case SessionState::RouteNeedsRebuild: stateBefore = m_stateBeforePendingRebuild; break;
    default: break;
    }
    SetState(IsRouteValid() ? stateBefore : SessionState::NoValidRoute);
  }
}

void RoutingSession::CancelBuildAtFinish()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  // A route which comes after the finish (a stop edit, a reroute) would bring the trip back with the passed
  // checkpoints, and a stop edit then can't find a checkpoint ahead. Drop changed checkpoints silently:
  // nothing is left to fail at the finish, and RoutingManager sees that they are gone.
  if (m_pendingCheckpoints)
    LOG(LINFO, ("Finish reached while changed checkpoints wait for their route: they are dropped."));
  m_router->CancelCalculation();
  m_pendingCheckpoints.reset();
  m_lastBuildRequest.reset();
  m_stateBeforeTrafficReroute.reset();
  m_buildInFlight = false;
  m_trafficChangedDuringBuild = false;
}

void RoutingSession::SetPendingCheckpointsFailedCallback(RemoveRouteCallback const & callback)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_pendingCheckpointsFailedCallback = callback;
}

void RoutingSession::OnPendingCheckpointsFailed(RouterResultCode code)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  // A route through the changed checkpoints may already be assigned (a route without some maps).
  if (!m_pendingCheckpoints)
    return;
  DiscardPendingCheckpoints();
  if (m_pendingCheckpointsFailedCallback)
    m_pendingCheckpointsFailedCallback(code);
}

Checkpoints const & RoutingSession::GetCheckpoints() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return m_checkpoints;
}

size_t RoutingSession::PredictStopPositionAlongRoute(m2::PointD const & point) const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  CHECK(m_route, ());
  return PredictPositionAlongRoute(*m_route, m_checkpoints, point);
}

m2::PointD RoutingSession::GetStartPoint() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return m_checkpoints.GetStart();
}

m2::PointD RoutingSession::GetEndPoint() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return m_checkpoints.GetFinish();
}

void RoutingSession::RemoveRoute()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());

  m_lastDistance = 0.0;
  m_moveAwayCounter = 0;
  m_moveAwayCounterSinceLastAnnounce = 0;
  m_turnNotificationsMgr.Reset();

  m_route.reset();
  m_lastResult.reset();
  m_speedCameraManager.Reset();
  m_speedCameraManager.SetRoute(m_route);
}

void RoutingSession::OnTrafficChangedDuringBuild()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  ASSERT(m_buildInFlight, ());
  if (!m_lastBuildRequest)
    return;

  // A router without traffic (walking, cycling) builds the same route.
  if (!m_router->IsTrafficAware())
    return;

  // Traffic updates come every minute while navigating: restarting a long build on each would never finish it.
  // Let an older build finish, then apply the traffic to its route like to a followed one.
  if (std::chrono::steady_clock::now() - m_lastBuildRequest->m_firstStartTime > m_maxBuildAgeForTrafficRestart)
  {
    m_trafficChangedDuringBuild = true;
    return;
  }
  RestartBuildOnTrafficUpdate();
}

void RoutingSession::OnBuildFinished()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_buildInFlight = false;
  if (m_trafficChangedDuringBuild)
  {
    m_trafficChangedDuringBuild = false;
    ScheduleTrafficChanged();
  }
}

void RoutingSession::RestartBuildOnTrafficUpdate()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  ASSERT(m_buildInFlight, ());
  if (!m_lastBuildRequest)
    return;

  // Restart with the parameters the build was launched with: a reroute from the user's position must not
  // turn into a build from the start of the old route. The user may have moved on since then.
  // Not a new rebuild: neither m_routingRebuildCount (the "Recalculating" prompt) nor a pending traffic reroute
  // (m_stateBeforeTrafficReroute) change.
  // Not ClearState(): starting a build cancels the one in progress, and ClearState() would also make the router
  // forget the route variant the user picked.
  BuildRequest request = *m_lastBuildRequest;
  if (request.m_fromUserPosition && m_userCurrentPositionValid)
  {
    request.m_startPoint = m_userCurrentPosition;
    request.m_passedDistanceM = GetPassedDistanceForRebuild(SessionState::RouteRebuilding);
  }
  StartBuild(request);
}

void RoutingSession::RerouteAroundClosure()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  bool const navigating = (m_state == SessionState::OnRoute || m_state == SessionState::OffRoute);
  m2::PointD const startPoint = navigating ? m_lastGoodPosition : m_checkpoints.GetPointFrom();

  m_stateBeforeTrafficReroute = m_state;
  ++m_trafficRerouteCount;
  // Announce "Recalculating" for the first attempt only, not for retries after failures.
  if (m_failedTrafficReroutes == 0)
    ++m_routingRebuildCount;
  // Not ClearState(): the router keeps the route variant the user picked (it doesn't adjust to the old route here).
  // AsyncRouter reports most failures through the remove-route callback, not the ready callback.
  // A failure which needs more maps is a failure too: the route without them stays (if more maps give only a better
  // route, the route is already assigned and OnTrafficRerouteFailed() does nothing).
  StartBuild(BuildRequest{startPoint, m_rebuildReadyCallback, [this](uint64_t, std::set<std::string> const &)
  { OnTrafficRerouteFailed(RouterResultCode::NeedMoreMaps); },
                          [this](RouterResultCode code) { OnTrafficRerouteFailed(code); }, RouterDelegate::kNoTimeout,
                          SessionState::RouteRebuilding, false /* adjustToPrevRoute */,
                          navigating ? GetPassedDistanceForRebuild(SessionState::RouteRebuilding) : 0.0,
                          navigating /* fromUserPosition */});
}

bool RoutingSession::OnTrafficRerouteFailed(RouterResultCode code)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  std::optional<SessionState> const stateBefore = m_stateBeforeTrafficReroute;
  m_stateBeforeTrafficReroute.reset();
  if (!stateBefore || !IsRouteValid())
    return false;

  // Keep the route, and the state the session was in (a route which was not started yet must not switch to
  // OnRoute). Back off before trying again: 1, 2, 4, ... up to 16 min.
  ++m_failedTrafficReroutes;
  auto const backoff = std::chrono::minutes(1u << std::min<uint32_t>(m_failedTrafficReroutes - 1, 4));
  m_nextTrafficRerouteTime = std::chrono::steady_clock::now() + backoff;
  LOG(LWARNING, ("Reroute around a closure failed:", code, ". Next attempt in", backoff));
  SetState(*stateBefore);
  return true;
}

void RoutingSession::SetTrafficEnabled(bool enabled)
{
  if (m_trafficEnabled.exchange(enabled) != enabled)
    ++m_trafficGeneration;
}

void RoutingSession::ScheduleTrafficChanged()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (m_trafficChangeScheduled)
    return;
  m_trafficChangeScheduled = true;
  GetPlatform().RunTask(Platform::Thread::Gui, [this]()
  {
    m_trafficChangeScheduled = false;
    OnTrafficChanged();
  });
}

void RoutingSession::SetNumMwmIds(std::shared_ptr<NumMwmIds> numMwmIds)
{
  m_numMwmIds = std::move(numMwmIds);
}

void RoutingSession::OnTrafficChanged()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  ++m_trafficChangeCount;

  switch (m_state)
  {
  case SessionState::NoValidRoute:
  case SessionState::RouteFinished:
  // The location handler rebuilds the route, with the current traffic data.
  case SessionState::RouteNeedsRebuild: return;

  case SessionState::RouteBuilding:
  case SessionState::RouteRebuilding:
  case SessionState::RouteNotStarted:
  case SessionState::RouteNoFollowing:
  case SessionState::OnRoute:
  case SessionState::OffRoute: break;
  }

  // A build in progress, also while the user drives along the old route (OnRoute): its route replaces this one.
  // A closure on the old route must not start another reroute.
  if (m_buildInFlight)
  {
    OnTrafficChangedDuringBuild();
    return;
  }
  // A failed build left the state behind: no route to update.
  if (m_state == SessionState::RouteBuilding || m_state == SessionState::RouteRebuilding)
    return;

  if (!m_route || !m_route->IsValid() || !m_route->IsTrafficAware() || !m_numMwmIds)
    return;

  auto const stash = std::make_shared<TrafficStash>(*this, m_numMwmIds);
  TrafficStash::Guard const guard(stash);  // Copies the traffic data.
  auto const result = m_route->UpdateTraffic([&stash](Segment const & segment, std::optional<double> etaFromNowSec)
  { return stash->GetSpeedGroup(segment, etaFromNowSec); });

  // Alternative routes: keep the active variant of the last result in step with the followed route, which was
  // promoted from it (RouteCall() hands the result to the drape engine).
  if (m_lastResult && m_lastResult->IsValid())
    m_lastResult->GetActive().GetRouteSegments() = m_route->GetRouteSegments();

  if (result.m_newClosureSegIdx)
  {
    if (std::chrono::steady_clock::now() < m_nextTrafficRerouteTime)
    {
      LOG(LINFO, ("Road closed ahead on the route, segment", *result.m_newClosureSegIdx,
                  ". Not rerouting yet: the last", m_failedTrafficReroutes, "reroutes failed."));
      return;
    }
    LOG(LINFO, ("Road closed ahead on the route, segment", *result.m_newClosureSegIdx, ". Rerouting."));
    RerouteAroundClosure();
    return;
  }

  LOG(LDEBUG,
      ("Traffic update: time to the end of the route", result.m_oldTimeToEndSec, "->", result.m_newTimeToEndSec, "s"));

  // A jam may make another route faster: search for one, and offer it if it saves enough (#362).
  MaybeSearchFasterRoute();
}

std::chrono::steady_clock::time_point RoutingSession::FasterRouteNow() const
{
  return m_fasterRouteClock ? m_fasterRouteClock() : std::chrono::steady_clock::now();
}

void RoutingSession::SetFasterRouteRouterFactory(FasterRouteRouterFactory factory)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  DropFasterRouteRouter();
  m_fasterRouteRouterFactory = std::move(factory);
}

void RoutingSession::SetFasterRouteCallback(FasterRouteCallback callback)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_fasterRouteCallback = std::move(callback);
}

void RoutingSession::SetFasterRouteAutoAccept(bool autoAccept)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_fasterRouteAutoAccept = autoAccept;
}

void RoutingSession::DropFasterRouteRouter()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_fasterRouteRequest.reset();
  if (m_fasterRouteRouter && m_fasterRouteRouterIsSet)
  {
    // Cancels the calculation in progress; the router is destroyed when the routing thread lets it go.
    m_fasterRouteRouter->SetRouter(nullptr, nullptr);
  }
  m_fasterRouteRouterIsSet = false;
}

bool RoutingSession::CanOfferFasterRoute() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  // Walking, cycling, transit and ruler routes have no router factory and no traffic.
  return m_fasterRouteRouterFactory && m_trafficEnabled && m_isFollowing && m_state == SessionState::OnRoute &&
         !m_pendingCheckpoints && !m_buildInFlight && m_numMwmIds && IsRouteValid() && m_route->IsTrafficAware() &&
         m_router && m_router->IsTrafficAware();
}

void RoutingSession::MaybeSearchFasterRoute()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (!CanOfferFasterRoute() || m_fasterRouteOffer)
    return;
  // Hardly anything left to save.
  if (m_route->GetCurrentTimeToEndSec() < faster_route::kMinTimeToFinishSec)
    return;

  auto const now = FasterRouteNow();
  // No search while no offer may be made anyway (cool-down, hold after a switch).
  if (now < m_noFasterRouteOfferBefore)
    return;
  if (m_fasterRouteRequest &&
      now - m_fasterRouteRequest->m_startTime >=
          std::chrono::seconds(m_fasterRouteSearchTimeoutSec) + faster_route::kSearchTimeoutMargin)
  {
    // The search timed out: the router delegate is cancelled at its deadline and no callback comes. Forget it, and
    // search again now.
    LOG(LINFO, ("The search for a faster route timed out."));
    m_fasterRouteRequest.reset();
    if (m_fasterRouteRouter)
      m_fasterRouteRouter->CancelCalculation();
    m_nextFasterRouteSearchTime = now;
  }
  // A search in progress copied the traffic when it started: restart it with the current traffic. Not a new search
  // for the interval: traffic updates come about once a minute, a search takes seconds. An older search goes on (else
  // a slow one would never end); its result is stale and dropped, and the next traffic update starts a new search.
  if (m_fasterRouteRequest && now - m_fasterRouteRequest->m_startTime >= faster_route::kMaxSearchAgeForRestart)
    return;
  if (!m_fasterRouteRequest && now < m_nextFasterRouteSearchTime)
    return;

  if (!m_fasterRouteRouter)
    m_fasterRouteRouter = std::make_unique<AsyncRouter>(nullptr /* pointCheckCallback */);
  // The search uses the strategy of the route variant the user follows (the fastest one or the other one), so that the
  // routes are compared like with like: the other variant is no jam. A variant change cancels the search in progress
  // (DropFasterRouteRouter() forgets it): the new search is not a restart.
  std::optional<std::chrono::steady_clock::time_point> restartOf;
  if (m_fasterRouteRequest)
    restartOf = m_fasterRouteRequest->m_startTime;
  if (m_fasterRouteRouterIsSet && m_fasterRouteRouterIsOtherVariant != m_followsOtherVariant)
  {
    DropFasterRouteRouter();
    restartOf.reset();
  }
  if (!m_fasterRouteRouterIsSet)
  {
    auto router = m_fasterRouteRouterFactory();
    if (!router)
      return;
    // A new router builds the default variant: switch it like IndexRouter switches when the user picks the other one.
    if (m_followsOtherVariant)
      router->SwapAltRouteToActive();
    // No absent regions: a faster route is looked for in the maps which are there.
    m_fasterRouteRouter->SetRouter(std::move(router), nullptr /* finder */);
    m_fasterRouteRouterIsSet = true;
    m_fasterRouteRouterIsOtherVariant = m_followsOtherVariant;
  }

  FasterRouteRequest request;
  if (restartOf)
  {
    request.m_startTime = *restartOf;
  }
  else
  {
    m_nextFasterRouteSearchTime = now + faster_route::kSearchInterval;
    ++m_fasterRouteSearchCount;
    request.m_startTime = now;
  }
  request.m_id = ++m_fasterRouteRequestCounter;
  request.m_routeId = m_route->GetRouteId();
  request.m_fromSegIdx = m_route->GetCurrentIter().m_ind;
  request.m_passedDistanceM = m_route->GetCurrentDistanceFromBeginMeters();
  request.m_passedCheckpointIdx = m_checkpoints.GetPassedIdx();
  request.m_trafficChangeCount = m_trafficChangeCount;
  m_fasterRouteRequest = request;

  // From where the user is, through the stops ahead, with the current routing options and traffic.
  Checkpoints checkpoints(m_checkpoints);
  checkpoints.SetPointFrom(m_userCurrentPositionValid ? m_userCurrentPosition : m_lastGoodPosition);
  auto const & direction =
      m_routingSettings.m_useDirectionForRouteBuilding ? m_positionAccumulator.GetDirection() : m2::PointD::Zero();

  uint64_t const requestId = request.m_id;
  auto const onFailure = [this, requestId](RouterResultCode code) { OnFasterRouteFound(requestId, nullptr, code); };
  // A new calculation cancels the one in progress: its callbacks are not called.
  m_fasterRouteRouter->CalculateRoute(checkpoints, direction, false /* adjustToPrevRoute */,
                                      false /* needAlternatives */,
                                      [this, requestId](std::shared_ptr<RoutesResult> result, RouterResultCode code)
  { OnFasterRouteFound(requestId, result, code); }, [onFailure](uint64_t, std::set<std::string> const &)
  { onFailure(RouterResultCode::NeedMoreMaps); }, onFailure, nullptr /* progressCallback */,
                                      m_fasterRouteSearchTimeoutSec);
}

void RoutingSession::OnFasterRouteFound(uint64_t requestId, std::shared_ptr<RoutesResult> const & result,
                                        RouterResultCode code)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (!m_fasterRouteRequest || m_fasterRouteRequest->m_id != requestId)
    return;
  FasterRouteRequest const request = *m_fasterRouteRequest;
  m_fasterRouteRequest.reset();
  ++m_fasterRouteResultCount;

  if (code != RouterResultCode::NoError || !result || !result->IsValid())
  {
    LOG(LINFO, ("No faster route:", code));
    return;
  }
  // The route, the stops passed or the traffic changed while searching.
  if (!CanOfferFasterRoute() || m_fasterRouteOffer || m_route->GetRouteId() != request.m_routeId ||
      m_checkpoints.GetPassedIdx() != request.m_passedCheckpointIdx)
  {
    return;
  }
  auto const now = FasterRouteNow();
  if (m_trafficChangeCount != request.m_trafficChangeCount)
  {
    // A search too old to be restarted: the traffic it used is stale (it may go through a new closure). Search again on
    // the next traffic update.
    m_nextFasterRouteSearchTime = now;
    return;
  }
  if (now < m_noFasterRouteOfferBefore)
    return;

  RouteBase const & candidate = result->GetActive();
  FasterRouteEvaluation const evaluation =
      EvaluateFasterRoute(*m_route, request.m_fromSegIdx, candidate, request.m_passedDistanceM);
  LOG(LINFO, ("Faster route search:", evaluation.m_verdict, "saving", evaluation.m_savingSec, "s of",
              evaluation.m_replacedTimeSec, "s replaced,", evaluation.m_currentTimeToEndSec, "s left, divergence in",
              evaluation.m_timeToDivergenceSec, "s,", evaluation.m_distanceToDivergenceM, "m"));
  if (evaluation.m_verdict == FasterRouteEvaluation::Verdict::DivergenceTooClose ||
      evaluation.m_verdict == FasterRouteEvaluation::Verdict::NoCommonStart)
  {
    // The user is about to pass where the route turns off: a search from further on may find one which turns off
    // further ahead. Don't wait the whole interval.
    m_nextFasterRouteSearchTime =
        std::min(m_nextFasterRouteSearchTime, request.m_startTime + faster_route::kSearchRetryInterval);
  }
  if (evaluation.m_verdict != FasterRouteEvaluation::Verdict::Faster)
    return;

  auto const & curSegments = m_route->GetRouteSegments();
  auto const & before = curSegments[evaluation.m_currentDivergenceSegIdx - 1];
  m2::PointD const divergencePoint = before.GetJunction().GetPoint();
  m2::PointD const rejoinPoint = curSegments[evaluation.m_currentRejoinSegIdx].GetJunction().GetPoint();

  // The driver declined a route which leaves or joins the current one here a short while ago: the same detour from
  // the next exit is the same offer.
  base::EraseIf(m_declinedFasterRoutes, [now](DeclinedFasterRoute const & d) { return d.m_until <= now; });
  for (auto const & declined : m_declinedFasterRoutes)
  {
    if (mercator::DistanceOnEarth(declined.m_divergencePoint, divergencePoint) <=
            faster_route::kDeclinedDivergenceRadiusM ||
        mercator::DistanceOnEarth(declined.m_rejoinPoint, rejoinPoint) <= faster_route::kDeclinedDivergenceRadiusM)
    {
      LOG(LINFO, ("A faster route through the same divergence or rejoin point was declined."));
      return;
    }
  }

  // Not the id of a result of the router of the followed route, which IsRouteId() compares with.
  result->m_routesId = 0;

  PendingFasterRoute pending;
  pending.m_request = request;
  pending.m_result = result;
  pending.m_deadline = now + faster_route::kOfferTimeout;
  FasterRouteOffer & offer = pending.m_offer;
  offer.m_id = ++m_fasterRouteOfferCounter;
  offer.m_savingSec = evaluation.m_savingSec;
  offer.m_timeToEndSec = evaluation.m_candidateTimeToEndSec;
  offer.m_currentTimeToEndSec = evaluation.m_currentTimeToEndSec;
  offer.m_distanceToDivergenceM = evaluation.m_distanceToDivergenceM;
  offer.m_timeToDivergenceSec = evaluation.m_timeToDivergenceSec;
  offer.m_route = std::shared_ptr<RouteBase const>(result, &candidate);
  offer.m_divergenceSegIdx = evaluation.m_candidateDivergenceSegIdx;
  offer.m_divergencePoint = divergencePoint;
  pending.m_rejoinPoint = rejoinPoint;
  offer.m_divergenceMercFromBegin = before.GetDistFromBeginningMerc();
  m_fasterRouteOffer = std::move(pending);
  // The cool-down after any offer. A switch makes it longer.
  m_noFasterRouteOfferBefore = now + faster_route::kOfferCooldown;

  if (m_fasterRouteAutoAccept)
  {
    SwitchToFasterRoute(FasterRouteEvent::AutoAccepted);
    return;
  }

  if (m_fasterRouteCallback)
    m_fasterRouteCallback(FasterRouteEvent::Offered, m_fasterRouteOffer->m_offer);

  // Time out even if no location update comes (e.g. in a tunnel). The GUI thread has no delayed tasks.
  std::weak_ptr<int> const lifetime = m_lifetime;
  uint64_t const offerId = m_fasterRouteOffer->m_offer.m_id;
  GetPlatform().RunDelayedTask(Platform::Thread::Background, faster_route::kOfferTimeout, [this, lifetime, offerId]()
  {
    GetPlatform().RunTask(Platform::Thread::Gui, [this, lifetime, offerId]()
    {
      if (lifetime.expired())
        return;
      if (m_fasterRouteOffer && m_fasterRouteOffer->m_offer.m_id == offerId)
        CheckFasterRouteOfferTimeout();
    });
  });
}

bool RoutingSession::IsFasterRouteOfferValid() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (!m_fasterRouteOffer || !CanOfferFasterRoute())
    return false;
  auto const & request = m_fasterRouteOffer->m_request;
  if (m_route->GetRouteId() != request.m_routeId || m_checkpoints.GetPassedIdx() != request.m_passedCheckpointIdx)
    return false;
  // The user must not have passed the point where the faster route leaves the current one.
  return m_route->GetMercatorDistanceFromBegin() < m_fasterRouteOffer->m_offer.m_divergenceMercFromBegin;
}

std::optional<FasterRouteOffer> RoutingSession::GetFasterRouteOffer() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (!m_fasterRouteOffer)
    return std::nullopt;
  FasterRouteOffer offer = m_fasterRouteOffer->m_offer;
  // What is left of the time to answer, e.g. for a screen which shows the offer again.
  offer.m_timeout =
      std::max(std::chrono::seconds(0),
               std::chrono::duration_cast<std::chrono::seconds>(m_fasterRouteOffer->m_deadline - FasterRouteNow()));
  return offer;
}

bool RoutingSession::MarkFasterRouteOfferShown(uint64_t offerId)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (!m_fasterRouteOffer || m_fasterRouteOffer->m_offer.m_id != offerId)
    return false;
  m_fasterRouteOffer->m_shown = true;
  return true;
}

bool RoutingSession::AcceptFasterRoute(uint64_t offerId)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (!m_fasterRouteOffer || m_fasterRouteOffer->m_offer.m_id != offerId)
    return false;
  return SwitchToFasterRoute(FasterRouteEvent::Accepted);
}

bool RoutingSession::DeclineFasterRoute(uint64_t offerId)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (!m_fasterRouteOffer || m_fasterRouteOffer->m_offer.m_id != offerId)
    return false;
  HoldDeclinedFasterRoute();
  EndFasterRouteOffer(FasterRouteEvent::Declined);
  return true;
}

void RoutingSession::CheckFasterRouteOfferTimeout()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (m_fasterRouteOffer && FasterRouteNow() >= m_fasterRouteOffer->m_deadline)
  {
    // No answer keeps the current route. If the driver saw the offer, it counts as a decline: the same offer must not
    // come back every few minutes. An offer no screen showed (e.g. the app in the background) does not.
    if (m_fasterRouteOffer->m_shown)
      HoldDeclinedFasterRoute();
    EndFasterRouteOffer(FasterRouteEvent::TimedOut);
  }
}

void RoutingSession::HoldDeclinedFasterRoute()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  CHECK(m_fasterRouteOffer, ());
  m_declinedFasterRoutes.push_back({m_fasterRouteOffer->m_offer.m_divergencePoint, m_fasterRouteOffer->m_rejoinPoint,
                                    FasterRouteNow() + faster_route::kDeclineHold});
}

void RoutingSession::EndFasterRouteOffer(FasterRouteEvent event)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (!m_fasterRouteOffer)
    return;
  FasterRouteOffer const offer = std::move(m_fasterRouteOffer->m_offer);
  m_fasterRouteOffer.reset();
  LOG(LINFO, ("Faster route offer", offer.m_id, ":", event));
  if (m_fasterRouteCallback)
    m_fasterRouteCallback(event, offer);
}

void RoutingSession::CancelFasterRoute()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (m_fasterRouteRequest)
  {
    m_fasterRouteRequest.reset();
    if (m_fasterRouteRouter)
      m_fasterRouteRouter->CancelCalculation();
  }
  // The cool-down after the offer stays.
  EndFasterRouteOffer(FasterRouteEvent::Withdrawn);
}

bool RoutingSession::SwitchToFasterRoute(FasterRouteEvent event)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  CHECK(m_fasterRouteOffer, ());
  if (!IsFasterRouteOfferValid())
  {
    CancelFasterRoute();
    return false;
  }

  PendingFasterRoute pending = std::move(*m_fasterRouteOffer);
  m_fasterRouteOffer.reset();
  m_noFasterRouteOfferBefore = std::max(m_noFasterRouteOfferBefore, FasterRouteNow() + faster_route::kSwitchHold);
  LOG(LINFO, ("Switching to the faster route of offer", pending.m_offer.m_id, ", saving", pending.m_offer.m_savingSec,
              "s:", event));

  // Like a rebuild from the user's position which needs no build: the distance driven along the current route up
  // to the start of the faster route counts for the trip progress, the stops stay. Not a rebuild: no
  // "Recalculating" (m_routingRebuildCount).
  // The router of the followed route keeps the variant the user follows (the faster route was searched with it), but
  // its next route must not be adjusted to the route it built last: that is the route the user left.
  m_noAdjustToPrevRoute = true;
  m_lastBuildRequest.reset();
  m_passedDistanceOnRouteMeters += pending.m_request.m_passedDistanceM;
  AssignRoute(pending.m_result, RouterResultCode::NoError);
  if (m_rebuildReadyCallback)
    m_rebuildReadyCallback(*pending.m_result, RouterResultCode::NoError);

  if (m_fasterRouteCallback)
    m_fasterRouteCallback(event, pending.m_offer);
  return true;
}

bool RoutingSession::IsActive() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return (m_state != SessionState::NoValidRoute);
}

bool RoutingSession::IsNavigable() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return (m_state == SessionState::RouteNotStarted || m_state == SessionState::OnRoute ||
          m_state == SessionState::RouteFinished || m_state == SessionState::OffRoute);
}

bool RoutingSession::IsBuilt() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return (IsNavigable() || m_state == SessionState::RouteNeedsRebuild);
}

bool RoutingSession::IsBuilding() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return (m_state == SessionState::RouteBuilding || m_state == SessionState::RouteRebuilding);
}

bool RoutingSession::IsBuildingOnly() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return m_state == SessionState::RouteBuilding;
}

bool RoutingSession::IsRebuildingOnly() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return m_state == SessionState::RouteRebuilding;
}

bool RoutingSession::IsFinished() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return m_state == SessionState::RouteFinished;
}

bool RoutingSession::IsNoFollowing() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return m_state == SessionState::RouteNoFollowing;
}

bool RoutingSession::IsOnRoute() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return (m_state == SessionState::OnRoute);
}

bool RoutingSession::IsFollowing() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return m_isFollowing;
}

void RoutingSession::Reset()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  ASSERT(m_router != nullptr, ());

  RemoveRoute();
  SetState(SessionState::NoValidRoute);
  m_router->ClearState();
  CancelFasterRoute();
  // Navigation ended: don't keep the router of faster route searches and its caches, nor the holds of this trip.
  DropFasterRouteRouter();
  m_noFasterRouteOfferBefore = {};
  m_nextFasterRouteSearchTime = {};
  m_declinedFasterRoutes.clear();
  m_followsOtherVariant = false;
  m_noAdjustToPrevRoute = false;
  m_pendingCheckpoints.reset();
  m_lastBuildRequest.reset();
  m_buildInFlight = false;
  m_trafficChangedDuringBuild = false;

  m_passedDistanceOnRouteMeters = 0.0;
  m_isFollowing = false;
  m_lastCompletionPercent = 0;

  // reset announcement counters
  m_routingRebuildCount = -1;
  m_routingRebuildAnnounceCount = 0;
}

void RoutingSession::SetState(SessionState state)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  // A faster route is searched for and offered only on the route. Leaving it (or a rebuild, the finish) ends both.
  if (state != SessionState::OnRoute && (m_fasterRouteRequest || m_fasterRouteOffer))
    CancelFasterRoute();
  if (m_state != state)
  {
    if (m_changeSessionStateCallback)
      m_changeSessionStateCallback(m_state, state);
    for (auto const & listener : m_changeSessionStateListeners)
      listener(m_state, state);
  }

  m_state = state;
}

SessionState RoutingSession::OnLocationPositionChanged(GpsInfo const & info)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  ASSERT_NOT_EQUAL(m_state, SessionState::NoValidRoute, ());

  if (m_state == SessionState::RouteFinished || m_state == SessionState::RouteBuilding ||
      m_state == SessionState::RouteNoFollowing || m_state == SessionState::NoValidRoute)
  {
    return m_state;
  }

  // Note. The route may not be valid here. It happens in case when while the first route
  // build is cancelled because of traffic jam were downloaded. After that route rebuilding
  // happens. While the rebuilding may be called OnLocationPositionChanged(...)
  if (!IsRouteValid())
    return m_state;

  CheckFasterRouteOfferTimeout();

  m_turnNotificationsMgr.SetSpeedMetersPerSecond(info.m_speed);

  auto const formerIter = m_route->GetCurrentIteratorTurn();
  if (m_route->MoveIterator(info))
  {
    m_moveAwayCounter = 0;
    m_moveAwayCounterSinceLastAnnounce = 0;
    m_lastDistance = 0.0;

    PassCheckpoints();

    if (m_checkpoints.IsFinished())
    {
      m_passedDistanceOnRouteMeters += m_route->GetTotalDistanceMeters();
      CancelBuildAtFinish();
      SetState(SessionState::RouteFinished);
    }
    else
    {
      SetState(SessionState::OnRoute);
      m_speedCameraManager.OnLocationPositionChanged(info);
      // E.g. the user drove past the point where the faster route leaves the current one.
      if (m_fasterRouteOffer && !IsFasterRouteOfferValid())
        CancelFasterRoute();
    }

    if (m_userCurrentPositionValid)
      m_lastGoodPosition = m_userCurrentPosition;

    auto const curIter = m_route->GetCurrentIteratorTurn();
    // If we are moving to the next segment after passing the turn
    // it means the turn is changed. So the |m_onNewTurn| should be called.
    if (IsNormalTurn(formerIter) && formerIter.m_index < curIter.m_index && m_onNewTurn)
      m_onNewTurn();

    return m_state;
  }

  if (m_state != SessionState::RouteNeedsRebuild && m_state != SessionState::RouteRebuilding)
  {
    // Distance from the last known projection on route
    // (check if we are moving far from the last known projection).
    auto const & lastGoodPoint = m_route->GetCurrentIter().m_pt;
    double const dist =
        mercator::DistanceOnEarth(lastGoodPoint, mercator::FromLatLon(info.m_latitude, info.m_longitude));
    if (AlmostEqualAbs(dist, m_lastDistance, kRunawayDistanceSensitivityMeters))
      return m_state;

    if (!info.HasSpeed() || info.m_speed < m_routingSettings.m_minSpeedForRouteRebuildMpS)
    {
      m_moveAwayCounter += 1;
      m_moveAwayCounterSinceLastAnnounce += 1;
    }
    else
    {
      m_moveAwayCounter += 2;
      m_moveAwayCounterSinceLastAnnounce += 2;
    }

    m_lastDistance = dist;

    if (m_moveAwayCounter > kOnRouteMissedCount)
    {
      if (m_autoReroute)
      {
        // The distance driven along this route counts once the new route replaces it (see AssignRoute()).
        SetState(SessionState::RouteNeedsRebuild);
      }
      else
        SetState(SessionState::OffRoute);
    }
  }

  return m_state;
}

double RoutingSession::GetDistanceToNextTurn() const
{
  if (!IsRouteValid())
    return -1;

  double distanceToTurnMeters = 0.;
  turns::TurnItem turn;
  m_route->GetNearestTurn(distanceToTurnMeters, turn);
  return distanceToTurnMeters;
}

double RoutingSession::GetCurrentSpeedLimit() const
{
  if (!IsRouteValid())
    return -1;

  SpeedInUnits speedLimit;
  m_route->GetCurrentSpeedLimit(speedLimit);
  if (speedLimit.IsNumeric())
    return measurement_utils::KmphToMps(speedLimit.GetSpeedKmPH());
  else if (speedLimit.GetSpeed() == kNoneMaxSpeed)
    return 0;
  else
    return -1.0;
}

void RoutingSession::GetRouteFollowingInfo(FollowingInfo & info) const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());

  if (!IsRouteValid())
  {
    // Nothing should be displayed on the screen about turns if these lines are executed.
    info = FollowingInfo();
    info.m_routingSessionState = m_state;
    info.m_indexOfNextStop = -1;  // Invalid next stop index.
    return;
  }

  if (!IsNavigable())
  {
    info = FollowingInfo();
    info.m_distToTarget = platform::Distance::CreateFormatted(m_route->GetTotalDistanceMeters());
    info.m_time = static_cast<int>(std::max(kMinimumETASec, m_route->GetCurrentTimeToEndSec()));
    info.m_routingSessionState = m_state;
    info.m_indexOfNextStop = -1;  // Invalid next stop index.
    return;
  }

  info.m_distToTarget = platform::Distance::CreateFormatted(m_route->GetCurrentDistanceToEndMeters());

  double distanceToTurnMeters = 0.;
  turns::TurnItem turn;
  m_route->GetNearestTurn(distanceToTurnMeters, turn);
  info.m_distToTurn = platform::Distance::CreateFormatted(distanceToTurnMeters);
  info.m_routeId = m_route->GetRouteId();
  info.m_turnIndex = turn.m_index;
  info.m_currentStep = m_route->GetStepSequenceForTurn(turn.m_index);
  // Provide next step, m_nextTurn comes from the TTS engine only when you are close to the turn
  if (info.m_currentStep)
    info.m_nextStep = m_route->GetNextStepSequence(*info.m_currentStep, turns::sound::kSecondTurnThresholdDistM);
  info.m_firstNotificationDistM = m_turnNotificationsMgr.GetFirstNotificationDistM();
  info.m_secondNotificationDistM = m_turnNotificationsMgr.GetSecondNotificationDistM();
  info.m_turn = turn.m_turn;

  info.m_speedLimitMps = GetCurrentSpeedLimit();

  // The turn after the next one.
  if (m_routingSettings.m_showTurnAfterNext)
    info.m_nextTurn = m_turnNotificationsMgr.GetSecondTurnNotification();
  else
    info.m_nextTurn = routing::turns::CarDirection::None;

  info.m_exitNum = turn.m_exitNum;
  info.m_time = static_cast<int>(std::max(kMinimumETASec, m_route->GetCurrentTimeToEndSec()));

  RouteSegment::RoadNameInfo currentRoadNameInfo;
  m_route->GetCurrentStreetName(currentRoadNameInfo);
  GetFullRoadName(currentRoadNameInfo, info.m_currentStreetShields, info.m_currentStreetName);
  RouteSegment::RoadNameInfo nextRoadNameInfo;
  m_route->GetNextTurnStreetName(nextRoadNameInfo);
  RoadInfo const nextRoadInfo = GetRoadInfo(nextRoadNameInfo);
  info.m_nextStreetName = nextRoadInfo.m_formattedName;
  info.m_nextStreetShields = nextRoadInfo.m_shields;
  // Carry the structured components so platform UIs can build their own instruction variants
  info.m_nextRoadInfo = nextRoadInfo;
  if (info.m_currentStep)
  {
    auto const stepTurnIndex = m_route->GetTurnIndexForStepSequence(*info.m_currentStep);
    if (stepTurnIndex && *stepTurnIndex != turn.m_index)
    {
      RouteSegment::RoadNameInfo stepRoadNameInfo;
      m_route->GetClosestStreetNameAfterIdx(*stepTurnIndex, stepRoadNameInfo);
      info.m_nextRoadInfo = GetRoadInfo(stepRoadNameInfo);
    }
  }

  RouteSegment::RoadNameInfo nextNextRoadNameInfo;
  m_route->GetNextNextTurnStreetName(nextNextRoadNameInfo);
  GetFullRoadName(nextNextRoadNameInfo, info.m_nextNextStreetShields, info.m_nextNextStreetName);

  info.m_completionPercent = GetCompletionPercent();

  // Lane information.
  info.m_lanes.clear();
  if (distanceToTurnMeters < kShowLanesMinDistInMeters || m_route->GetCurrentTimeToNearestTurnSec() < 60.0)
    info.m_lanes = turn.m_lanes;

  // Pedestrian info.
  info.m_pedestrianTurn =
      (distanceToTurnMeters < kShowPedestrianTurnInMeters) ? turn.m_pedestrianTurn : turns::PedestrianDirection::None;

  // Routing session state.
  info.m_routingSessionState = m_state;

  // Get number of subroutes.
  size_t subrouteCount = m_route->GetSubrouteCount();

  // Get index of the subroute that we're currently in.
  size_t currentSubrouteIdx = m_route->GetCurrentSubrouteIdx();

  // Set index of next intermediate stop:
  //  0 = there are no next intermediate stops.
  //  1 = intermediate stop #1.
  //  2 = intermediate stop #2.
  //  and so on...
  if (currentSubrouteIdx == (subrouteCount - 1))
  {
    // We're in the last subroute (There are no more intermediate stops).
    info.m_indexOfNextStop = 0;
    return;
  }

  // Set the index of the next intermediate stop.
  info.m_indexOfNextStop = (int)currentSubrouteIdx + 1;

  // Get index of end segment of the subroute.
  size_t subrouteEndSegmentIdx = m_route->GetSubrouteAttrs(currentSubrouteIdx).GetEndSegmentIdx();

  // Get remaining distance to end of subroute.
  info.m_distToNextStop =
      platform::Distance::CreateFormatted(m_route->GetCurrentDistanceToSegmentMeters(subrouteEndSegmentIdx));

  // Get remaining time to end of subroute.
  info.m_timeToNextStop = std::max(kMinimumETASec, m_route->GetCurrentTimeToSegmentSec(subrouteEndSegmentIdx));
}

double RoutingSession::GetCompletionPercent() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (!IsRouteValid())
    return 0;

  double const denominator = m_passedDistanceOnRouteMeters + m_route->GetTotalDistanceMeters();
  if (denominator == 0.0)
    return 0;

  double const percent =
      100.0 * (m_passedDistanceOnRouteMeters + m_route->GetCurrentDistanceFromBeginMeters()) / denominator;
  if (percent - m_lastCompletionPercent > kCompletionPercentAccuracy)
    m_lastCompletionPercent = percent;
  return percent;
}

AbsentRegionsFinder::RegionsSetT RoutingSession::GetAllRegions()
{
  ASSERT(m_router, ("m_router is null, this is most likely an error and will cause unexpected behavior"));
  if (!m_router)
    return {};
  return m_router->GetAllRegions();
}

std::vector<double> RoutingSession::GetIntermediateStopsProgress() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  std::vector<double> progressArray;

  if (IsRouteValid())
  {
    double totalRouteDistance = m_passedDistanceOnRouteMeters + m_route->GetTotalDistanceMeters();

    for (size_t i = 0; i < (m_route->GetSubrouteCount() - 1); i++)
    {
      size_t subrouteEndSegmentIdx = m_route->GetSubrouteAttrs(i).GetEndSegmentIdx();
      double distanceToSubrouteEndSegment = m_passedDistanceOnRouteMeters +
        m_route->GetDistanceFromBeginToSegmentMeters(subrouteEndSegmentIdx);
      progressArray.push_back(distanceToSubrouteEndSegment * 100.0 / totalRouteDistance);
    }
  }

  return progressArray;
}

void RoutingSession::PassCheckpoints()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  while (!m_checkpoints.IsFinished() && m_route->IsSubroutePassed(m_checkpoints.GetPassedIdx()))
  {
    m_route->PassNextSubroute();
    // Keep the RouteBases in m_lastResult in sync so a later RouteCall (e.g. drape engine
    // reinit) doesn't re-render already-passed subroutes via InsertSingleRoute's
    // route.GetCurrentSubrouteIdx() loop start. All variants: SwapActiveAlternative() follows one of them.
    if (m_lastResult)
    {
      CHECK(m_lastResult->IsValid(), ());
      SyncSubrouteIdxOfVariants(*m_lastResult, m_route->GetCurrentSubrouteIdx());
    }

    m_checkpoints.PassNextPoint();
    // Keep the checkpoints waiting for their route up to date.
    while (m_pendingCheckpoints && !m_pendingCheckpoints->IsFinished() &&
           m_pendingCheckpoints->GetPassedIdx() < ToPendingCheckpointIdx(m_checkpoints.GetPassedIdx()))
    {
      m_pendingCheckpoints->PassNextPoint();
    }
    LOG(LINFO, ("Pass checkpoint, ", m_checkpoints));
    if (m_checkpointCallback)
      m_checkpointCallback(m_checkpoints.GetPassedIdx());
  }
}

void RoutingSession::GenerateNotifications(std::vector<std::string> & notifications, bool announceStreets)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  notifications.clear();

  // Generate recalculating notification if needed and reset
  if (m_routingRebuildCount > m_routingRebuildAnnounceCount)
  {
    m_routingRebuildAnnounceCount = m_routingRebuildCount;
    // Like turn texts, only voice it when turn notifications are enabled (e.g. not in iOS speed-camera-only mode).
    if (m_turnNotificationsMgr.IsEnabled())
      notifications.emplace_back(m_turnNotificationsMgr.GenerateRecalculatingText());
    return;
  }

  // Route missed notifications
  if (!m_autoReroute /* if we will not be rerouting (see case above) */
      // if this is the first announcement, we can use a shorter threshold as the user wants to know right away
      && ((m_moveAwayCounter == m_moveAwayCounterSinceLastAnnounce &&
           m_moveAwayCounterSinceLastAnnounce > kOnRouteMissedCount)
          // for second or higher announcement, we use a longer interval to avoid being repetitive
          || (m_moveAwayCounterSinceLastAnnounce > kAnnounceRouteMissedCount)))
  {
    m_moveAwayCounterSinceLastAnnounce = 0;
    if (m_turnNotificationsMgr.IsEnabled())
      notifications.emplace_back(m_turnNotificationsMgr.GenerateOffRouteText(m_lastDistance));
    return;
  }

  // Voice turn notifications.
  if (!m_routingSettings.m_soundDirection)
    return;

  if (!IsRouteValid() || !IsNavigable())
    return;

  // Generate turns notifications.
  std::vector<turns::TurnItemDist> turns;
  if (m_route->GetNextTurns(turns))
  {
    RouteSegment::RoadNameInfo nextStreetInfo;

    // only populate nextStreetInfo if TtsStreetNames is enabled
    if (announceStreets)
      m_route->GetNextTurnStreetName(nextStreetInfo);

    m_turnNotificationsMgr.GenerateTurnNotifications(turns, notifications, nextStreetInfo);
  }

  m_speedCameraManager.GenerateNotifications(notifications);
}

void RoutingSession::SetAutoReroute(bool autoReroute)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());

  if (autoReroute)
  {
    // If we are off the route, recalculate immediately.
    AutoReroute();
  }

  m_autoReroute = autoReroute;
}

bool RoutingSession::AutoReroute()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());

  if (m_state == SessionState::OffRoute)
  {
    SetState(SessionState::RouteNeedsRebuild);
    return true;
  }

  return false;
}

void RoutingSession::AssignRoute(std::shared_ptr<RoutesResult> const & result, RouterResultCode e)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  OnBuildFinished();

  if (e != RouterResultCode::NoError || !result || !result->IsValid())
  {
    // Drop changed checkpoints which failed to get a route first, also when a reroute around a closure failed.
    bool const hadPendingCheckpoints = m_pendingCheckpoints.has_value();
    m_pendingCheckpoints.reset();
    // A failed reroute around a closure keeps the state the session was in (see OnTrafficRerouteFailed()).
    // Otherwise: if the former route is valid let's continue moving along it, if not, set the corresponding state.
    if (!OnTrafficRerouteFailed(e))
    {
      if (IsRouteValid())
        SetState(SessionState::OnRoute);
      else
        SetState(SessionState::NoValidRoute);
    }
    if (hadPendingCheckpoints && m_pendingCheckpointsFailedCallback)
      m_pendingCheckpointsFailedCallback(e);
    return;
  }

  m_stateBeforeTrafficReroute.reset();
  m_failedTrafficReroutes = 0;
  m_nextTrafficRerouteTime = {};

  // A rebuild from the user's position (a reroute after leaving the route, a stop edit, a reroute around a closure)
  // continues the trip: keep the distance driven along the replaced route for the progress of the trip.
  if (m_lastBuildRequest)
  {
    m_passedDistanceOnRouteMeters += m_lastBuildRequest->m_passedDistanceM;
    // The router built this route: the next one may be adjusted to it.
    m_noAdjustToPrevRoute = false;
  }
  m_lastBuildRequest.reset();

  RemoveRoute();
  SetState(SessionState::RouteNotStarted);
  m_lastCompletionPercent = 0;

  // Promote the active alternative (RouteBase) to a followed Route.
  auto route = std::make_shared<Route>(result->GetActive());
  bool const hasPendingCheckpoints = m_pendingCheckpoints.has_value();
  if (hasPendingCheckpoints)
  {
    m_checkpoints = *m_pendingCheckpoints;
    m_pendingCheckpoints.reset();
  }
  if (hasPendingCheckpoints && route->GetCurrentSubrouteIdx() < m_checkpoints.GetPassedIdx())
  {
    // The user passed checkpoints while the route was built: the route starts before them.
    while (route->GetCurrentSubrouteIdx() < m_checkpoints.GetPassedIdx() &&
           route->GetCurrentSubrouteIdx() + 1 < route->GetSubrouteCount())
    {
      route->PassNextSubroute();
    }
    // Like PassCheckpoints(), keep the variants in sync with the followed route.
    SyncSubrouteIdxOfVariants(*result, route->GetCurrentSubrouteIdx());
  }
  else
  {
    m_checkpoints.SetPointFrom(route->GetPoly().Front());
  }
  route->SetRoutingSettings(m_routingSettings);
  route->SetRouteId(++m_followedRouteIdCounter);
  m_route = route;

  m_lastResult = result;

  m_speedCameraManager.Reset();
  m_speedCameraManager.SetRoute(m_route);
}

bool RoutingSession::SwapActiveAlternative(size_t idx)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (!m_lastResult || idx >= m_lastResult->m_routes.size() || idx == m_lastResult->m_activeIdx)
    return false;
  // The alternatives go through the current checkpoints, not through the changed ones waiting for their route.
  if (m_pendingCheckpoints)
    return false;

  // Validate the cache generation before changing the GUI-owned selection.
  if (!m_router || !m_router->SwapAltRouteToActive(m_lastResult->m_routesId))
    return false;
  // The router builds the other variant from now on.
  m_followsOtherVariant = !m_followsOtherVariant;
  CancelFasterRoute();

  m_lastResult->m_activeIdx = idx;
  // Promote the newly-active RouteBase to a followed Route, preserving the session's routing settings.
  auto route = std::make_shared<Route>(m_lastResult->GetActive());
  route->SetRoutingSettings(m_routingSettings);
  route->SetRouteId(++m_followedRouteIdCounter);
  m_route = route;

  // Reset all per-route state tied to the previous active's geometry so the new alternative
  // starts with a clean follow/match/notify pipeline. Mirrors RemoveRoute() + AssignRoute()
  // for the bits that matter when m_lastResult itself is reused.
  m_lastDistance = 0.0;
  m_moveAwayCounter = 0;
  m_moveAwayCounterSinceLastAnnounce = 0;
  m_lastCompletionPercent = 0;
  m_passedDistanceOnRouteMeters = 0.0;
  m_turnNotificationsMgr.Reset();
  m_checkpoints.SetPointFrom(m_route->GetPoly().Front());

  m_speedCameraManager.Reset();
  m_speedCameraManager.SetRoute(m_route);
  return true;
}

void RoutingSession::AssignRouteForTesting(Route && route, RouterResultCode e)
{
  auto result = std::make_shared<RoutesResult>();
  if (route.IsValid())
    result->m_routes.emplace_back(std::move(static_cast<RouteBase &>(route)));
  AssignRoute(result, e);
}

void RoutingSession::SetRouter(std::unique_ptr<IRouter> && router, std::unique_ptr<AbsentRegionsFinder> && finder)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  ASSERT(m_router != nullptr, ());
  Reset();
  m_router->SetRouter(std::move(router), std::move(finder));
}

void RoutingSession::MatchLocationToRoadGraph(location::GpsInfo & location)
{
  auto const locationMerc = mercator::FromLatLon(location.m_latitude, location.m_longitude);
  double const radius = m_routingSettings.m_matchingThresholdM;

  m2::PointD const direction = m_positionAccumulator.GetDirection();

  static auto constexpr kEps = 1e-5;
  if (AlmostEqualAbs(direction, m2::PointD::Zero(), kEps))
    return;

  EdgeProj proj;
  if (!m_router->FindClosestProjectionToRoad(locationMerc, direction, radius, proj))
  {
    m_projectedToRoadGraph = false;
    return;
  }

  // First matching to the same road. We pull coordinates and angle on the following matchings.
  if (!m_projectedToRoadGraph)
  {
    m_projectedToRoadGraph = true;
    m_proj = proj;
    return;
  }

  if (m_proj.m_edge.GetFeatureId() == proj.m_edge.GetFeatureId())
  {
    if (m_routingSettings.m_matchRoute)
    {
      if (!AlmostEqualAbs(m_proj.m_point, proj.m_point, kEps))
        location.m_bearing = location::AngleToBearing(math::RadToDeg(ang::AngleTo(m_proj.m_point, proj.m_point)));
    }

    location.m_latitude = mercator::YToLat(proj.m_point.y);
    location.m_longitude = mercator::XToLon(proj.m_point.x);
  }
  else
  {
    m_projectedToRoadGraph = false;
  }

  m_proj = proj;
}

bool RoutingSession::MatchLocationToRoute(location::GpsInfo & location, location::RouteMatchingInfo & routeMatchingInfo)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (!IsOnRoute())
    return true;

  ASSERT(m_route, ());

  bool const matchedToRoute = m_route->MatchLocationToRoute(location, routeMatchingInfo);
  if (matchedToRoute)
    m_projectedToRoadGraph = false;

  return matchedToRoute;
}

traffic::SpeedGroup RoutingSession::MatchTraffic(location::RouteMatchingInfo const & routeMatchingInfo) const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (!routeMatchingInfo.IsMatched() || !m_route)
    return SpeedGroup::Unknown;

  size_t const index = routeMatchingInfo.GetIndexInRoute();

  return m_route->GetTraffic(index);
}

bool RoutingSession::DisableFollowMode()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  LOG(LINFO, ("Routing disables a following mode. SessionState: ", m_state));
  if (m_state == SessionState::RouteNotStarted || m_state == SessionState::OnRoute || m_state == SessionState::OffRoute)
  {
    SetState(SessionState::RouteNoFollowing);
    m_isFollowing = false;
    return true;
  }
  return false;
}

bool RoutingSession::EnableFollowMode()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  LOG(LINFO, ("Routing enables a following mode. SessionState: ", m_state));
  if (m_state == SessionState::RouteNotStarted || m_state == SessionState::OnRoute)
  {
    SetState(SessionState::OnRoute);
    m_isFollowing = true;
  }
  else if (m_state == SessionState::OffRoute)
  {
    m_isFollowing = true;
  }
  return m_isFollowing;
}

void RoutingSession::SetRoutingSettings(RoutingSettings const & routingSettings)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_routingSettings = routingSettings;
}

void RoutingSession::SetRoutingCallbacks(ReadyCallback const & buildReadyCallback,
                                         ReadyCallback const & rebuildReadyCallback,
                                         NeedMoreMapsCallback const & needMoreMapsCallback,
                                         RemoveRouteCallback const & removeRouteCallback)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_buildReadyCallback = buildReadyCallback;
  m_rebuildReadyCallback = rebuildReadyCallback;
  m_needMoreMapsCallback = needMoreMapsCallback;
  m_removeRouteCallback = removeRouteCallback;
}

void RoutingSession::SetSpeedCamShowCallback(SpeedCameraShowCallback && callback)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_speedCameraManager.SetSpeedCamShowCallback(std::move(callback));
}

void RoutingSession::SetSpeedCamClearCallback(SpeedCameraClearCallback && callback)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_speedCameraManager.SetSpeedCamClearCallback(std::move(callback));
}

void RoutingSession::SetProgressCallback(ProgressCallback const & progressCallback)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_progressCallback = progressCallback;
}

void RoutingSession::SetCheckpointCallback(CheckpointCallback const & checkpointCallback)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_checkpointCallback = checkpointCallback;
}

void RoutingSession::SetChangeSessionStateCallback(ChangeSessionStateCallback const & changeSessionStateCallback)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_changeSessionStateCallback = changeSessionStateCallback;
}

void RoutingSession::AddChangeSessionStateListener(ChangeSessionStateCallback const & listener)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  CHECK(listener, ());
  m_changeSessionStateListeners.push_back(listener);
}

void RoutingSession::SetOnNewTurnCallback(OnNewTurn const & onNewTurn)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_onNewTurn = onNewTurn;
}

void RoutingSession::SetUserCurrentPosition(m2::PointD const & position)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());

  m_userCurrentPosition = position;
  m_userCurrentPositionValid = true;
}

void RoutingSession::PushPositionAccumulator(m2::PointD const & position)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());

  m_positionAccumulator.PushNextPoint(position);
}
void RoutingSession::ClearPositionAccumulator()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());

  m_positionAccumulator.Clear();
}

void RoutingSession::EnableTurnNotifications(bool enable)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_turnNotificationsMgr.Enable(enable);
}

bool RoutingSession::AreTurnNotificationsEnabled() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return m_turnNotificationsMgr.IsEnabled();
}

void RoutingSession::SetTurnNotificationsUnits(measurement_utils::Units const units)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_turnNotificationsMgr.SetLengthUnits(units);
}

void RoutingSession::SetTurnNotificationsLocale(std::string const & locale)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  LOG(LINFO, ("The language for turn notifications is", locale));
  m_turnNotificationsMgr.SetLocale(locale);
}

std::string RoutingSession::GetTurnNotificationsLocale() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return m_turnNotificationsMgr.GetLocale();
}

void RoutingSession::RouteCall(RouteCallback const & callback) const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  // May be nullptr after RoutingManager::SetDrapeEngine (restoring OGL context?).
  if (m_lastResult)
    callback(*m_lastResult);
}

bool RoutingSession::FollowedRouteCall(std::function<void(Route const &)> const & callback) const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (!m_route || !m_route->IsValid())
    return false;
  callback(*m_route);
  return true;
}

void RoutingSession::EmitCloseRoutingEvent() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  ASSERT(m_route && m_route->IsValid(), ());
}

bool RoutingSession::HasRouteAltitude() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return m_route && m_route->HaveAltitudes();
}

bool RoutingSession::IsRouteId(uint64_t routeId) const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return m_lastResult && m_lastResult->m_routesId == routeId;
}

bool RoutingSession::IsRouteValid() const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  return m_route && m_route->IsValid();
}

bool RoutingSession::GetRouteJunctionPoints(std::vector<geometry::PointWithAltitude> & routeJunctionPoints) const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (!IsRouteValid())
    return false;

  auto const & segments = m_route->GetRouteSegments();
  CHECK(!segments.empty(), ());

  routeJunctionPoints.reserve(segments.size());
  for (auto const & s : segments)
    routeJunctionPoints.push_back(s.GetJunction());

  return true;
}

bool RoutingSession::GetRouteAltitudesAndDistancesM(std::vector<double> & routeSegDistanceM,
                                                    geometry::Altitudes & routeAltitudesM) const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (!IsRouteValid() || !m_route->HaveAltitudes())
    return false;

  auto const & distances = m_route->GetSegDistanceMeters();
  routeSegDistanceM.reserve(distances.size() + 1);
  routeSegDistanceM.push_back(0);
  routeSegDistanceM.insert(routeSegDistanceM.end(), distances.begin(), distances.end());

  m_route->GetAltitudes(routeAltitudesM);

  ASSERT_EQUAL(routeSegDistanceM.size(), routeAltitudesM.size(), ());
  return true;
}

void RoutingSession::OnTrafficInfoClear()
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  Clear();
  ScheduleTrafficChanged();
}

void RoutingSession::OnTrafficInfoAdded(TrafficInfo && info)
{
  // Create a shared copy of the coloring in `info` and post it
  TrafficInfo::Coloring const & fullColoring = info.GetColoring();
  auto coloring = std::make_shared<TrafficInfo::Coloring>();
  for (auto const & kv : fullColoring.m_unconditional)
  {
    ASSERT_NOT_EQUAL(kv.second, SpeedGroup::Unknown, ());
    coloring->m_unconditional.insert(kv);
  }

  for (auto const & [condition, conditionalColoring] : fullColoring.m_conditional)
    for (auto const & kv : conditionalColoring)
    {
      ASSERT_NOT_EQUAL(kv.second, SpeedGroup::Unknown, ());
      coloring->m_conditional[condition].insert(kv);
    }

  /*
   * Note: `coloring` is not guaranteed to be valid after the call to `RunTask()`, do not use it after
   * posting the task.
   */
  auto const mwmId = info.GetMwmId();
  uint64_t const generation = m_trafficGeneration;
  GetPlatform().RunTask(Platform::Thread::Gui, [this, mwmId, coloring, generation]()
  {
    CHECK_THREAD_CHECKER(m_threadChecker, ());
    // Traffic may have been disabled (and cleared) after this update was queued.
    if (!m_trafficEnabled || generation != m_trafficGeneration)
      return;
    Set(mwmId, coloring);
    ScheduleTrafficChanged();
  });
}

void RoutingSession::OnTrafficInfoRemoved(MwmSet::MwmId const & mwmId)
{
  uint64_t const generation = m_trafficGeneration;
  GetPlatform().RunTask(Platform::Thread::Gui, [this, mwmId, generation]()
  {
    CHECK_THREAD_CHECKER(m_threadChecker, ());
    if (!m_trafficEnabled || generation != m_trafficGeneration)
      return;
    Remove(mwmId);
    ScheduleTrafficChanged();
  });
}

void RoutingSession::CopyTraffic(traffic::AllMwmTrafficInfo & trafficColoring) const
{
  TrafficCache::CopyTraffic(trafficColoring);
}

std::optional<routing::RoutePlan> RoutingSession::GetRoutePlan(std::string const & locale) const
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  if (!m_route || !m_route->IsValid())
    return std::nullopt;

  return routing::RoutePlan{m_route->GetRouteId(), m_route->GetTurnsForDisplay(locale)};
}

void RoutingSession::SetLocaleWithJsonForTesting(std::string const & json, std::string const & locale)
{
  CHECK_THREAD_CHECKER(m_threadChecker, ());
  m_turnNotificationsMgr.SetLocaleWithJsonForTesting(json, locale);
}

std::string DebugPrint(SessionState state)
{
  switch (state)
  {
  case SessionState::NoValidRoute: return "NoValidRoute";
  case SessionState::RouteBuilding: return "RouteBuilding";
  case SessionState::RouteNotStarted: return "RouteNotStarted";
  case SessionState::OnRoute: return "OnRoute";
  case SessionState::RouteNeedsRebuild: return "RouteNeedsRebuild";
  case SessionState::RouteFinished: return "RouteFinished";
  case SessionState::RouteNoFollowing: return "RouteNoFollowing";
  case SessionState::RouteRebuilding: return "RouteRebuilding";
  case SessionState::OffRoute: return "OffRoute";
  }
  UNREACHABLE();
}
}  // namespace routing
