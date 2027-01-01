#pragma once

#include "routing/absent_regions_finder.hpp"
#include "routing/async_router.hpp"
#include "routing/checkpoints.hpp"
#include "routing/faster_route.hpp"
#include "routing/position_accumulator.hpp"
#include "routing/route_step.hpp"
#include "routing/router.hpp"
#include "routing/routing_callbacks.hpp"
#include "routing/routing_settings.hpp"
#include "routing/speed_camera_manager.hpp"
#include "routing/turns_notification_manager.hpp"

#include "routing_common/num_mwm_id.hpp"

#include "traffic/speed_groups.hpp"
#include "traffic/traffic_cache.hpp"
#include "traffic/traffic_info.hpp"

#include "indexer/mwm_set.hpp"

#include "geometry/point2d.hpp"
#include "geometry/point_with_altitude.hpp"

#include "base/thread_checker.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <queue>
#include <string>
#include <vector>

namespace location
{
class RouteMatchingInfo;
}

namespace routing
{
class FollowingInfo;

/**
 * @brief This class is responsible for the route built in the program.
 *
 * @note Methods of this class may only be called from the UI thread, unless the method
 * documentation states otherwise.
 */
class RoutingSession
  : public traffic::TrafficObserver
  , public traffic::TrafficCache
{
  friend struct UnitClass_AsyncGuiThreadTestWithRoutingSession_TestFollowRoutePercentTest;

public:
  RoutingSession();

  void Init(PointCheckCallback const & pointCheckCallback);

  void SetRouter(std::unique_ptr<IRouter> && router, std::unique_ptr<AbsentRegionsFinder> && finder);

  /// @param[in] checkpoints in mercator
  /// @param[in] timeoutSec timeout in seconds, if zero then there is no timeout
  void BuildRoute(Checkpoints const & checkpoints, uint32_t timeoutSec);
  void RebuildRoute(m2::PointD const & startPoint, ReadyCallback const & readyCallback,
                    NeedMoreMapsCallback const & needMoreMapsCallback, RemoveRouteCallback const & removeRouteCallback,
                    uint32_t timeoutSec, SessionState routeRebuildingState, bool adjustToPrevRoute);

  /// \brief Inserts |point| into the checkpoints before the checkpoint |pointIdx| ahead of the user
  /// (GetCheckpoints().GetPassedIdx() < |pointIdx| < number of checkpoints) and rebuilds the route from the
  /// current position, the same way as a reroute after leaving the route: the follow mode, voice guidance
  /// and passed checkpoints are kept. The new checkpoints replace the current ones only when their route
  /// is ready. A reroute started before then also uses the new checkpoints. If the rebuild that builds
  /// them fails, whichever rebuild it is, they are dropped, the current route and checkpoints stay as
  /// they were, and the callback of SetPendingCheckpointsFailedCallback() is called.
  /// \returns false, changing nothing, if |pointIdx| is not ahead of the user or the route is finished.
  bool InsertCheckpointAndRebuild(size_t pointIdx, m2::PointD const & point, ReadyCallback const & readyCallback,
                                  NeedMoreMapsCallback const & needMoreMapsCallback,
                                  RemoveRouteCallback const & removeRouteCallback);
  /// \brief Removes the intermediate checkpoint |pointIdx| ahead of the user and rebuilds the route like
  /// InsertCheckpointAndRebuild(). Reaching the finish drops the changed checkpoints and the build.
  bool RemoveCheckpointAndRebuild(size_t pointIdx, ReadyCallback const & readyCallback,
                                  NeedMoreMapsCallback const & needMoreMapsCallback,
                                  RemoveRouteCallback const & removeRouteCallback);
  /// \returns true if checkpoints changed by InsertCheckpointAndRebuild() or RemoveCheckpointAndRebuild()
  /// wait for their route.
  bool HasPendingCheckpoints() const;
  /// \brief Drops the checkpoints changed by InsertCheckpointAndRebuild() or RemoveCheckpointAndRebuild()
  /// that wait for their route, and goes on along the current route.
  void DiscardPendingCheckpoints();
  /// \brief Sets the callback called when a rebuild fails while changed checkpoints wait for their route
  /// and they are dropped.
  void SetPendingCheckpointsFailedCallback(RemoveRouteCallback const & callback);
  Checkpoints const & GetCheckpoints() const;
  /// \returns the index in GetCheckpoints() before which a new stop at |point| goes, by distance along
  /// the current route (see PredictPositionAlongRoute()).
  size_t PredictStopPositionAlongRoute(m2::PointD const & point) const;

  m2::PointD GetStartPoint() const;
  m2::PointD GetEndPoint() const;

  /**
   * @brief Whether routing is currently active.
   *
   * A route is considered active if a destination has been entered and the route has ben built or
   * is currently being built or rebuilt, even if the user is not currently following it.
   *
   * @return True if active, false if not
   */
  bool IsActive() const;

  /**
   * @brief Whether the route is currently navigable.
   *
   * The route is considered navigable if it has been built and following mode is enabled, and the
   * user either has not yet started following the route, is currently following it or has reached
   * their destination but not yet closed the session. The route is no longer navigable if the user
   * leaves it.
   *
   * @return True if navigable, false if not.
   */
  bool IsNavigable() const;

  /**
   * @brief Whether a built route exists.
   *
   * A route is considered built if it is navigable (see `IsNavigable()`), but retains that state
   * even if the user leaves the route.
   *
   * @return True if built, false if not.
   */
  bool IsBuilt() const;

  /**
   * @brief Whether a route is currently being built or rebuilt.
   *
   * This is the case if a new route is in process of building, rebuilding, or if a route is being
   * rebuilt after the user has left the route.
   *
   * @return True if building or rebuilding, false otherwise.
   */
  bool IsBuilding() const;

  /**
   * @brief Whether the route is currently being built from scratch.
   *
   * This is the case if a new route is currently being built, but not if an already existing route
   * is being rebuilt.
   *
   * @return True if building, false otherwise (also if rebuilding).
   */
  bool IsBuildingOnly() const;

  /**
   * @brief Whether the route is currently being rebuilt.
   *
   * This is the case if an already existing route is being rebuilt, but not if a new route is
   * currently being built.
   *
   * @return True if rebuilding, false otherwise (also if building from scratch).
   */
  bool IsRebuildingOnly() const;

  /**
   * @brief Whether the route is finished.
   *
   * The route is considered finished if the destination point has been reached but the session has
   * not been closed.
   *
   * @return True if finished, false otherwise.
   */
  bool IsFinished() const;

  /**
   * @brief Whether a route has been built while following mode is disabled.
   *
   * @return True if a route has been built and following mode disabled, false otherwise.
   */
  bool IsNoFollowing() const;

  /**
   * @brief Whether the user is currently following a previously built route.
   *
   * This is the case if the route has been built, route following is enabled, the user has started
   * following the route and not left it.
   *
   * @return True if the user is following the route, false otherwise.
   */
  bool IsOnRoute() const;

  bool IsFollowing() const;
  void Reset();

  void SetState(SessionState state);

  /**
   * @brief Whether altitude information along the route is available.
   *
   * @return True if altitude information along `m_route` is available, false otherwise.
   */
  bool HasRouteAltitude() const;
  bool IsRouteId(uint64_t routeId) const;
  bool IsRouteValid() const;

  /// \brief copies distance from route beginning to ends of route segments in meters and
  /// route altitude information to |routeSegDistanceM| and |routeAltitudes|.
  /// \returns true if there is valid route information. If the route is not valid returns false.
  bool GetRouteAltitudesAndDistancesM(std::vector<double> & routeSegDistanceM,
                                      geometry::Altitudes & routeAltitudesM) const;

  /// \brief returns points of route junctions.
  /// \returns true if there is valid route information. If the route is not valid returns false.
  bool GetRouteJunctionPoints(std::vector<geometry::PointWithAltitude> & routeJunctionPoints) const;

  SessionState OnLocationPositionChanged(location::GpsInfo const & info);
  void GetRouteFollowingInfo(FollowingInfo & info) const;
  double GetDistanceToNextTurn() const;
  double GetCurrentSpeedLimit() const;

  bool MatchLocationToRoute(location::GpsInfo & location, location::RouteMatchingInfo & routeMatchingInfo);
  void MatchLocationToRoadGraph(location::GpsInfo & location);
  // Get traffic speed for the current route position.
  // Returns SpeedGroup::Unknown if any trouble happens: position doesn't match with route or something else.
  traffic::SpeedGroup MatchTraffic(location::RouteMatchingInfo const & routeMatchingInfo) const;

  void SetUserCurrentPosition(m2::PointD const & position);

  void PushPositionAccumulator(m2::PointD const & position);
  void ClearPositionAccumulator();

  void ActivateAdditionalFeatures() {}

  /// Disable following mode on GPS updates. Following mode is disabled only for the current route.
  /// If a route is rebuilt you must call DisableFollowMode again.
  /// Returns true if following was disabled, false if a route is not ready for the following yet.
  bool DisableFollowMode();

  /// Now indicates only that user pushed start button. Route follows by default.
  /// Returns true if following was enabled, false if a route is not ready for the following yet.
  bool EnableFollowMode();

  void SetRoutingSettings(RoutingSettings const & routingSettings);
  void SetRoutingCallbacks(ReadyCallback const & buildReadyCallback, ReadyCallback const & rebuildReadyCallback,
                           NeedMoreMapsCallback const & needMoreMapsCallback,
                           RemoveRouteCallback const & removeRouteCallback);
  void SetProgressCallback(ProgressCallback const & progressCallback);
  void SetCheckpointCallback(CheckpointCallback const & checkpointCallback);
  /// \brief Sets a callback which is called every time when RoutingSession::m_state is changed.
  void SetChangeSessionStateCallback(ChangeSessionStateCallback const & changeSessionStateCallback);
  /// \brief Adds a listener which is called every time when RoutingSession::m_state is changed, after the
  /// callback of SetChangeSessionStateCallback(), which it doesn't replace. Listeners can't be removed: they must
  /// live as long as the session.
  void AddChangeSessionStateListener(ChangeSessionStateCallback const & listener);
  void SetOnNewTurnCallback(OnNewTurn const & onNewTurn);

  // Whether to recalculate the route when the user strays
  void SetAutoReroute(bool autoReroute);
  bool AutoReroute();

  void SetSpeedCamShowCallback(SpeedCameraShowCallback && callback);
  void SetSpeedCamClearCallback(SpeedCameraClearCallback && callback);

  // Sound notifications for turn instructions.
  void GenerateNotifications(std::vector<std::string> & notifications, bool announceStreets);
  void EnableTurnNotifications(bool enable);
  void SetTurnNotificationsUnits(measurement_utils::Units const units);
  void SetTurnNotificationsLocale(std::string const & locale);
  bool AreTurnNotificationsEnabled() const;
  std::string GetTurnNotificationsLocale() const;
  void SetLocaleWithJsonForTesting(std::string const & json, std::string const & locale);

  void EmitCloseRoutingEvent() const;

  void RouteCall(RouteCallback const & callback) const;
  /// Calls |callback| with the followed route (the active alternative) if it is valid.
  /// \returns false if there is no valid route.
  bool FollowedRouteCall(std::function<void(Route const &)> const & callback) const;

  // RoutingObserver overrides:
  void OnTrafficInfoClear() override;
  /// \note. This method may be called from any thread because it touches class data on gui thread.
  /// Updates for several MWMs posted in a row are applied to the route once (see ScheduleTrafficChanged()).
  /// Ignored while traffic is disabled (see SetTrafficEnabled()).
  void OnTrafficInfoAdded(traffic::TrafficInfo && info) override;
  /// \note. This method may be called from any thread because it touches class data on gui thread.
  void OnTrafficInfoRemoved(MwmSet::MwmId const & mwmId) override;

  // TrafficCache overrides:
  /// \note. This method may be called from any thread because it touches only data
  /// protected by mutex in TrafficCache class.
  void CopyTraffic(traffic::AllMwmTrafficInfo & trafficColoring) const override;

  void AssignRouteForTesting(Route && route, RouterResultCode e);

  /// \brief Swap the currently active route to alternative |idx| inside m_lastResult.
  /// Used when the user taps an alternative ETA balloon. Returns false if the index is out of range,
  /// already active, or the router refuses the swap (it is calculating, or the result is stale).
  /// The follow state (m_route) is rebuilt from the newly-promoted RouteBase.
  bool SwapActiveAlternative(size_t idx);

  /**
   * @brief Sets the MWM ids which the router uses for segments.
   *
   * They are needed to look up the traffic of route segments when traffic data changes. Without them,
   * traffic updates neither refresh the ETA nor reroute around closures. Set once, before routing starts.
   */
  void SetNumMwmIds(std::shared_ptr<NumMwmIds> numMwmIds);

  /// \returns the number of route rebuilds caused by closures on the route since the session was created.
  uint32_t GetTrafficRerouteCountForTesting() const { return m_trafficRerouteCount; }
  uint32_t GetTrafficChangeCountForTesting() const { return m_trafficChangeCount; }
  int GetRoutingRebuildCountForTesting() const { return m_routingRebuildCount; }
  SessionState GetStateForTesting() const { return m_state; }
  /// A build which runs for longer is not restarted on a traffic update, 10 s by default.
  void SetMaxBuildAgeForTrafficRestartForTesting(std::chrono::steady_clock::duration age)
  {
    m_maxBuildAgeForTrafficRestart = age;
  }

  /**
   * @brief Sets whether live traffic is enabled. May be called from any thread.
   *
   * While disabled, traffic updates which were queued before traffic was disabled are dropped when they
   * reach the GUI thread, so a disabled traffic source can't change the route. Disabled by default.
   */
  void SetTrafficEnabled(bool enabled);

  bool IsSpeedCamLimitExceeded() const { return m_speedCameraManager.IsSpeedLimitExceeded(); }
  SpeedCameraManager & GetSpeedCamManager() { return m_speedCameraManager; }
  SpeedCameraManager const & GetSpeedCamManager() const { return m_speedCameraManager; }

  /// \name Faster route offers (Shortcut, #362).
  /// While the user follows a car route with live traffic, a traffic update may start a search for a faster route on
  /// a second router (see faster_route.hpp for the policy). A faster route found is offered through the callback;
  /// the driver accepts or declines it, or it times out and the current route stays.
  ///@{
  /// Sets the factory of the router which searches for faster routes, or nullptr for no searches (not a car route).
  /// Drops the router made by the previous factory.
  void SetFasterRouteRouterFactory(FasterRouteRouterFactory factory);
  void SetFasterRouteCallback(FasterRouteCallback callback);
  /// Switch to faster routes without asking. Off by default.
  void SetFasterRouteAutoAccept(bool autoAccept);
  bool GetFasterRouteAutoAccept() const { return m_fasterRouteAutoAccept; }
  /// Switches to the offered faster route: no "Recalculating", the trip progress and the stops stay.
  /// \returns false if |offerId| is not the offer pending, or it no longer applies (then it is withdrawn).
  bool AcceptFasterRoute(uint64_t offerId);
  /// Keeps the current route. \returns false if |offerId| is not the offer pending.
  bool DeclineFasterRoute(uint64_t offerId);
  /// Tells that a screen shows the offer |offerId| to the driver. Only then does leaving it unanswered count as a
  /// decline. \returns false if it is not the offer pending.
  bool MarkFasterRouteOfferShown(uint64_t offerId);
  /// The offer waiting for an answer, if any. Its m_timeout is the time left to answer.
  std::optional<FasterRouteOffer> GetFasterRouteOffer() const;
  /// Ends the pending offer if its time is up. Called on every location update and by a timer.
  void CheckFasterRouteOfferTimeout();
  /// Cancels the search in progress and drops the router of the searches with its caches (maps changed, low memory).
  /// The next search makes a new one.
  void DropFasterRouteRouter();

  /// The clock of the faster route policy (search interval, cool-downs, offer timeout).
  void SetFasterRouteClockForTesting(std::function<std::chrono::steady_clock::time_point()> clock)
  {
    m_fasterRouteClock = std::move(clock);
  }
  /// The timeout of a search, faster_route::kSearchTimeoutSec by default.
  void SetFasterRouteSearchTimeoutForTesting(uint32_t timeoutSec) { m_fasterRouteSearchTimeoutSec = timeoutSec; }
  uint32_t GetFasterRouteSearchCountForTesting() const { return m_fasterRouteSearchCount; }
  /// The number of searches which ended (with or without a route) and were evaluated or dropped.
  uint32_t GetFasterRouteResultCountForTesting() const { return m_fasterRouteResultCount; }
  bool IsFasterRouteSearchInFlightForTesting() const { return m_fasterRouteRequest.has_value(); }
  /// Whether the user follows the other route variant (SwapActiveAlternative()), which the router keeps building.
  bool FollowsOtherVariantForTesting() const { return m_followsOtherVariant; }
  ///@}

  /// Returns the current route plan, if available
  std::optional<routing::RoutePlan> GetRoutePlan(std::string const & locale) const;

  std::shared_ptr<Route> GetRouteForTests() const { return m_route; }
  void SetGuidesForTests(GuidesTracks guides) { m_router->SetGuidesTracks(std::move(guides)); }

  double GetCompletionPercent() const;
  std::vector<double> GetIntermediateStopsProgress() const;

  /**
   * @brief Retrieves the MWMs needed to build the route.
   *
   * Waits for the `RegionsRouter` thread to finish and returns the list of MWM names from it.
   *
   * @return the list of MWM names.
   */
  AbsentRegionsFinder::RegionsSetT GetAllRegions();

private:
  void AssignRoute(std::shared_ptr<RoutesResult> const & result, RouterResultCode e);
  /// RemoveRoute() removes m_route and resets route attributes (m_lastDistance, m_moveAwayCounter).
  void RemoveRoute();
  /**
   * @brief Applies a change of traffic data to the current route.
   *
   * Called on the GUI thread whenever traffic data is added, removed or cleared. This used to rebuild
   * (and silently replace) the route on every update. Instead:
   * - a route build in progress is restarted, since it copied the traffic data when it started;
   * - otherwise, the travel times of the rest of the route are recalculated in place (no rebuild);
   * - the route is rebuilt only if a segment ahead has become closed (`SpeedGroup::TempBlock`).
   */
  void OnTrafficChanged();

  /// Starts a route build; RebuildRoute() without counting a rebuild or resetting a pending traffic reroute.
  struct BuildRequest;
  void StartBuild(BuildRequest const & request);

  /// Posts one OnTrafficChanged() for any number of traffic updates posted before it runs. GUI thread only.
  void ScheduleTrafficChanged();

  /// Restarts the route build in progress with traffic, unless it runs for long already: then its route gets the
  /// current traffic when it is ready.
  void OnTrafficChangedDuringBuild();
  /// Restarts the route build in progress with the same parameters (from the current position if it started at the
  /// user's position), so it uses the current traffic.
  void RestartBuildOnTrafficUpdate();
  /// Called when the route build in progress is over, whatever the result.
  void OnBuildFinished();

  /// Rebuilds the route from the current position (from the start when not navigating) to avoid a closure.
  void RerouteAroundClosure();

  /// Handles a failed reroute around a closure. \returns false if no such reroute was in progress.
  bool OnTrafficRerouteFailed(RouterResultCode code);

  /// Parameters of the last call to RebuildRoute(), to restart a build in progress unchanged.
  struct BuildRequest
  {
    m2::PointD m_startPoint;
    ReadyCallback m_readyCallback;
    NeedMoreMapsCallback m_needMoreMapsCallback;
    RemoveRouteCallback m_removeRouteCallback;
    uint32_t m_timeoutSec = 0;
    SessionState m_state = SessionState::RouteBuilding;
    bool m_adjustToPrevRoute = false;
    /// Distance along the followed route to where the user is when the build starts: driven already, it is added
    /// to m_passedDistanceOnRouteMeters when the new route replaces the followed one.
    double m_passedDistanceM = 0.0;
    /// Whether the build starts at the user's position: a restart starts at the current one.
    bool m_fromUserPosition = false;
    /// When the build was started, before any restart.
    std::chrono::steady_clock::time_point m_firstStartTime;
  };
  /// \returns BuildRequest::m_passedDistanceM for a build which leaves the session in |routeRebuildingState|.
  double GetPassedDistanceForRebuild(SessionState routeRebuildingState) const;

  void PassCheckpoints();
  void OnPendingCheckpointsFailed(RouterResultCode code);
  /// Cancels the route build in progress and drops changed checkpoints when the finish is reached.
  void CancelBuildAtFinish();
  void RebuildRouteWithPendingCheckpoints(ReadyCallback const & readyCallback,
                                          NeedMoreMapsCallback const & needMoreMapsCallback,
                                          RemoveRouteCallback const & removeRouteCallback);
  /// \returns the index in |m_pendingCheckpoints| of the checkpoint |idx| of |m_checkpoints|, or of the
  /// checkpoint before it if it is removed.
  size_t ToPendingCheckpointIdx(size_t idx) const;

  // Faster route offers (#362).
  struct FasterRouteRequest;
  std::chrono::steady_clock::time_point FasterRouteNow() const;
  /// Whether the session is in a state where a faster route may be searched for and offered: following a car route
  /// with traffic, on the route, no stop edit or rebuild pending.
  bool CanOfferFasterRoute() const;
  /// Starts a search for a faster route if the policy allows it, or restarts the search in progress so that it uses
  /// the traffic which just changed. Called after a traffic update has been applied to the route.
  void MaybeSearchFasterRoute();
  void OnFasterRouteFound(uint64_t requestId, std::shared_ptr<RoutesResult> const & result, RouterResultCode code);
  /// Switches to the route of the pending offer. \returns false if the offer no longer applies.
  bool SwitchToFasterRoute(FasterRouteEvent event);
  /// Ends the pending offer with |event|.
  void EndFasterRouteOffer(FasterRouteEvent event);
  /// No offer of a route through the divergence point of the pending offer for a while.
  void HoldDeclinedFasterRoute();
  /// Cancels the search in progress and withdraws the pending offer: the route or the state changed.
  void CancelFasterRoute();
  /// \returns true if the pending offer still applies to the followed route.
  bool IsFasterRouteOfferValid() const;

private:
  std::unique_ptr<AsyncRouter> m_router;
  std::shared_ptr<Route> m_route;
  // Latest delivered RoutesResult. Kept alongside m_route so callbacks can pass the whole
  // result (including alternative routes) to higher layers.
  std::shared_ptr<RoutesResult> m_lastResult;
  // Id of the followed route (FollowingInfo::m_routeId, RoutePlan::m_routeId). Changes on every new
  // route and on every switch to another variant, so cached route steps are refreshed.
  uint64_t m_followedRouteIdCounter = 0;
  std::shared_ptr<NumMwmIds> m_numMwmIds;
  uint32_t m_trafficRerouteCount = 0;
  uint32_t m_trafficChangeCount = 0;
  std::atomic<bool> m_trafficEnabled = false;
  // Incremented whenever traffic is enabled or disabled: updates queued before that are dropped.
  std::atomic<uint64_t> m_trafficGeneration = 0;
  // GUI thread only:
  bool m_trafficChangeScheduled = false;
  std::optional<BuildRequest> m_lastBuildRequest;
  // Whether a route build is in progress: its callbacks have not been called yet.
  bool m_buildInFlight = false;
  // Traffic changed during a build which is not restarted (see OnTrafficChangedDuringBuild()).
  bool m_trafficChangedDuringBuild = false;
  std::chrono::steady_clock::duration m_maxBuildAgeForTrafficRestart = std::chrono::seconds(10);
  // Set while a reroute around a closure is being built: the state to return to if it fails.
  std::optional<SessionState> m_stateBeforeTrafficReroute;
  // Consecutive failed reroutes around closures, and the time before which no new one is started.
  uint32_t m_failedTrafficReroutes = 0;
  std::chrono::steady_clock::time_point m_nextTrafficRerouteTime;
  SessionState m_state;
  bool m_isFollowing;
  Checkpoints m_checkpoints;
  /// Checkpoints changed while following. They become |m_checkpoints| with their route. They differ from
  /// |m_checkpoints| by one point inserted or removed at |m_pendingEditIdx|.
  std::optional<Checkpoints> m_pendingCheckpoints;
  size_t m_pendingEditIdx = 0;
  // The state when the rebuild for the changed checkpoints started.
  SessionState m_stateBeforePendingRebuild = SessionState::OnRoute;
  bool m_pendingEditIsInsertion = true;
  RemoveRouteCallback m_pendingCheckpointsFailedCallback;

  EdgeProj m_proj;
  bool m_projectedToRoadGraph = false;

  /// Current position metrics to check for RouteNeedRebuild state.
  double m_lastDistance = 0.0;
  int m_moveAwayCounter = 0;
  int m_moveAwayCounterSinceLastAnnounce = 0;
  m2::PointD m_lastGoodPosition;
  bool m_autoReroute = true;

  m2::PointD m_userCurrentPosition;
  bool m_userCurrentPositionValid = false;

  // Sound turn notification parameters.
  turns::sound::NotificationManager m_turnNotificationsMgr;

  SpeedCameraManager m_speedCameraManager;
  RoutingSettings m_routingSettings;

  PositionAccumulator m_positionAccumulator;

  ReadyCallback m_buildReadyCallback;
  ReadyCallback m_rebuildReadyCallback;
  NeedMoreMapsCallback m_needMoreMapsCallback;
  RemoveRouteCallback m_removeRouteCallback;
  ProgressCallback m_progressCallback;
  CheckpointCallback m_checkpointCallback;
  ChangeSessionStateCallback m_changeSessionStateCallback;
  std::vector<ChangeSessionStateCallback> m_changeSessionStateListeners;
  OnNewTurn m_onNewTurn;

  // Statistics parameters
  // Passed distance on route including reroutes
  double m_passedDistanceOnRouteMeters = 0.0;
  // Rerouting count
  int m_routingRebuildCount = -1;         // -1 for the first rebuild called in BuildRoute().
  int m_routingRebuildAnnounceCount = 0;  // track TTS announcement state (ignore the first build)
  mutable double m_lastCompletionPercent = 0.0;

  // Faster route offers (#362). GUI thread only.
  struct FasterRouteRequest
  {
    uint64_t m_id = 0;
    /// The followed route, the user's segment on it and the distance driven along it when the search started.
    uint64_t m_routeId = 0;
    size_t m_fromSegIdx = 0;
    double m_passedDistanceM = 0.0;
    size_t m_passedCheckpointIdx = 0;
    /// m_trafficChangeCount when the search started: a later traffic change makes its result stale.
    uint32_t m_trafficChangeCount = 0;
    /// When the search started, before any restart.
    std::chrono::steady_clock::time_point m_startTime;
  };
  struct PendingFasterRoute
  {
    FasterRouteOffer m_offer;
    FasterRouteRequest m_request;
    std::shared_ptr<RoutesResult> m_result;
    std::chrono::steady_clock::time_point m_deadline;
    /// Where the faster route joins the current one again.
    m2::PointD m_rejoinPoint = m2::PointD::Zero();
    /// Whether a screen shows the offer (MarkFasterRouteOfferShown()).
    bool m_shown = false;
  };
  struct DeclinedFasterRoute
  {
    m2::PointD m_divergencePoint;
    m2::PointD m_rejoinPoint;
    std::chrono::steady_clock::time_point m_until;
  };
  FasterRouteRouterFactory m_fasterRouteRouterFactory;
  FasterRouteCallback m_fasterRouteCallback;
  bool m_fasterRouteAutoAccept = false;
  /// Made on the first search. Its router is made by |m_fasterRouteRouterFactory| when it is needed.
  std::unique_ptr<AsyncRouter> m_fasterRouteRouter;
  bool m_fasterRouteRouterIsSet = false;
  /// Whether the router of the searches builds the other variant.
  bool m_fasterRouteRouterIsOtherVariant = false;
  /// Whether the router of the followed route builds the other variant: SwapActiveAlternative() switched it, and
  /// neither BuildRoute() nor Reset() switched it back (IRouter::ClearState()).
  bool m_followsOtherVariant = false;
  /// After a switch to a faster route: the next route must not be adjusted to the last route the router built.
  bool m_noAdjustToPrevRoute = false;
  std::vector<DeclinedFasterRoute> m_declinedFasterRoutes;
  uint32_t m_fasterRouteSearchTimeoutSec = faster_route::kSearchTimeoutSec;
  std::optional<FasterRouteRequest> m_fasterRouteRequest;
  std::optional<PendingFasterRoute> m_fasterRouteOffer;
  uint64_t m_fasterRouteRequestCounter = 0;
  uint64_t m_fasterRouteOfferCounter = 0;
  std::chrono::steady_clock::time_point m_nextFasterRouteSearchTime;
  std::chrono::steady_clock::time_point m_noFasterRouteOfferBefore;
  std::function<std::chrono::steady_clock::time_point()> m_fasterRouteClock;
  uint32_t m_fasterRouteSearchCount = 0;
  uint32_t m_fasterRouteResultCount = 0;
  /// Tasks posted to the GUI thread check that the session still exists.
  std::shared_ptr<int> m_lifetime = std::make_shared<int>(0);

  DECLARE_THREAD_CHECKER(m_threadChecker);
};

void FormatDistance(double dist, std::string & value, std::string & suffix);

/// Sets the current subroute of every variant of |result|.
void SyncSubrouteIdxOfVariants(RoutesResult & result, size_t subrouteIdx);

std::string DebugPrint(SessionState state);
}  // namespace routing
