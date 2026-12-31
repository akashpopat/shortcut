package app.organicmaps.sdk.routing;

import android.text.TextUtils;
import androidx.annotation.IntRange;
import androidx.annotation.MainThread;
import androidx.annotation.NonNull;
import androidx.annotation.Nullable;
import androidx.annotation.VisibleForTesting;
import androidx.core.util.Pair;
import app.organicmaps.sdk.Framework;
import app.organicmaps.sdk.Router;
import app.organicmaps.sdk.bookmarks.data.FeatureId;
import app.organicmaps.sdk.bookmarks.data.MapObject;
import app.organicmaps.sdk.location.LocationHelper;
import app.organicmaps.sdk.util.Utils;
import app.organicmaps.sdk.util.concurrency.UiThread;
import app.organicmaps.sdk.util.log.Logger;
import app.organicmaps.sdk.widget.placepage.CoordinatesFormat;
import java.util.List;
import java.util.concurrent.CopyOnWriteArrayList;

@androidx.annotation.UiThread
public class RoutingController
{
  private static final String TAG = RoutingController.class.getSimpleName();

  // dist > POSITIVE_INFINITY is false for every finite distance
  private static final double NO_JUNCTION_INTERPOLATION = Double.POSITIVE_INFINITY;

  private enum State
  {
    NONE,
    PREPARE,
    NAVIGATION
  }

  public enum BuildState
  {
    NONE,
    BUILDING,
    BUILT,
    ERROR
  }

  public interface Container
  {
    default void showRoutePlan(boolean show, @Nullable Runnable completionListener) {}
    default void showNavigation(boolean show) {}
    default void updateMenu() {}
    default void onNavigationCancelled() {}
    default void onNavigationStarted() {}
    default void onPlanningCancelled() {}
    default void onPlanningStarted() {}
    default void onAddedStop() {}
    default void onRemovedStop() {}
    /**
     * A stop added or removed while navigating couldn't be: the route and the stops stay as they were.
     * @param resultCode {@link ResultCodes#CANCELLED} if another stop change was still being applied.
     */
    default void onStopEditFailed(boolean isAdd, int resultCode) {}
    /**
     * Shortcut (#362): a faster route is offered while navigating ({@link FasterRouteOffer#EVENT_OFFERED}), or the
     * offer ended (any other event). Answer with {@link #acceptFasterRoute} or {@link #declineFasterRoute}.
     */
    default void onFasterRoute(@NonNull FasterRouteOffer offer) {}
    default void onResetToPlanningState() {}
    default void onBuiltRoute() {}
    default void onDrivingOptionsWarning() {}

    default void onCommonBuildError(int lastResultCode, @NonNull String[] lastMissingMaps) {}
    default void onDrivingOptionsBuildError() {}

    /**
     * @param progress progress to be displayed.
     * */
    default void updateBuildProgress(@IntRange(from = 0, to = 100) int progress, Router router) {}
    default void refreshNavigationController() {}
    default void onStartRouteBuilding() {}
    default void onTurnPreviewChanged(boolean isPreviewing, int segmentIndex) {}
  }

  /**
   * Changes the stops of the route being followed without leaving navigation: the core puts an added stop
   * among the stops ahead by distance along the route and reroutes from the current position.
   */
  @VisibleForTesting
  interface NavigationStops {
    /**
     * @return False if the route can't be changed while navigating now.
     */
    boolean add(@NonNull MapObject point);

    /**
     * @return False if the route can't be changed while navigating now.
     */
    boolean remove(@NonNull RoutePointInfo point);
  }

  private static final NavigationStops NATIVE_NAVIGATION_STOPS = new NavigationStops() {
    @Override
    public boolean add(@NonNull MapObject point)
    {
      Pair<String, String> description = getDescriptionForPoint(point);
      return Framework.nativeAddStopWhileNavigating(description.first /* title */, description.second /* subtitle */,
                                                    point.getLat(), point.getLon());
    }

    @Override
    public boolean remove(@NonNull RoutePointInfo point)
    {
      return Framework.nativeRemoveStopWhileNavigating(point.mMarkType, point.mIntermediateIndex);
    }
  };

  private static final RoutingController sInstance = new RoutingController(NATIVE_NAVIGATION_STOPS);

  @NonNull
  private final NavigationStops mNavigationStops;

  @Nullable
  private Container mContainer;

  private BuildState mBuildState = BuildState.NONE;
  private State mState = State.NONE;
  private boolean mIsPreviewingTurn;
  private int mPreviewedTurnSegmentIndex = -1;
  @Nullable
  private RouteMarkType mWaitingPoiPickType = null;
  private int mLastBuildProgress;
  // Stop edits while navigating that failed or were refused because another one was building.
  private int mStopEditFailureCount;
  private Router mLastRouterType;

  private boolean mHasContainerSavedState;
  private boolean mContainsCachedResult;
  private int mLastResultCode;
  private String[] mLastMissingMaps;
  @Nullable
  private RoutingInfo mCachedRoutingInfo;
  @Nullable
  private RoutePlan mCachedRoutePlan;
  @Nullable
  private TransitRouteInfo mCachedTransitRouteInfo;

  @NonNull
  private volatile RouteGeometry mRouteGeometry = RouteGeometry.EMPTY;

  @NonNull
  private final List<RouteChangedListener> mRouteChangedListeners = new CopyOnWriteArrayList<>();

  private int mInvalidRoutePointsTransactionId;
  private int mRemovingIntermediatePointsTransactionId;

  @SuppressWarnings("FieldCanBeLocal")
  private final RoutingListener mRoutingListener = new RoutingListener() {
    @MainThread
    @Override
    public void onRoutingEvent(final int resultCode, @Nullable final String[] missingMaps)
    {
      Logger.d(TAG, "onRoutingEvent(resultCode: " + resultCode + ")");
      mLastResultCode = resultCode;
      mLastMissingMaps = missingMaps;
      mContainsCachedResult = true;

      // Refresh navigation controller to update intermediate stops
      // of progress bar in navigation panel.
      if (mContainer != null)
        mContainer.refreshNavigationController();

      if (mLastResultCode == ResultCodes.NO_ERROR || resultCode == ResultCodes.NEED_MORE_MAPS)
      {
        onBuiltRoute();
      }
      else if (mLastResultCode == ResultCodes.HAS_WARNINGS)
      {
        onBuiltRoute();
        if (mContainer != null)
          mContainer.onDrivingOptionsWarning();
      }

      processRoutingEvent();
    }

    @MainThread
    @Override
    public void onTurnPreviewChanged(boolean isPreviewing, int segmentIndex)
    {
      UiThread.run(() -> {
        mIsPreviewingTurn = isPreviewing;
        mPreviewedTurnSegmentIndex = segmentIndex;
        if (mContainer != null)
          mContainer.onTurnPreviewChanged(mIsPreviewingTurn, mPreviewedTurnSegmentIndex);
      });
    }
  };

  private void onBuiltRoute()
  {
    updateCachedRoutingInfo(Framework.nativeGetRouteFollowingInfo());
    if (mLastRouterType == Router.Transit)
      mCachedTransitRouteInfo = Framework.nativeGetTransitRouteInfo();
    updateRouteGeometry();
    setBuildState(BuildState.BUILT);
    mLastBuildProgress = 100;
    if (mContainer != null)
      mContainer.onBuiltRoute();
  }

  private void updateRouteGeometry()
  {
    mRouteGeometry = RouteGeometry.from(mRouteGeometry.mRevision + 1,
                                        Framework.nativeGetRouteJunctionPoints(NO_JUNCTION_INTERPOLATION),
                                        Framework.nativeGetRoutePoints());
    notifyRouteChanged();
  }

  private void notifyRouteChanged()
  {
    for (final RouteChangedListener listener : mRouteChangedListeners)
      listener.onRouteChanged();
  }

  @NonNull
  public RouteGeometry getRouteGeometry()
  {
    return mRouteGeometry;
  }

  public void addRouteChangedListener(@NonNull RouteChangedListener listener)
  {
    mRouteChangedListeners.add(listener);
  }

  public void removeRouteChangedListener(@NonNull RouteChangedListener listener)
  {
    mRouteChangedListeners.remove(listener);
  }

  public interface RouteChangedListener
  {
    void onRouteChanged();
  }

  private final RoutingProgressListener mRoutingProgressListener = progress ->
  {
    mLastBuildProgress = (int) progress;
    updateProgress();
  };

  private final RoutingLoadPointsListener mRoutingLoadPointsListener = success ->
  {
    // Shortcut: a restored route keeps the order of the stops the user chose (#349).
    if (success)
      prepareKeepingStopOrder(getStartPoint(), getEndPoint());
  };

  @VisibleForTesting
  RoutingController(@NonNull NavigationStops navigationStops)
  {
    mNavigationStops = navigationStops;
  }

  public static RoutingController get()
  {
    return sInstance;
  }

  @VisibleForTesting
  void setNavigatingForTesting()
  {
    setState(State.NAVIGATION);
  }

  private void processRoutingEvent()
  {
    if (!mContainsCachedResult || mContainer == null || mHasContainerSavedState)
      return;

    mContainsCachedResult = false;

    if (isDrivingOptionsBuildError())
      mContainer.onDrivingOptionsWarning();

    if (mLastResultCode == ResultCodes.NO_ERROR || mLastResultCode == ResultCodes.HAS_WARNINGS)
    {
      updatePlan();
      return;
    }

    if (mLastResultCode == ResultCodes.CANCELLED)
    {
      setBuildState(BuildState.NONE);
      updatePlan();
      return;
    }

    if (mLastResultCode != ResultCodes.NEED_MORE_MAPS)
    {
      setBuildState(BuildState.ERROR);
      mLastBuildProgress = 0;
      updateProgress();
    }

    if (isDrivingOptionsBuildError())
      mContainer.onDrivingOptionsBuildError();
    else
      mContainer.onCommonBuildError(mLastResultCode, mLastMissingMaps);
  }

  private boolean isDrivingOptionsBuildError()
  {
    return mLastResultCode != ResultCodes.NEED_MORE_MAPS && !isRulerRouterType() && RoutingOptions.hasAnyOptions(mLastRouterType);
  }

  private void setState(State newState)
  {
    Logger.d(TAG, "[S] State: " + mState + " -> " + newState + ", BuildState: " + mBuildState);
    mState = newState;

    if (mContainer != null)
      mContainer.updateMenu();
  }

  private void setBuildState(BuildState newState)
  {
    Logger.d(TAG, "[B] State: " + mState + ", BuildState: " + mBuildState + " -> " + newState);
    mBuildState = newState;

    final MapObject startPoint = getStartPoint();
    if (mBuildState == BuildState.BUILT && (startPoint == null || !startPoint.isMyPosition()))
      Framework.nativeDisableFollowing();

    if (mContainer != null)
      mContainer.updateMenu();
  }

  private void updateProgress()
  {
    if (mContainer != null)
      mContainer.updateBuildProgress(mLastBuildProgress, mLastRouterType);
  }

  private void showRoutePlan()
  {
    showRoutePlan(null, null);
  }

  private void showRoutePlan(final @Nullable MapObject startPoint, final @Nullable MapObject endPoint)
  {
    if (mContainer != null)
    {
      mContainer.showRoutePlan(true, () -> {
        if (startPoint == null || endPoint == null)
          updatePlan();
        else
          build();
      });
    }
  }

  public void attach(@NonNull Container container)
  {
    mContainer = container;
    mContainer.onTurnPreviewChanged(mIsPreviewingTurn, mPreviewedTurnSegmentIndex);
  }

  public boolean isPreviewingTurn()
  {
    return mIsPreviewingTurn;
  }

  public void initialize(@NonNull LocationHelper locationHelper)
  {
    mLastRouterType = Router.getLastUsed();
    mInvalidRoutePointsTransactionId = Framework.nativeInvalidRoutePointsTransactionId();
    mRemovingIntermediatePointsTransactionId = mInvalidRoutePointsTransactionId;

    Framework.nativeSetRoutingListener(mRoutingListener);
    Framework.nativeSetRouteProgressListener(mRoutingProgressListener);
    Framework.nativeSetRoutingRecommendationListener(recommendation -> UiThread.run(() -> {
      // Shortcut: the saved stops keep the order the user chose (#349).
      if (recommendation == RouteRecommendationType.RebuildAfterPointsLoading)
        setStartPoint(locationHelper.getMyPosition(), false /* reorderIntermediatePoints */);
    }));
    Framework.nativeSetRoutingLoadPointsListener(mRoutingLoadPointsListener);
    Framework.nativeSetStopEditFailedListener((isAdd, resultCode) -> UiThread.run(() -> {
      ++mStopEditFailureCount;
      if (mContainer != null)
        mContainer.onStopEditFailed(isAdd, resultCode);
    }));
    Framework.nativeSetFasterRouteListener(
        (event, offerId, savingSec, timeToEndSec, distanceToDivergenceM, timeoutSec) -> UiThread.run(() -> {
          final FasterRouteOffer offer =
              new FasterRouteOffer(event, offerId, savingSec, timeToEndSec, distanceToDivergenceM, timeoutSec);
          // Also without a screen (app in the background): e.g. to tell the driver about a switch made automatically.
          if (mFasterRouteAnnouncer != null)
            mFasterRouteAnnouncer.announce(offer);
          if (mContainer != null)
            mContainer.onFasterRoute(offer);
        }));
  }

  /**
   * Told about every event of a faster route offer, whether or not a screen is attached (#362).
   */
  public interface FasterRouteAnnouncer
  {
    void announce(@NonNull FasterRouteOffer offer);
  }

  @Nullable
  private FasterRouteAnnouncer mFasterRouteAnnouncer;

  @MainThread
  public void setFasterRouteAnnouncer(@Nullable FasterRouteAnnouncer announcer)
  {
    mFasterRouteAnnouncer = announcer;
  }

  /**
   * The faster route offer waiting for an answer, e.g. to show it again after the screen was re-created, or null.
   * Its {@link FasterRouteOffer#timeoutSec} is the time left.
   */
  @MainThread
  @Nullable
  public FasterRouteOffer getFasterRouteOffer()
  {
    return Framework.nativeGetFasterRouteOffer();
  }

  /**
   * Tells the core that a screen shows the offer {@code offerId}: only then does leaving it unanswered count as a
   * decline.
   */
  @MainThread
  public void markFasterRouteOfferShown(long offerId)
  {
    Framework.nativeMarkFasterRouteOfferShown(offerId);
  }

  /**
   * Switches to the faster route of the offer {@code offerId}. @return False if it is no longer pending.
   */
  @MainThread
  public boolean acceptFasterRoute(long offerId)
  {
    return Framework.nativeAcceptFasterRoute(offerId);
  }

  /**
   * Keeps the current route instead of the offer {@code offerId}. @return False if it is no longer pending.
   */
  @MainThread
  public boolean declineFasterRoute(long offerId)
  {
    return Framework.nativeDeclineFasterRoute(offerId);
  }

  public void detach()
  {
    mContainer = null;
  }

  @MainThread
  public void restore()
  {
    mHasContainerSavedState = false;
    if (isPlanning())
      showRoutePlan();

    if (mContainer != null)
    {
      mContainer.showNavigation(isNavigating());
      mContainer.updateMenu();
    }
    processRoutingEvent();
  }

  public void onSaveState()
  {
    mHasContainerSavedState = true;
  }

  private void build()
  {
    Framework.nativeRemoveRoute();
    mCachedRoutingInfo = null;
    mCachedRoutePlan = null;

    Logger.d(TAG, "build");
    mLastBuildProgress = 0;

    setBuildState(BuildState.BUILDING);
    if (mContainer != null)
      mContainer.onStartRouteBuilding();

    updatePlan();

    Framework.nativeBuildRoute();
  }

  public void restoreRoute()
  {
    Framework.nativeLoadRoutePoints();
  }

  public boolean hasSavedRoute()
  {
    return Framework.nativeHasSavedRoutePoints();
  }

  public void saveRoute()
  {
    if (isNavigating() || (isPlanning() && isBuilt()))
      Framework.nativeSaveRoutePoints();
  }

  public void deleteSavedRoute()
  {
    Framework.nativeDeleteSavedRoutePoints();
  }

  public void rebuildLastRoute()
  {
    setState(State.NONE);
    setBuildState(BuildState.NONE);
    // The same route with other options (or another router): the stops keep their order.
    prepareKeepingStopOrder(getStartPoint(), getEndPoint());
  }

  public void prepare(@Nullable MapObject startPoint, @Nullable MapObject endPoint)
  {
    Logger.d(TAG, "prepare (" + (endPoint == null ? "route)" : "p2p)"));
    initLastRouteType(startPoint, endPoint);
    prepare(startPoint, endPoint, mLastRouterType);
  }

  /**
   * Like {@link #prepare(MapObject, MapObject)} for the start and finish of the current route points, but the
   * intermediate stops keep their order instead of being sorted by distance from the start.
   */
  private void prepareKeepingStopOrder(@Nullable MapObject startPoint, @Nullable MapObject endPoint)
  {
    Logger.d(TAG, "prepareKeepingStopOrder");
    initLastRouteType(startPoint, endPoint);
    prepare(startPoint, endPoint, mLastRouterType, false /* reorderIntermediatePoints */);
  }

  private void initLastRouteType(@Nullable MapObject startPoint, @Nullable MapObject endPoint)
  {
    if (startPoint != null && endPoint != null)
      mLastRouterType = Router.getBest(startPoint.getLat(), startPoint.getLon(), endPoint.getLat(), endPoint.getLon());
  }

  public void prepare(final @Nullable MapObject startPoint, final @Nullable MapObject endPoint, Router routerType)
  {
    prepare(startPoint, endPoint, routerType, true /* reorderIntermediatePoints */);
  }

  private void prepare(final @Nullable MapObject startPoint, final @Nullable MapObject endPoint, Router routerType,
                       boolean reorderIntermediatePoints)
  {
    cancel();
    mCachedRoutingInfo = null;
    mCachedRoutePlan = null;
    setState(State.PREPARE);

    mLastRouterType = routerType;
    Router.set(mLastRouterType);

    if (startPoint != null || endPoint != null)
      setPointsInternal(startPoint, endPoint, reorderIntermediatePoints);

    startPlanning(startPoint, endPoint);
  }

  public void start()
  {
    Logger.d(TAG, "start");

    // This saving is needed just for situation when the user starts navigation
    // and then app crashes. So, the previous route will be restored on the next app launch.
    saveRoute();

    setState(State.NAVIGATION);

    cancelPlanning(false);
    startNavigation();

    Framework.nativeFollowRoute();
    updateCachedRoutingInfo(Framework.nativeGetRouteFollowingInfo());
  }

  public void addStop(@NonNull MapObject mapObject)
  {
    // Keep navigating: the stop goes in by distance along the route and the route is rebuilt like a reroute.
    if (isNavigating() && mNavigationStops.add(mapObject))
    {
      if (mContainer != null)
      {
        // A routing event refreshes the panel when the route is rebuilt, but an edit that changes nothing (the
        // route already goes there, or another edit is building) has none.
        mContainer.refreshNavigationController();
        mContainer.onAddedStop();
      }
      return;
    }

    addRoutePoint(RouteMarkType.Intermediate, mapObject);
    build();
    if (mContainer != null)
      mContainer.onAddedStop();
    resetToPlanningStateIfNavigating();
  }

  /**
   * A stop was added while navigating by search along the route: refreshes the panel as {@link #addStop} does.
   */
  public void onStopAddedWhileNavigating()
  {
    if (mContainer == null)
      return;
    mContainer.refreshNavigationController();
    mContainer.onAddedStop();
  }

  /**
   * The number of stop edits while navigating that failed so far. A failure the core reports while handling an edit
   * (another edit is still building) comes before the edit call returns, so comparing this before and after the call
   * tells whether the edit was refused.
   */
  public int getStopEditFailureCount()
  {
    return mStopEditFailureCount;
  }

  /**
   * Removes the intermediate stop |intermediateIndex| without leaving navigation, e.g. to undo adding it.
   * @return false if not navigating or the route can't be changed while navigating now.
   */
  public boolean removeStopWhileNavigating(int intermediateIndex)
  {
    if (!isNavigating()
        || !mNavigationStops.remove(new RoutePointInfo(RouteMarkType.Intermediate.ordinal(), intermediateIndex)))
      return false;
    if (mContainer != null)
    {
      mContainer.refreshNavigationController();
      mContainer.onRemovedStop();
    }
    return true;
  }

  public void removeStop(@NonNull MapObject mapObject)
  {
    RoutePointInfo info = mapObject.getRoutePointInfo();
    if (info == null)
      throw new AssertionError("A stop point must have the route point info!");

    if (isNavigating() && mNavigationStops.remove(info))
    {
      if (mContainer != null)
      {
        // A passed stop is removed without rebuilding the route, so no routing event refreshes the stops of the
        // progress bar in the navigation panel.
        mContainer.refreshNavigationController();
        mContainer.onRemovedStop();
      }
      return;
    }

    applyRemovingIntermediatePointsTransaction();
    Framework.nativeRemoveRoutePoint(info.mMarkType, info.mIntermediateIndex);
    build();
    if (mContainer != null)
      mContainer.onRemovedStop();
    resetToPlanningStateIfNavigating();
  }

  public void launchPlanning()
  {
    build();
    setState(State.PREPARE);
    startPlanning();
    if (mContainer != null)
      mContainer.updateMenu();
    if (mContainer != null)
      mContainer.onResetToPlanningState();
  }

  /**
   * @return False if not navigating, true otherwise
   */
  public boolean resetToPlanningStateIfNavigating()
  {
    if (isNavigating())
    {
      build();
      setState(State.PREPARE);
      cancelNavigation(false);
      startPlanning();
      if (mContainer != null)
        mContainer.updateMenu();
      if (mContainer != null)
        mContainer.onResetToPlanningState();
      return true;
    }
    return false;
  }

  @NonNull
  private MapObject toMapObject(@NonNull RouteMarkData point)
  {
    return MapObject.createMapObject(FeatureId.EMPTY, point.mIsMyPosition ? MapObject.MY_POSITION : MapObject.POI,
                                     point.mTitle == null ? "" : point.mTitle,
                                     point.mSubtitle == null ? "" : point.mSubtitle, point.mLat, point.mLon);
  }

  public boolean isStopPointAllowed()
  {
    return Framework.nativeCouldAddIntermediatePoint();
  }

  public boolean isRoutePoint(@NonNull MapObject mapObject)
  {
    return mapObject.getRoutePointInfo() != null;
  }

  private void updatePlan()
  {
    updateProgress();
  }

  private void cancelInternal()
  {
    Logger.d(TAG, "cancelInternal");

    mWaitingPoiPickType = null;

    setBuildState(BuildState.NONE);
    setState(State.NONE);

    applyRemovingIntermediatePointsTransaction();
    Framework.nativeDeleteSavedRoutePoints();
    Framework.nativeCloseRouting();
    mCachedRoutingInfo = null;
    mCachedRoutePlan = null;

    mRouteGeometry = RouteGeometry.empty(mRouteGeometry.mRevision + 1);
    notifyRouteChanged();
  }

  public boolean cancel()
  {
    if (isPlanning())
    {
      Logger.d(TAG, "cancel: planning");

      cancelInternal();
      cancelPlanning(true);
      return true;
    }

    if (isNavigating())
    {
      Logger.d(TAG, "cancel: navigating");

      cancelInternal();
      cancelNavigation(true);
      if (mContainer != null)
      {
        mContainer.updateMenu();
      }
      return true;
    }

    Logger.d(TAG, "cancel: none");
    return false;
  }

  private void startPlanning()
  {
    if (mContainer != null)
    {
      showRoutePlan();
    }
  }

  private void startPlanning(final @Nullable MapObject startPoint, final @Nullable MapObject endPoint)
  {
    if (mContainer != null)
    {
      showRoutePlan(startPoint, endPoint);
      mContainer.onPlanningStarted();
    }
  }

  private void cancelPlanning(boolean fireEvent)
  {
    if (mContainer != null)
    {
      mContainer.showRoutePlan(false, null);
      if (fireEvent)
        mContainer.onPlanningCancelled();
    }
  }

  private void startNavigation()
  {
    if (mContainer != null)
    {
      mContainer.showNavigation(true);
      mContainer.onNavigationStarted();
    }
  }

  private void cancelNavigation(boolean fireEvent)
  {
    if (mContainer != null)
    {
      mContainer.showNavigation(false);
      if (fireEvent)
        mContainer.onNavigationCancelled();
    }
  }

  public boolean isPlanning()
  {
    return mState == State.PREPARE;
  }

  public boolean isTransitType()
  {
    return mLastRouterType == Router.Transit;
  }

  public boolean isVehicleRouterType()
  {
    return mLastRouterType == Router.Vehicle;
  }

  public boolean isRulerRouterType()
  {
    return mLastRouterType == Router.Ruler;
  }

  public boolean isNavigating()
  {
    return mState == State.NAVIGATION;
  }

  public boolean isVehicleNavigation()
  {
    return isNavigating() && isVehicleRouterType();
  }

  public boolean isBuilding()
  {
    return mState == State.PREPARE && mBuildState == BuildState.BUILDING;
  }

  public boolean isErrorEncountered()
  {
    return mBuildState == BuildState.ERROR;
  }

  public boolean isBuilt()
  {
    return mBuildState == BuildState.BUILT;
  }

  public void waitForPoiPick(@NonNull RouteMarkType pointType)
  {
    mWaitingPoiPickType = pointType;
  }

  public boolean isWaitingPoiPick()
  {
    return mWaitingPoiPickType != null;
  }

  public BuildState getBuildState()
  {
    return mBuildState;
  }

  @Nullable
  public MapObject getStartPoint()
  {
    return getStartOrEndPointByType(RouteMarkType.Start);
  }

  @Nullable
  public MapObject getEndPoint()
  {
    return getStartOrEndPointByType(RouteMarkType.Finish);
  }

  @Nullable
  private MapObject getStartOrEndPointByType(@NonNull RouteMarkType type)
  {
    RouteMarkData[] points = Framework.nativeGetRoutePoints();
    int size = points.length;

    if (size == 0)
      return null;

    if (size == 1)
    {
      RouteMarkData point = points[0];
      return point.mPointType == type ? toMapObject(point) : null;
    }

    if (type == RouteMarkType.Start)
      return toMapObject(points[0]);
    if (type == RouteMarkType.Finish)
      return toMapObject(points[size - 1]);

    return null;
  }

  @Nullable
  public RoutingInfo getCachedRoutingInfo()
  {
    return mCachedRoutingInfo;
  }

  /**
   * Returns the cached route plan only if it's valid.
   */
  @Nullable
  public RoutePlan getCachedRoutePlan()
  {
    if (mCachedRoutePlan == null || mCachedRoutingInfo == null
        || mCachedRoutePlan.routeId != mCachedRoutingInfo.routeId)
      return null;
    return mCachedRoutePlan;
  }

  @Nullable
  public TransitRouteInfo getCachedTransitInfo()
  {
    return mCachedTransitRouteInfo;
  }

  private void setPointsInternal(@Nullable MapObject startPoint, @Nullable MapObject endPoint)
  {
    setPointsInternal(startPoint, endPoint, true /* reorderIntermediatePoints */);
  }

  private void setPointsInternal(@Nullable MapObject startPoint, @Nullable MapObject endPoint,
                                 boolean reorderIntermediatePoints)
  {
    final boolean hasStart = startPoint != null;
    final boolean hasEnd = endPoint != null;
    final boolean hasOnePointAtLeast = hasStart || hasEnd;

    if (hasOnePointAtLeast)
      applyRemovingIntermediatePointsTransaction();

    if (hasStart)
      addRoutePoint(RouteMarkType.Start, startPoint, reorderIntermediatePoints);

    if (hasEnd)
      addRoutePoint(RouteMarkType.Finish, endPoint, reorderIntermediatePoints);

    if (hasOnePointAtLeast && mContainer != null)
      mContainer.updateMenu();
  }

  public void checkAndBuildRoute()
  {
    if (isWaitingPoiPick())
      showRoutePlan();

    if (getStartPoint() != null && getEndPoint() != null)
      build();
  }

  /**
   * Sets starting point.
   * <ul>
   *   <li>If {@code point} matches ending one and the starting point was set &mdash; swap points.
   *   <li>The same as the currently set starting point is skipped.
   * </ul>
   * Route starts to build if both points were set.
   *
   * @return {@code true} if the point was set.
   */
  @SuppressWarnings("Duplicates")
  public boolean setStartPoint(@Nullable MapObject point)
  {
    return setStartPoint(point, true /* reorderIntermediatePoints */);
  }

  private boolean setStartPoint(@Nullable MapObject point, boolean reorderIntermediatePoints)
  {
    Logger.d(TAG, "setStartPoint");
    MapObject startPoint = getStartPoint();
    MapObject endPoint = getEndPoint();
    boolean isSamePoint = MapObject.same(startPoint, point);
    if (point != null)
    {
      applyRemovingIntermediatePointsTransaction();
      addRoutePoint(RouteMarkType.Start, point, reorderIntermediatePoints);
      startPoint = getStartPoint();
    }

    if (isSamePoint)
    {
      Logger.d(TAG, "setStartPoint: skip the same starting point");
      return false;
    }

    if (point != null && point.sameAs(endPoint))
    {
      if (startPoint == null)
      {
        Logger.d(TAG, "setStartPoint: skip because starting point is empty");
        return false;
      }

      Logger.d(TAG, "setStartPoint: swap with end point");
      endPoint = startPoint;
    }

    startPoint = point;
    setPointsInternal(startPoint, endPoint, reorderIntermediatePoints);
    checkAndBuildRoute();
    return true;
  }

  /**
   * Sets ending point.
   * <ul>
   *   <li>If {@code point} is the same as starting point &mdash; swap points if ending point is set, skip otherwise.
   *   <li>Set starting point to MyPosition if it was not set before.
   * </ul>
   * Route starts to build if both points were set.
   *
   * @return {@code true} if the point was set.
   */
  @SuppressWarnings("Duplicates")
  public boolean setEndPoint(@Nullable MapObject point)
  {
    Logger.d(TAG, "setEndPoint");
    MapObject startPoint = getStartPoint();
    MapObject endPoint = getEndPoint();
    boolean isSamePoint = MapObject.same(endPoint, point);
    if (point != null)
    {
      applyRemovingIntermediatePointsTransaction();

      addRoutePoint(RouteMarkType.Finish, point);
      endPoint = getEndPoint();
    }

    if (isSamePoint)
      return false;

    if (point != null && point.sameAs(startPoint))
    {
      if (endPoint == null)
        return false;

      startPoint = endPoint;
    }

    endPoint = point;
    setPointsInternal(startPoint, endPoint);
    checkAndBuildRoute();
    return true;
  }

  private static void addRoutePoint(@NonNull RouteMarkType type, @NonNull MapObject point)
  {
    addRoutePoint(type, point, true /* reorderIntermediatePoints */);
  }

  private static void addRoutePoint(@NonNull RouteMarkType type, @NonNull MapObject point,
                                    boolean reorderIntermediatePoints)
  {
    Pair<String, String> description = getDescriptionForPoint(point);
    Framework.nativeAddRoutePoint(description.first /* title */, description.second /* subtitle */, type,
                                  0 /* intermediateIndex */, point.isMyPosition(), point.getLat(), point.getLon(),
                                  reorderIntermediatePoints);
  }

  @NonNull
  private static Pair<String, String> getDescriptionForPoint(@NonNull MapObject point)
  {
    String title, subtitle = "";
    if (!TextUtils.isEmpty(point.getTitle()))
    {
      title = point.getTitle();
      subtitle = point.getSubtitle();
    }
    else
    {
      if (!TextUtils.isEmpty(point.getSubtitle()))
      {
        title = point.getSubtitle();
      }
      else if (!TextUtils.isEmpty(point.getAddress()))
      {
        title = point.getAddress();
      }
      else
      {
        title = Framework.nativeFormatLatLon(point.getLat(), point.getLon(), point.getName(), CoordinatesFormat.LatLonDecimal.getId());
      }
    }
    return new Pair<>(title, subtitle);
  }

  public void swapPoints()
  {
    Logger.d(TAG, "swapPoints");

    MapObject startPoint = getStartPoint();
    MapObject endPoint = getEndPoint();
    MapObject point = startPoint;
    startPoint = endPoint;
    endPoint = point;

    setPointsInternal(startPoint, endPoint);
    checkAndBuildRoute();
    if (mContainer != null)
      mContainer.updateMenu();
  }

  public void setRouterType(Router router)
  {
    Logger.d(TAG, "setRouterType: " + mLastRouterType + " -> " + router);

    // Repeating tap on Taxi icon should trigger the route building always,
    // because it may be "No internet connection, try later" case
    if (router == mLastRouterType)
      return;

    mLastRouterType = router;
    Router.set(router);

    cancelRemovingIntermediatePointsTransaction();

    if (getStartPoint() != null && getEndPoint() != null)
      build();
  }

  public Router getLastRouterType()
  {
    return mLastRouterType;
  }

  private void cancelRemovingIntermediatePointsTransaction()
  {
    if (mRemovingIntermediatePointsTransactionId == mInvalidRoutePointsTransactionId)
      return;
    Framework.nativeCancelRoutePointsTransaction(mRemovingIntermediatePointsTransactionId);
    mRemovingIntermediatePointsTransactionId = mInvalidRoutePointsTransactionId;
  }

  private void applyRemovingIntermediatePointsTransaction()
  {
    // We have to apply removing intermediate points transaction each time
    // we add/remove route points in the taxi mode.
    if (mRemovingIntermediatePointsTransactionId == mInvalidRoutePointsTransactionId)
      return;
    Framework.nativeApplyRoutePointsTransaction(mRemovingIntermediatePointsTransactionId);
    mRemovingIntermediatePointsTransactionId = mInvalidRoutePointsTransactionId;
  }

  public void onPoiSelected(@Nullable MapObject point)
  {
    if (!isWaitingPoiPick())
      return;

    if (mWaitingPoiPickType != RouteMarkType.Start && mWaitingPoiPickType != RouteMarkType.Finish)
      throw new AssertionError("Only start and finish points can be added through search!");

    if (point != null)
    {
      if (mWaitingPoiPickType == RouteMarkType.Finish)
        setEndPoint(point);
      else
        setStartPoint(point);
    }

    if (mContainer != null)
    {
      mContainer.updateMenu();
      showRoutePlan();
    }

    mWaitingPoiPickType = null;
  }

  public void updateCachedRoutingInfo(@Nullable RoutingInfo info)
  {
    mCachedRoutingInfo = info;
    if (info == null || info.routeId == 0)
    {
      mCachedRoutePlan = null;
      return;
    }

    if (mCachedRoutePlan != null && mCachedRoutePlan.routeId == info.routeId)
      return;

    RoutePlan plan = Framework.nativeGetRoutePlan(Utils.getLanguageCode());
    mCachedRoutePlan = plan != null && plan.routeId == info.routeId ? plan : null;
  }
}
