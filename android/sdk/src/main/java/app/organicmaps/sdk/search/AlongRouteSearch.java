package app.organicmaps.sdk.search;

import androidx.annotation.IntDef;
import androidx.annotation.Keep;
import androidx.annotation.MainThread;
import androidx.annotation.NonNull;
import androidx.annotation.Nullable;
import androidx.annotation.VisibleForTesting;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Search along the followed car route (fuel, charging, rest areas, food, parking), and add a result as a stop without
 * leaving navigation. Shortcut, GitHub issue #359. Main thread only.
 *
 * <p>A search delivers a first update with estimated detours, then (if {@link Update#refining}) a final one with
 * routed detours. A newer search or {@link #cancel()} drops the listener of the previous one.
 */
@MainThread
public final class AlongRouteSearch
{
  /** What to look for. The order matches search::along_route::Category. */
  public enum Category
  {
    FUEL,
    EV_CHARGING,
    REST_AREA,
    TOILETS,
    FOOD,
    PARKING
  }

  @Retention(RetentionPolicy.SOURCE)
  @IntDef({STATUS_OK, STATUS_TIMED_OUT, STATUS_CANCELLED, STATUS_ROUTE_CHANGED})
  public @interface Status
  {}

  // The values of AlongRouteSearch::Status.
  public static final int STATUS_OK = 0;
  // The search ran out of time: the results are partial.
  public static final int STATUS_TIMED_OUT = 1;
  public static final int STATUS_CANCELLED = 2;
  // The route changed while searching: search again.
  public static final int STATUS_ROUTE_CHANGED = 3;

  public static final double DEFAULT_AHEAD_M = 150_000;
  public static final double DEFAULT_MAX_DETOUR_S = 15 * 60;
  public static final int DEFAULT_MAX_RESULTS = 20;

  public static final class Update
  {
    public final long requestId;
    public final long routeId;
    // The user's distance along the route the results were computed for.
    public final double fromDistM;
    @Status
    public final int status;
    // True if the routed detours come in another update.
    public final boolean refining;
    // Ordered by distance ahead, far-carriageway results last; one is the best.
    @NonNull
    public final List<AlongRouteResult> results;

    public Update(long requestId, long routeId, double fromDistM, @Status int status, boolean refining,
                  @NonNull List<AlongRouteResult> results)
    {
      this.requestId = requestId;
      this.routeId = routeId;
      this.fromDistM = fromDistM;
      this.status = status;
      this.refining = refining;
      this.results = Collections.unmodifiableList(results);
    }
  }

  public interface Listener
  {
    void onUpdate(@NonNull Update update);
  }

  /** The core, replaced in tests. */
  @VisibleForTesting
  interface Native {
    /** @return the request id, or 0 if there is no car route to search along. */
    long search(int category, double aheadM, double maxDetourS, int maxResults);
    void cancel();
    /** @return a negative value if not on the route. */
    double getDistanceAlongRoute();
    boolean addStop(double mercatorX, double mercatorY, @NonNull String name, @NonNull String brand, int type);
  }

  private static final Native NATIVE = new Native() {
    @Override
    public long search(int category, double aheadM, double maxDetourS, int maxResults)
    {
      return nativeSearch(category, aheadM, maxDetourS, maxResults);
    }

    @Override
    public void cancel()
    {
      nativeCancel();
    }

    @Override
    public double getDistanceAlongRoute()
    {
      return nativeGetDistanceAlongRoute();
    }

    @Override
    public boolean addStop(double mercatorX, double mercatorY, @NonNull String name, @NonNull String brand, int type)
    {
      return nativeAddStop(mercatorX, mercatorY, name, brand, type);
    }
  };

  @Nullable
  private static AlongRouteSearch sInstance;

  @NonNull
  private final Native mNative;
  // Listeners by request id. The core runs one request at a time, so there is at most one, but a late update of an
  // older request must never reach the listener of a newer one.
  @NonNull
  private final Map<Long, Listener> mListeners = new HashMap<>();

  @VisibleForTesting
  AlongRouteSearch(@NonNull Native nativeApi)
  {
    mNative = nativeApi;
  }

  @NonNull
  public static AlongRouteSearch get()
  {
    if (sInstance == null)
      sInstance = new AlongRouteSearch(NATIVE);
    return sInstance;
  }

  /**
   * Starts a search along the followed car route and cancels the previous one.
   * @return the request id, or 0 if there is no car route to search along (then the listener is never called).
   */
  public long search(@NonNull Category category, @NonNull Listener listener)
  {
    return search(category, DEFAULT_AHEAD_M, DEFAULT_MAX_DETOUR_S, DEFAULT_MAX_RESULTS, listener);
  }

  public long search(@NonNull Category category, double aheadM, double maxDetourS, int maxResults,
                     @NonNull Listener listener)
  {
    // The core cancels the previous request: its listener isn't called any more.
    mListeners.clear();
    final long requestId = mNative.search(category.ordinal(), aheadM, maxDetourS, maxResults);
    if (requestId != 0)
      mListeners.put(requestId, listener);
    return requestId;
  }

  /** Cancels the request in progress. Its listener isn't called any more. */
  public void cancel()
  {
    mListeners.clear();
    mNative.cancel();
  }

  /**
   * Cancels the request if it is still running, e.g. when the screen which started it goes away.
   */
  public void cancel(long requestId)
  {
    if (mListeners.containsKey(requestId))
      cancel();
  }

  /** @return the user's distance along the followed route now, or a negative value if not on the route. */
  public double getDistanceAlongRoute()
  {
    return mNative.getDistanceAlongRoute();
  }

  /**
   * Adds |result| as a stop without leaving navigation. The core inserts it among the stops by distance along the
   * route and rebuilds the route like a reroute. A failure to build the route is reported by
   * RoutingController.Container#onStopEditFailed().
   * @return false if the route can't be changed while following: then add the point as in route planning.
   */
  public boolean addStop(@NonNull AlongRouteResult result)
  {
    return mNative.addStop(result.mercatorX, result.mercatorY, result.name, result.brand, result.featureType);
  }

  @VisibleForTesting
  void deliver(@NonNull Update update)
  {
    // The final update ends the request.
    final Listener listener = update.refining ? mListeners.get(update.requestId) : mListeners.remove(update.requestId);
    if (listener != null)
      listener.onUpdate(update);
  }

  @VisibleForTesting
  int getListenerCount()
  {
    return mListeners.size();
  }

  // Called from JNI on the main thread.
  @Keep
  @SuppressWarnings("unused")
  private static void onNativeUpdate(long requestId, long routeId, double fromDistM, int status, boolean refining,
                                     @NonNull AlongRouteResult[] results)
  {
    get().deliver(new Update(requestId, routeId, fromDistM, status, refining, Arrays.asList(results)));
  }

  private static native long nativeSearch(int category, double aheadM, double maxDetourS, int maxResults);
  private static native void nativeCancel();
  private static native double nativeGetDistanceAlongRoute();
  private static native boolean nativeAddStop(double mercatorX, double mercatorY, @NonNull String name,
                                              @NonNull String brand, int type);
}
