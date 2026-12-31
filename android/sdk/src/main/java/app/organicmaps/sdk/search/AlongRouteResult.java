package app.organicmaps.sdk.search;

import androidx.annotation.IntDef;
import androidx.annotation.Keep;
import androidx.annotation.NonNull;
import app.organicmaps.sdk.bookmarks.data.FeatureId;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;

/**
 * A result of {@link AlongRouteSearch}: a place ahead on the route, with its distance along the route and the extra
 * time to go there and back.
 */
// Used by JNI.
@Keep
@SuppressWarnings("unused")
public final class AlongRouteResult
{
  @Retention(RetentionPolicy.SOURCE)
  @IntDef({OPEN_STATE_UNKNOWN, OPEN_STATE_OPEN, OPEN_STATE_CLOSED, OPEN_STATE_24_7})
  public @interface OpenState
  {}

  // Must match the JNI side.
  public static final int OPEN_STATE_UNKNOWN = 0;
  // Open when the user gets there, by OSM opening_hours.
  public static final int OPEN_STATE_OPEN = 1;
  // Closed when the user gets there.
  public static final int OPEN_STATE_CLOSED = 2;
  public static final int OPEN_STATE_24_7 = 3;

  @NonNull
  public final FeatureId featureId;
  public final double lat;
  public final double lon;
  // The exact point, for adding the stop.
  public final double mercatorX;
  public final double mercatorY;
  // From the route start to the point of the route next to the place.
  public final double distAlongM;
  // From the user, along the route, when the search ran. See AlongRouteSearch#getDistanceAlongRoute() for now.
  public final double distAheadM;
  public final double timeAheadS;
  // Extra time to go there and back to the route: an estimate until detourRefined.
  public final double detourS;
  public final boolean detourRefined;
  // The core's ranking: detour plus a little for each second ahead. Lower is better.
  public final double score;
  // Motorway services on the other carriageway, reachable only by turning around.
  public final boolean farCarriageway;
  public final boolean motorwayServices;
  // The best trade-off between detour and distance ahead among the results.
  public final boolean best;
  // search::along_route::RouteCorridor::Side: 0 left, 1 right, 2 on the route.
  public final int side;
  // Classificator type.
  public final int featureType;
  // The name, else the brand, else the localized type.
  @NonNull
  public final String title;
  @NonNull
  public final String name;
  @NonNull
  public final String brand;
  // Localized type, e.g. "Gas Station".
  @NonNull
  public final String typeName;
  // OSM opening_hours, raw.
  @NonNull
  public final String openingHours;
  @OpenState
  public final int openState;
  // OSM charge sockets, e.g. "type2_combo|2|150;type2|4|22". Not shown yet (EV filters are phase 4).
  @NonNull
  public final String chargeSockets;

  public AlongRouteResult(@NonNull FeatureId featureId, double lat, double lon, double mercatorX, double mercatorY,
                          double distAlongM, double distAheadM, double timeAheadS, double detourS, double score,
                          boolean detourRefined, boolean farCarriageway, boolean motorwayServices, boolean best,
                          int side, int featureType, @NonNull String title, @NonNull String name, @NonNull String brand,
                          @NonNull String typeName, @NonNull String openingHours, @OpenState int openState,
                          @NonNull String chargeSockets)
  {
    this.featureId = featureId;
    this.lat = lat;
    this.lon = lon;
    this.mercatorX = mercatorX;
    this.mercatorY = mercatorY;
    this.distAlongM = distAlongM;
    this.distAheadM = distAheadM;
    this.timeAheadS = timeAheadS;
    this.detourS = detourS;
    this.detourRefined = detourRefined;
    this.score = score;
    this.farCarriageway = farCarriageway;
    this.motorwayServices = motorwayServices;
    this.best = best;
    this.side = side;
    this.featureType = featureType;
    this.title = title;
    this.name = name;
    this.brand = brand;
    this.typeName = typeName;
    this.openingHours = openingHours;
    this.openState = openState;
    this.chargeSockets = chargeSockets;
  }

  /**
   * @param userDistAlongM the user's distance along the route now, or a negative value if unknown.
   * @return the distance from the user along the route, keeping it current between searches.
   */
  public double getDistanceAheadM(double userDistAlongM)
  {
    if (userDistAlongM < 0)
      return distAheadM;
    return distAlongM - userDistAlongM;
  }
}
