package app.organicmaps.routing.alongroute;

import android.app.Activity;
import android.content.Context;
import android.content.res.Configuration;
import android.view.View;
import androidx.annotation.NonNull;
import androidx.annotation.Nullable;
import app.organicmaps.R;
import app.organicmaps.sdk.Framework;
import app.organicmaps.sdk.routing.RouteMarkData;
import app.organicmaps.sdk.routing.RouteMarkType;
import app.organicmaps.sdk.routing.RoutingController;
import app.organicmaps.sdk.sound.TtsPlayer;
import app.organicmaps.sdk.util.StringUtils;
import app.organicmaps.sdk.util.concurrency.UiThread;
import com.google.android.material.snackbar.Snackbar;
import java.util.Locale;

/**
 * "Adding stop: Aral, in 42 km · Undo" after a stop is added from the search along the route, and the same line spoken
 * by the voice instructions. "Adding": the route is still being rebuilt, and a failure toast may follow.
 */
final class AlongRouteStopAdded
{
  // Same point: both come from the same Mercator point.
  private static final double EPS_DEG = 1e-6;
  // The stop mark appears when the new route is ready. Undo waits for it this long.
  private static final long UNDO_RETRY_MILLIS = 500;
  private static final int UNDO_MAX_RETRIES = 30;
  // Long enough to read it and reach Undo while driving (Snackbar.LENGTH_LONG is 2.75 s).
  static final int UNDO_DURATION_MILLIS = 7000;

  private AlongRouteStopAdded() {}

  static void show(@NonNull Activity activity, @NonNull String title, double lat, double lon, double distAheadM)
  {
    final View root = activity.findViewById(android.R.id.content);
    final String distance = StringUtils.nativeFormatDistance(distAheadM).toString(activity);
    final String message = activity.getString(R.string.along_route_adding_stop, title, distance);
    Snackbar.make(root, message, UNDO_DURATION_MILLIS)
        .setAction(R.string.along_route_undo, v -> undo(lat, lon, 0))
        .show();
    speak(activity, title, distance);
  }

  /** @return the intermediate index of the stop at the point, or -1. */
  static int findStop(double lat, double lon)
  {
    final RouteMarkData[] points = Framework.nativeGetRoutePoints();
    for (RouteMarkData p : points)
    {
      if (p.mPointType == RouteMarkType.Intermediate && Math.abs(p.mLat - lat) < EPS_DEG
          && Math.abs(p.mLon - lon) < EPS_DEG)
        return p.mIntermediateIndex;
    }
    return -1;
  }

  private static void undo(double lat, double lon, int attempt)
  {
    final RoutingController routing = RoutingController.get();
    if (!routing.isNavigating())
      return;
    final int index = findStop(lat, lon);
    if (index >= 0)
    {
      routing.removeStopWhileNavigating(index);
      return;
    }
    if (attempt < UNDO_MAX_RETRIES)
      UiThread.runLater(() -> undo(lat, lon, attempt + 1), UNDO_RETRY_MILLIS);
  }

  private static void speak(@NonNull Context context, @NonNull String title, @NonNull String distance)
  {
    if (!TtsPlayer.isEnabled() || !TtsPlayer.isReady())
      return;
    final Locale voice = TtsPlayer.INSTANCE.getVoiceLocale();
    if (voice == null)
      return;
    final String text = getString(context, voice, title, distance);
    // Not in the language of the voice yet: say nothing rather than English with a foreign voice.
    if (!Locale.ENGLISH.getLanguage().equals(voice.getLanguage())
        && text.equals(getString(context, Locale.ENGLISH, title, distance)))
      return;
    TtsPlayer.INSTANCE.speak(text);
  }

  @NonNull
  private static String getString(@NonNull Context context, @Nullable Locale locale, @NonNull String title,
                                  @NonNull String distance)
  {
    final Configuration config = new Configuration(context.getResources().getConfiguration());
    config.setLocale(locale);
    return context.createConfigurationContext(config).getString(R.string.along_route_adding_stop, title, distance);
  }
}
