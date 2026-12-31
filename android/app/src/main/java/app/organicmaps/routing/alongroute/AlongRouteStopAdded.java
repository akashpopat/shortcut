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
import app.organicmaps.sdk.util.concurrency.UiThread;
import com.google.android.material.snackbar.Snackbar;
import java.util.Locale;

/**
 * "Stop added: Aral · Undo" after a stop is added from the search along the route, and the same line spoken by the
 * voice instructions.
 */
final class AlongRouteStopAdded
{
  // Same point: both come from the same Mercator point.
  private static final double EPS_DEG = 1e-6;
  // The stop mark appears when the new route is ready. Undo waits for it this long.
  private static final long UNDO_RETRY_MILLIS = 500;
  private static final int UNDO_MAX_RETRIES = 30;

  private AlongRouteStopAdded() {}

  static void show(@NonNull Activity activity, @NonNull String title, double lat, double lon)
  {
    final View root = activity.findViewById(android.R.id.content);
    final String message = activity.getString(R.string.along_route_stop_added, title);
    Snackbar.make(root, message, Snackbar.LENGTH_LONG)
        .setAction(R.string.along_route_undo, v -> undo(lat, lon, 0))
        .show();
    speak(activity, title);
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

  private static void speak(@NonNull Context context, @NonNull String title)
  {
    if (!TtsPlayer.isEnabled() || !TtsPlayer.isReady())
      return;
    final Locale voice = TtsPlayer.INSTANCE.getVoiceLocale();
    if (voice == null)
      return;
    final String text = getString(context, voice, title);
    // Not in the language of the voice yet: say nothing rather than English with a foreign voice.
    if (!Locale.ENGLISH.getLanguage().equals(voice.getLanguage())
        && text.equals(getString(context, Locale.ENGLISH, title)))
      return;
    TtsPlayer.INSTANCE.speak(text);
  }

  @NonNull
  private static String getString(@NonNull Context context, @Nullable Locale locale, @NonNull String title)
  {
    final Configuration config = new Configuration(context.getResources().getConfiguration());
    config.setLocale(locale);
    return context.createConfigurationContext(config).getString(R.string.along_route_stop_added, title);
  }
}
