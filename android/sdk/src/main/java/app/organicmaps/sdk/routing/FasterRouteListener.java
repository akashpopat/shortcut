package app.organicmaps.sdk.routing;

import androidx.annotation.Keep;

/**
 * Told about faster route offers while navigating (see {@link FasterRouteOffer}).
 */
public interface FasterRouteListener
{
  // Called from JNI on the main thread.
  @Keep
  @SuppressWarnings("unused")
  void onFasterRoute(int event, long offerId, int savingSec, int timeToEndSec, double distanceToDivergenceM,
                     int timeoutSec);
}
