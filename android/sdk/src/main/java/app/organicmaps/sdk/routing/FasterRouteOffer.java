package app.organicmaps.sdk.routing;

import androidx.annotation.IntDef;
import androidx.annotation.Keep;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;

/**
 * An event of a faster route offer while navigating with live traffic (Shortcut, #362). The core searches for faster
 * routes, decides what to offer and times offers out; the UI shows a banner on {@link #EVENT_OFFERED} and hides it on
 * any other event.
 */
public final class FasterRouteOffer
{
  // The order of routing::FasterRouteEvent.
  public static final int EVENT_OFFERED = 0;
  public static final int EVENT_ACCEPTED = 1;
  public static final int EVENT_AUTO_ACCEPTED = 2;
  public static final int EVENT_DECLINED = 3;
  public static final int EVENT_TIMED_OUT = 4;
  public static final int EVENT_WITHDRAWN = 5;

  @Retention(RetentionPolicy.SOURCE)
  @IntDef({EVENT_OFFERED, EVENT_ACCEPTED, EVENT_AUTO_ACCEPTED, EVENT_DECLINED, EVENT_TIMED_OUT, EVENT_WITHDRAWN})
  public @interface Event
  {}

  @Event
  public final int event;
  /** Pass to {@link RoutingController#acceptFasterRoute} or {@link RoutingController#declineFasterRoute}. */
  public final long id;
  public final int savingSec;
  /** The remaining time on the faster route. */
  public final int timeToEndSec;
  /** How far ahead the faster route leaves the current one. */
  public final double distanceToDivergenceM;
  /** How long the offer waits for an answer. Then the current route stays. */
  public final int timeoutSec;

  // Also called from JNI.
  @Keep
  public FasterRouteOffer(@Event int event, long id, int savingSec, int timeToEndSec, double distanceToDivergenceM,
                          int timeoutSec)
  {
    this.event = event;
    this.id = id;
    this.savingSec = savingSec;
    this.timeToEndSec = timeToEndSec;
    this.distanceToDivergenceM = distanceToDivergenceM;
    this.timeoutSec = timeoutSec;
  }

  /** The saving rounded to whole minutes, at least 1. */
  public int getSavingMinutes()
  {
    return Math.max(1, Math.round(savingSec / 60.0f));
  }
}
