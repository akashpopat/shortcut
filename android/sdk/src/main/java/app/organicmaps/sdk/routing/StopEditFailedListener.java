package app.organicmaps.sdk.routing;

import androidx.annotation.Keep;

/**
 * A stop added or removed while navigating couldn't be: the route and the stops stay as they were.
 */
public interface StopEditFailedListener
{
  /**
   * @param resultCode {@link ResultCodes#CANCELLED} if another stop change was still being applied (try again),
   *                   {@link ResultCodes#NEED_MORE_MAPS} if maps are missing.
   */
  // Called from JNI.
  @Keep
  @SuppressWarnings("unused")
  void onStopEditFailed(boolean isAdd, int resultCode);
}
