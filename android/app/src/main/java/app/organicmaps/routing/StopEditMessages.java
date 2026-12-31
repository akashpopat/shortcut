package app.organicmaps.routing;

import androidx.annotation.StringRes;
import app.organicmaps.R;
import app.organicmaps.sdk.routing.ResultCodes;

/**
 * Messages for a stop that couldn't be added or removed while navigating, see
 * {@link app.organicmaps.sdk.routing.RoutingController.Container#onStopEditFailed}.
 */
public final class StopEditMessages
{
  private StopEditMessages() {}

  @StringRes
  public static int getMessage(boolean isAdd, int resultCode)
  {
    if (resultCode == ResultCodes.CANCELLED)
      return R.string.navigation_stop_edit_busy;
    return isAdd ? R.string.navigation_add_stop_failed : R.string.navigation_remove_stop_failed;
  }
}
