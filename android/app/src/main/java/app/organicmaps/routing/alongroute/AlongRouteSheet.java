package app.organicmaps.routing.alongroute;

import android.app.Activity;
import android.app.Dialog;
import android.content.Context;
import android.content.DialogInterface;
import android.content.SharedPreferences;
import android.location.Location;
import android.os.Bundle;
import android.util.DisplayMetrics;
import android.view.LayoutInflater;
import android.view.View;
import android.view.ViewGroup;
import android.widget.FrameLayout;
import android.widget.TextView;
import androidx.annotation.NonNull;
import androidx.annotation.Nullable;
import androidx.annotation.StringRes;
import androidx.fragment.app.DialogFragment;
import androidx.fragment.app.FragmentManager;
import androidx.recyclerview.widget.LinearLayoutManager;
import androidx.recyclerview.widget.RecyclerView;
import app.organicmaps.MwmApplication;
import app.organicmaps.R;
import app.organicmaps.sdk.Framework;
import app.organicmaps.sdk.bookmarks.data.MapObject;
import app.organicmaps.sdk.location.LocationListener;
import app.organicmaps.sdk.routing.RoutingController;
import app.organicmaps.sdk.search.AlongRouteResult;
import app.organicmaps.sdk.search.AlongRouteSearch;
import app.organicmaps.sdk.util.StringUtils;
import app.organicmaps.sdk.util.concurrency.UiThread;
import app.organicmaps.util.UiUtils;
import com.google.android.material.bottomsheet.BottomSheetBehavior;
import com.google.android.material.bottomsheet.BottomSheetDialog;
import com.google.android.material.bottomsheet.BottomSheetDialogFragment;
import com.google.android.material.button.MaterialButtonToggleGroup;
import com.google.android.material.dialog.MaterialAlertDialogBuilder;
import java.util.ArrayList;
import java.util.List;

/**
 * Results of a search along the route while navigating by car (#359): at most 6 large rows, ordered by distance
 * ahead, the best one marked, services on the other carriageway greyed at the bottom. Tapping a row adds it as a stop
 * and navigation goes on; a long press opens the place page. No text input.
 */
public class AlongRouteSheet extends BottomSheetDialogFragment
{
  public static final String TAG = AlongRouteSheet.class.getName();

  private static final String ARG_GROUP = "group";
  private static final String PREF_TAB_PREFIX = "AlongRouteTab.";
  // Closes itself without input or new results, so it doesn't stay over the map while driving.
  private static final long AUTO_CLOSE_MILLIS = 20_000;
  private static final float DIM_AMOUNT = 0.2f;
  // Below this the screen is short (landscape phones, car mounts): the title row is hidden.
  private static final int COMPACT_HEIGHT_DP = 480;

  private AlongRouteGroup mGroup;
  private int mTab;
  private long mRequestId;
  // The places shown, in their rows, for request mShownRequestId. Location updates change only their text.
  @NonNull
  private List<AlongRouteResult> mShown = new ArrayList<>();
  private long mShownRequestId;
  // The far-carriageway row waiting for the confirmation.
  @Nullable
  private AlongRouteRows.Row mPendingFarSide;

  private TextView mTitle;
  private View mProgress;
  private View mMessageFrame;
  private TextView mMessage;
  private View mRetry;
  private final RowsAdapter mAdapter = new RowsAdapter();
  @Nullable
  private AlongRouteRows.Strings mStrings;

  // Checks isAdded(): a timer posted by a late callback must not dismiss a sheet that is already detached.
  private final Runnable mAutoClose = () ->
  {
    if (isAdded())
      dismissAllowingStateLoss();
  };

  private final LocationListener mLocationListener = new LocationListener() {
    @Override
    public void onLocationUpdated(@NonNull Location location)
    {
      if (!RoutingController.get().isVehicleNavigation())
      {
        dismissAllowingStateLoss();
        return;
      }
      // Keeps "km ahead" current without searching again.
      renderRows();
    }
  };

  // A reroute (traffic, leaving the route) or a stop edit: the results belong to the old route.
  private final RoutingController.RouteChangedListener mRouteChangedListener = this::search;

  public static void show(@NonNull FragmentManager fm, @NonNull AlongRouteGroup group)
  {
    if (fm.isStateSaved())
      return;
    final AlongRouteSheet old = (AlongRouteSheet) fm.findFragmentByTag(TAG);
    if (old != null)
      old.dismissAllowingStateLoss();
    final AlongRouteSheet sheet = new AlongRouteSheet();
    final Bundle args = new Bundle();
    args.putString(ARG_GROUP, group.name());
    sheet.setArguments(args);
    sheet.show(fm, TAG);
  }

  @Override
  public void onCreate(@Nullable Bundle savedInstanceState)
  {
    super.onCreate(savedInstanceState);
    mGroup = AlongRouteGroup.valueOf(requireArguments().getString(ARG_GROUP, AlongRouteGroup.FUEL.name()));
    mTab = Math.min(getPrefs().getInt(PREF_TAB_PREFIX + mGroup.name(), 0), mGroup.getTabCount() - 1);
  }

  @NonNull
  @Override
  public Dialog onCreateDialog(@Nullable Bundle savedInstanceState)
  {
    final BottomSheetDialog dialog = (BottomSheetDialog) super.onCreateDialog(savedInstanceState);
    dialog.setCanceledOnTouchOutside(true);
    dialog.setOnShowListener(d -> {
      final FrameLayout sheet = dialog.findViewById(com.google.android.material.R.id.design_bottom_sheet);
      if (sheet == null)
        return;
      final BottomSheetBehavior<FrameLayout> behavior = BottomSheetBehavior.from(sheet);
      // About half the screen, the rows scroll inside: the map and the car arrow stay visible above it. On a short
      // screen more, so that at least two rows show.
      behavior.setMaxHeight(getMaxSheetHeight(getResources().getDisplayMetrics()));
      behavior.setSkipCollapsed(true);
      behavior.setState(BottomSheetBehavior.STATE_EXPANDED);
    });
    return dialog;
  }

  static int getMaxSheetHeight(@NonNull DisplayMetrics metrics)
  {
    return AlongRouteRows.maxSheetHeightPx(metrics.heightPixels, metrics.density);
  }

  @Override
  public View onCreateView(@NonNull LayoutInflater inflater, @Nullable ViewGroup container,
                           @Nullable Bundle savedInstanceState)
  {
    final View v = inflater.inflate(R.layout.along_route_sheet, container, false);
    mTitle = v.findViewById(R.id.along_route_title);
    mProgress = v.findViewById(R.id.along_route_progress);
    mMessageFrame = v.findViewById(R.id.along_route_message_frame);
    mMessage = v.findViewById(R.id.along_route_message);
    mRetry = v.findViewById(R.id.along_route_retry);
    UiUtils.showIf(getResources().getConfiguration().screenHeightDp >= COMPACT_HEIGHT_DP,
                   v.findViewById(R.id.along_route_header));
    mRetry.setOnClickListener(btn -> {
      restartAutoClose();
      search();
    });
    v.findViewById(R.id.along_route_close).setOnClickListener(btn -> dismiss());

    final RecyclerView list = v.findViewById(R.id.along_route_list);
    list.setLayoutManager(new LinearLayoutManager(requireContext()));
    list.setAdapter(mAdapter);
    list.setItemAnimator(null);
    // Scrolling the rows is input: the sheet doesn't close under a finger.
    list.addOnScrollListener(new RecyclerView.OnScrollListener() {
      @Override
      public void onScrollStateChanged(@NonNull RecyclerView recyclerView, int newState)
      {
        if (newState != RecyclerView.SCROLL_STATE_IDLE)
          restartAutoClose();
      }
    });

    final MaterialButtonToggleGroup tabs = v.findViewById(R.id.along_route_tabs);
    if (mGroup.getTabCount() > 1)
    {
      UiUtils.show(tabs);
      final int[] tabIds = {R.id.along_route_tab_first, R.id.along_route_tab_second};
      for (int i = 0; i < tabIds.length; ++i)
        ((TextView) v.findViewById(tabIds[i])).setText(mGroup.getLabel(i));
      tabs.check(tabIds[mTab]);
      tabs.addOnButtonCheckedListener((group, checkedId, isChecked) -> {
        if (!isChecked)
          return;
        final int tab = checkedId == tabIds[0] ? 0 : 1;
        if (tab == mTab)
          return;
        mTab = tab;
        getPrefs().edit().putInt(PREF_TAB_PREFIX + mGroup.name(), mTab).apply();
        restartAutoClose();
        search();
      });
    }

    mStrings = new SheetStrings(requireContext());
    return v;
  }

  @Override
  public void onStart()
  {
    super.onStart();
    final Dialog dialog = getDialog();
    if (dialog != null && dialog.getWindow() != null)
      dialog.getWindow().setDimAmount(DIM_AMOUNT);
    MwmApplication.from(requireContext()).getLocationHelper().addListener(mLocationListener);
    RoutingController.get().addRouteChangedListener(mRouteChangedListener);
    search();
    restartAutoClose();
  }

  @Override
  public void onStop()
  {
    UiThread.cancelDelayedTasks(mAutoClose);
    RoutingController.get().removeRouteChangedListener(mRouteChangedListener);
    MwmApplication.from(requireContext()).getLocationHelper().removeListener(mLocationListener);
    AlongRouteSearch.get().cancel(mRequestId);
    mRequestId = 0;
    super.onStop();
    // Not shown again after a while in the background: the results would be stale. A rotation keeps the sheet, but not
    // the confirmation: the row it is about goes away with the new search.
    if (!requireActivity().isChangingConfigurations())
      dismissAllowingStateLoss();
    else if (getChildFragmentManager().findFragmentByTag(FarSideConfirmDialog.TAG) instanceof DialogFragment confirm)
      confirm.dismissAllowingStateLoss();
    // Dismissing the confirmation restarts the timer (onFarSideDialogClosed), so cancel it last.
    UiThread.cancelDelayedTasks(mAutoClose);
  }

  private void restartAutoClose()
  {
    UiThread.cancelDelayedTasks(mAutoClose);
    // Not while the far-side confirmation asks: new results or location updates mustn't close it.
    if (mPendingFarSide == null)
      UiThread.runLater(mAutoClose, AUTO_CLOSE_MILLIS);
  }

  @NonNull
  private SharedPreferences getPrefs()
  {
    return MwmApplication.prefs(requireContext());
  }

  private void search()
  {
    mTitle.setText(mGroup.getLabel(mTab));
    mShown = new ArrayList<>();
    mShownRequestId = 0;
    mAdapter.setRows(new ArrayList<>());
    mRequestId = AlongRouteSearch.get().search(mGroup.getCategory(mTab), this::onUpdate);
    if (mRequestId == 0)
    {
      UiUtils.hide(mProgress);
      showMessage(R.string.along_route_no_route, false);
      return;
    }
    UiUtils.show(mProgress);
    UiUtils.hide(mMessageFrame);
  }

  private void onUpdate(@NonNull AlongRouteSearch.Update update)
  {
    if (update.requestId != mRequestId || !isAdded())
      return;
    if (update.status == AlongRouteSearch.STATUS_ROUTE_CHANGED)
    {
      search();
      return;
    }
    // Estimated detours first, then the routed ones in the same rows.
    if (update.requestId == mShownRequestId)
      mShown = AlongRouteRows.refine(mShown, update.results);
    else
      mShown = AlongRouteRows.select(update.results, AlongRouteSearch.get().getDistanceAlongRoute(),
                                     AlongRouteRows.MAX_ROWS);
    mShownRequestId = update.requestId;
    UiUtils.showIf(update.refining, mProgress);
    renderRows();
    // New rows to read: the time without input starts again.
    restartAutoClose();
    if (update.refining)
      return;
    // Cancelled from outside, e.g. by another search: the rows so far stay, or a retry.
    if (update.status == AlongRouteSearch.STATUS_CANCELLED)
    {
      if (mAdapter.getItemCount() == 0)
        showMessage(R.string.along_route_cancelled, true);
    }
    else if (update.status == AlongRouteSearch.STATUS_TIMED_OUT)
      showMessage(R.string.along_route_timed_out, true);
    else if (mAdapter.getItemCount() == 0)
      showMessage(R.string.along_route_empty, true);
  }

  private void showMessage(@StringRes int message, boolean canRetry)
  {
    UiUtils.show(mMessageFrame);
    mMessage.setText(message);
    UiUtils.showIf(canRetry, mRetry);
  }

  private void renderRows()
  {
    if (mStrings == null)
      return;
    final double userDistAlongM = AlongRouteSearch.get().getDistanceAlongRoute();
    mAdapter.setRows(AlongRouteRows.toRows(mShown, userDistAlongM, mStrings));
  }

  private void onRowClick(@NonNull AlongRouteRows.Row row)
  {
    if (row.passed)
      return;
    restartAutoClose();
    if (row.farSide)
    {
      // Reaching it means turning around at the next junction. A child dialog: it goes away with the sheet, and the
      // sheet doesn't close itself while it asks.
      mPendingFarSide = row;
      UiThread.cancelDelayedTasks(mAutoClose);
      FarSideConfirmDialog.newInstance(AlongRouteRows.detourMinutes(row.result.detourS))
          .show(getChildFragmentManager(), FarSideConfirmDialog.TAG);
      return;
    }
    addStop(row);
  }

  void onFarSideConfirmed()
  {
    final AlongRouteRows.Row row = mPendingFarSide;
    mPendingFarSide = null;
    if (row != null)
      addStop(row);
  }

  void onFarSideDialogClosed()
  {
    mPendingFarSide = null;
    if (isAdded() && !isRemoving())
      restartAutoClose();
  }

  /** "Other side of the motorway: about +14 min. Add it anyway?" */
  public static class FarSideConfirmDialog extends DialogFragment
  {
    static final String TAG = FarSideConfirmDialog.class.getName();
    private static final String ARG_MINUTES = "minutes";

    @NonNull
    static FarSideConfirmDialog newInstance(int minutes)
    {
      final FarSideConfirmDialog dialog = new FarSideConfirmDialog();
      final Bundle args = new Bundle();
      args.putInt(ARG_MINUTES, minutes);
      dialog.setArguments(args);
      return dialog;
    }

    @NonNull
    @Override
    public Dialog onCreateDialog(@Nullable Bundle savedInstanceState)
    {
      return new MaterialAlertDialogBuilder(requireContext())
          .setMessage(getString(R.string.along_route_far_side_confirm, requireArguments().getInt(ARG_MINUTES)))
          .setPositiveButton(R.string.placepage_add_stop,
                             (dialog, which) -> {
                               if (getParentFragment() instanceof AlongRouteSheet sheet)
                                 sheet.onFarSideConfirmed();
                             })
          .setNegativeButton(R.string.cancel, null)
          .create();
    }

    @Override
    public void onDismiss(@NonNull DialogInterface dialog)
    {
      super.onDismiss(dialog);
      if (getParentFragment() instanceof AlongRouteSheet sheet)
        sheet.onFarSideDialogClosed();
    }
  }

  private void addStop(@NonNull AlongRouteRows.Row row)
  {
    if (!isAdded())
      return;
    final AlongRouteResult r = row.result;
    final RoutingController routing = RoutingController.get();
    final Activity activity = requireActivity();
    // Adding a place the route already goes to changes nothing: there is nothing to undo.
    final boolean alreadyStop = AlongRouteStopAdded.findStop(r.lat, r.lon) >= 0;
    final int failures = routing.getStopEditFailureCount();
    if (!AlongRouteSearch.get().addStop(r))
    {
      // Not following the route: add the stop as in route planning.
      dismissAllowingStateLoss();
      routing.addStop(MapObject.createMapObject(r.featureId, MapObject.POI, row.title, r.typeName, r.lat, r.lon));
      return;
    }
    // Another stop edit is still building: a toast says to try again, and the list stays.
    if (routing.getStopEditFailureCount() != failures)
      return;
    routing.onStopAddedWhileNavigating();
    dismissAllowingStateLoss();
    if (!alreadyStop)
      AlongRouteStopAdded.show(activity, row.title, r.lat, r.lon,
                               Math.max(0, r.getDistanceAheadM(AlongRouteSearch.get().getDistanceAlongRoute())));
  }

  private void onRowLongClick(@NonNull AlongRouteRows.Row row)
  {
    if (row.passed)
      return;
    dismissAllowingStateLoss();
    if (row.result.featureId.isRealId())
      Framework.nativeShowFeature(row.result.featureId);
  }

  private static final class SheetStrings implements AlongRouteRows.Strings
  {
    @NonNull
    private final Context mContext;

    SheetStrings(@NonNull Context context)
    {
      mContext = context;
    }

    @NonNull
    @Override
    public String distance(double meters)
    {
      return StringUtils.nativeFormatDistance(meters).toString(mContext);
    }

    @NonNull
    @Override
    public String detour(int minutes, boolean estimate)
    {
      return mContext.getString(estimate ? R.string.along_route_detour_estimate : R.string.along_route_detour, minutes);
    }

    @NonNull
    @Override
    public String openState(int openState)
    {
      switch (openState)
      {
      case AlongRouteResult.OPEN_STATE_OPEN: return mContext.getString(R.string.editor_time_open);
      case AlongRouteResult.OPEN_STATE_CLOSED: return mContext.getString(R.string.closed);
      case AlongRouteResult.OPEN_STATE_24_7: return mContext.getString(R.string.twentyfour_seven);
      default: return "";
      }
    }

    @NonNull
    @Override
    public String otherCarriageway()
    {
      return mContext.getString(R.string.along_route_other_carriageway);
    }
  }

  private static final Object PAYLOAD_TEXT = new Object();

  // Rows have stable ids, and the same rows get only their text updated (a payload), so the row views stay: a tap or a
  // long press in progress is not lost when a location update comes.
  private final class RowsAdapter extends RecyclerView.Adapter<RowHolder>
  {
    @NonNull
    private List<AlongRouteRows.Row> mRows = new ArrayList<>();

    RowsAdapter()
    {
      setHasStableIds(true);
    }

    @SuppressWarnings("NotifyDataSetChanged")
    void setRows(@NonNull List<AlongRouteRows.Row> rows)
    {
      final boolean sameRows = AlongRouteRows.sameRows(mRows, rows);
      mRows = rows;
      if (sameRows)
        notifyItemRangeChanged(0, rows.size(), PAYLOAD_TEXT);
      else
        notifyDataSetChanged();
    }

    @Override
    public long getItemId(int position)
    {
      return AlongRouteRows.stableId(mRows.get(position).result);
    }

    @NonNull
    @Override
    public RowHolder onCreateViewHolder(@NonNull ViewGroup parent, int viewType)
    {
      return new RowHolder(LayoutInflater.from(parent.getContext()).inflate(R.layout.along_route_item, parent, false));
    }

    @Override
    public void onBindViewHolder(@NonNull RowHolder holder, int position)
    {
      holder.bind(mRows.get(position));
    }

    @Override
    public void onBindViewHolder(@NonNull RowHolder holder, int position, @NonNull List<Object> payloads)
    {
      if (payloads.isEmpty())
        holder.bind(mRows.get(position));
      else
        holder.updateText(mRows.get(position));
    }

    @Override
    public int getItemCount()
    {
      return mRows.size();
    }
  }

  private final class RowHolder extends RecyclerView.ViewHolder
  {
    private static final float GREYED_ALPHA = 0.5f;

    private final TextView mTitle;
    private final TextView mDetails;
    private final View mBest;
    @Nullable
    private AlongRouteRows.Row mRow;

    RowHolder(@NonNull View itemView)
    {
      super(itemView);
      mTitle = itemView.findViewById(R.id.along_route_item_title);
      mDetails = itemView.findViewById(R.id.along_route_item_details);
      mBest = itemView.findViewById(R.id.along_route_item_best);
      itemView.setOnClickListener(v -> {
        if (mRow != null)
          onRowClick(mRow);
      });
      itemView.setOnLongClickListener(v -> {
        if (mRow == null)
          return false;
        onRowLongClick(mRow);
        return true;
      });
    }

    void bind(@NonNull AlongRouteRows.Row row)
    {
      mTitle.setText(row.title);
      updateText(row);
    }

    // The same place: only what changes as the user drives.
    void updateText(@NonNull AlongRouteRows.Row row)
    {
      mRow = row;
      mDetails.setText(row.details);
      UiUtils.showIf(row.best, mBest);
      itemView.setAlpha(row.isGreyed() ? GREYED_ALPHA : 1f);
      itemView.setEnabled(!row.passed);
      itemView.setContentDescription(itemView.getContext().getString(R.string.placepage_add_stop) + ": " + row.title
                                     + ", " + row.details);
    }
  }
}
