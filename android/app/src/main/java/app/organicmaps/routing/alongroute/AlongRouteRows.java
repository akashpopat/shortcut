package app.organicmaps.routing.alongroute;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;
import app.organicmaps.sdk.search.AlongRouteResult;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

/**
 * Which results of a search along the route are shown, in which order, and the text of their rows. Plain Java, so
 * that it is tested on the JVM.
 */
public final class AlongRouteRows
{
  /** At most this many rows, so that the list is read at a glance while driving. */
  public static final int MAX_ROWS = 6;

  /** Results this far behind the user are passed. A little tolerance for the projection onto the route. */
  static final double PASSED_TOLERANCE_M = 50;

  public interface Strings
  {
    /** A distance with units, e.g. "42 km". */
    @NonNull
    String distance(double meters);
    /** E.g. "+3 min", or "~+3 min" for an estimate. */
    @NonNull
    String detour(int minutes, boolean estimate);
    /** E.g. "Open", "Closed" or "24/7", or an empty string if unknown. */
    @NonNull
    String openState(@AlongRouteResult.OpenState int openState);
    @NonNull
    String otherCarriageway();
  }

  public static final class Row
  {
    @NonNull
    public final AlongRouteResult result;
    @NonNull
    public final String title;
    // "42 km · +3 min · Open".
    @NonNull
    public final String details;
    public final boolean best;
    // Services on the other carriageway: greyed, and adding one asks first.
    public final boolean farSide;
    // Behind the user now: greyed and not tappable. It keeps its row, so that the rows don't move under a finger.
    public final boolean passed;

    Row(@NonNull AlongRouteResult result, @NonNull String title, @NonNull String details, boolean best, boolean farSide,
        boolean passed)
    {
      this.result = result;
      this.title = title;
      this.details = details;
      this.best = best;
      this.farSide = farSide;
      this.passed = passed;
    }

    public boolean isGreyed()
    {
      return farSide || passed;
    }
  }

  static final String SEPARATOR = " · ";

  /** When all the results are on the other carriageway, at most this many of them. */
  public static final int MAX_FAR_ONLY_ROWS = 3;

  private AlongRouteRows() {}

  /**
   * Picks at most |maxRows| results to show, by the core's score (detour against distance ahead), so that a quick stop
   * further on beats a long detour right ahead. If there are far-carriageway results, the best of them takes the last
   * row; if all the results are on the far carriageway, at most {@link #MAX_FAR_ONLY_ROWS} are shown. Ordered by
   * distance ahead, far-carriageway results last. Passed results are left out.
   * @param userDistAlongM the user's distance along the route now, or a negative value if unknown.
   */
  @NonNull
  public static List<AlongRouteResult> select(@NonNull List<AlongRouteResult> results, double userDistAlongM,
                                              int maxRows)
  {
    final List<AlongRouteResult> near = new ArrayList<>();
    final List<AlongRouteResult> far = new ArrayList<>();
    for (AlongRouteResult r : results)
    {
      if (isPassed(r, userDistAlongM))
        continue;
      (r.farCarriageway ? far : near).add(r);
    }
    // Stable sorts: the core's order stays among equal results.
    final Comparator<AlongRouteResult> byScore = (a, b) -> Double.compare(a.score, b.score);
    Collections.sort(near, byScore);
    Collections.sort(far, byScore);
    final int nearCount = Math.max(0, Math.min(near.size(), maxRows - Math.min(far.size(), 1)));
    final int farRows = nearCount == 0 ? Math.min(maxRows, MAX_FAR_ONLY_ROWS) : maxRows - nearCount;
    final int farCount = Math.max(0, Math.min(far.size(), farRows));

    final Comparator<AlongRouteResult> byDistance = (a, b) -> Double.compare(a.distAlongM, b.distAlongM);
    final List<AlongRouteResult> shownNear = new ArrayList<>(near.subList(0, nearCount));
    final List<AlongRouteResult> shownFar = new ArrayList<>(far.subList(0, farCount));
    Collections.sort(shownNear, byDistance);
    Collections.sort(shownFar, byDistance);
    shownNear.addAll(shownFar);
    return shownNear;
  }

  /**
   * The rows stay where they are while the list is shown: the routed detours of the same request replace the
   * estimates in place. Places the routing dropped (detour too long) go away; new places don't come in.
   */
  @NonNull
  public static List<AlongRouteResult> refine(@NonNull List<AlongRouteResult> shown,
                                              @NonNull List<AlongRouteResult> refined)
  {
    final List<AlongRouteResult> rows = new ArrayList<>();
    for (AlongRouteResult old : shown)
    {
      for (AlongRouteResult r : refined)
      {
        if (r.featureId.equals(old.featureId))
        {
          rows.add(r);
          break;
        }
      }
    }
    return rows;
  }

  /**
   * The best place among |shown| to badge: the lowest score that is reachable directly and not closed when the user
   * gets there. Null if none.
   */
  @Nullable
  public static AlongRouteResult pickBest(@NonNull List<AlongRouteResult> shown, double userDistAlongM)
  {
    AlongRouteResult best = null;
    for (AlongRouteResult r : shown)
    {
      if (r.farCarriageway || r.openState == AlongRouteResult.OPEN_STATE_CLOSED || isPassed(r, userDistAlongM))
        continue;
      if (best == null || r.score < best.score)
        best = r;
    }
    return best;
  }

  static boolean isPassed(@NonNull AlongRouteResult r, double userDistAlongM)
  {
    return r.getDistanceAheadM(userDistAlongM) < -PASSED_TOLERANCE_M;
  }

  /** Rounds a detour up to whole minutes, at least 1: stopping always costs a little. */
  static int detourMinutes(double detourS)
  {
    return (int) Math.max(1, Math.round(detourS / 60.0));
  }

  @NonNull
  public static Row toRow(@NonNull AlongRouteResult r, double userDistAlongM, @NonNull Strings strings, boolean best)
  {
    final StringBuilder details = new StringBuilder();
    details.append(strings.distance(Math.max(0, r.getDistanceAheadM(userDistAlongM))));
    details.append(SEPARATOR).append(strings.detour(detourMinutes(r.detourS), !r.detourRefined));
    final String open = strings.openState(r.openState);
    if (!open.isEmpty())
      details.append(SEPARATOR).append(open);
    if (r.farCarriageway)
      details.append(SEPARATOR).append(strings.otherCarriageway());
    final String title = r.title.isEmpty() ? r.typeName : r.title;
    return new Row(r, title, details.toString(), best, r.farCarriageway, isPassed(r, userDistAlongM));
  }

  /** The rows of the places |shown| (see {@link #select} and {@link #refine}), in the same order. */
  @NonNull
  public static List<Row> toRows(@NonNull List<AlongRouteResult> shown, double userDistAlongM, @NonNull Strings strings)
  {
    final AlongRouteResult best = pickBest(shown, userDistAlongM);
    final List<Row> rows = new ArrayList<>();
    for (AlongRouteResult r : shown)
      rows.add(toRow(r, userDistAlongM, strings, r == best));
    return rows;
  }

  /** True if |a| and |b| show the same places in the same rows: then only the text of the rows changes. */
  public static boolean sameRows(@NonNull List<Row> a, @NonNull List<Row> b)
  {
    if (a.size() != b.size())
      return false;
    for (int i = 0; i < a.size(); ++i)
      if (!a.get(i).result.featureId.equals(b.get(i).result.featureId))
        return false;
    return true;
  }

  /** At least the header and two rows: in compact height the header is just the tabs (about 80 dp), a row 72-80 dp. */
  static final int MIN_SHEET_HEIGHT_DP = 250;

  /**
   * The height of the results sheet: about half the screen, so that the map and the car arrow stay visible, but at
   * least {@link #MIN_SHEET_HEIGHT_DP} on a short screen (landscape, car mounts), and never more than the screen.
   */
  public static int maxSheetHeightPx(int screenHeightPx, float density)
  {
    final int min = Math.round(MIN_SHEET_HEIGHT_DP * density);
    return Math.min(screenHeightPx, Math.max(screenHeightPx / 2, min));
  }

  /** A stable id of the row of |r|, for RecyclerView. */
  public static long stableId(@NonNull AlongRouteResult r)
  {
    return ((long) r.featureId.hashCode() << 32) ^ (r.featureId.getMwmName().hashCode() & 0xffffffffL);
  }
}
