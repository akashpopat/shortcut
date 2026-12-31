package app.organicmaps.routing.alongroute;

import androidx.annotation.NonNull;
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
    // Shown greyed: services on the other carriageway.
    public final boolean greyed;

    Row(@NonNull AlongRouteResult result, @NonNull String title, @NonNull String details, boolean best, boolean greyed)
    {
      this.result = result;
      this.title = title;
      this.details = details;
      this.best = best;
      this.greyed = greyed;
    }
  }

  static final String SEPARATOR = " · ";

  private AlongRouteRows() {}

  /**
   * Picks at most |maxRows| results to show, by the core's score (detour against distance ahead), so that a quick stop
   * further on beats a long detour right ahead. If there are far-carriageway results, the best of them takes the last
   * row. Shown ordered by distance ahead, far-carriageway results last. Passed results are left out.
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
      if (r.getDistanceAheadM(userDistAlongM) < -PASSED_TOLERANCE_M)
        continue;
      (r.farCarriageway ? far : near).add(r);
    }
    // Stable sorts: the core's order stays among equal results.
    final Comparator<AlongRouteResult> byScore = (a, b) -> Double.compare(a.score, b.score);
    Collections.sort(near, byScore);
    Collections.sort(far, byScore);
    final int nearCount = Math.max(0, Math.min(near.size(), maxRows - Math.min(far.size(), 1)));
    final int farCount = Math.max(0, Math.min(far.size(), maxRows - nearCount));

    final Comparator<AlongRouteResult> byDistance = (a, b) -> Double.compare(a.distAlongM, b.distAlongM);
    final List<AlongRouteResult> shownNear = new ArrayList<>(near.subList(0, nearCount));
    final List<AlongRouteResult> shownFar = new ArrayList<>(far.subList(0, farCount));
    Collections.sort(shownNear, byDistance);
    Collections.sort(shownFar, byDistance);
    shownNear.addAll(shownFar);
    return shownNear;
  }

  /** Rounds a detour up to whole minutes, at least 1: stopping always costs a little. */
  static int detourMinutes(double detourS)
  {
    return (int) Math.max(1, Math.round(detourS / 60.0));
  }

  @NonNull
  public static Row toRow(@NonNull AlongRouteResult r, double userDistAlongM, @NonNull Strings strings)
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
    return new Row(r, title, details.toString(), r.best, r.farCarriageway);
  }

  @NonNull
  public static List<Row> toRows(@NonNull List<AlongRouteResult> results, double userDistAlongM,
                                 @NonNull Strings strings)
  {
    final List<Row> rows = new ArrayList<>();
    for (AlongRouteResult r : select(results, userDistAlongM, MAX_ROWS))
      rows.add(toRow(r, userDistAlongM, strings));
    return rows;
  }
}
