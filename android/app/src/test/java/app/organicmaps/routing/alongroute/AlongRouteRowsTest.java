package app.organicmaps.routing.alongroute;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import androidx.annotation.NonNull;
import app.organicmaps.sdk.bookmarks.data.FeatureId;
import app.organicmaps.sdk.search.AlongRouteResult;
import java.util.ArrayList;
import java.util.List;
import org.junit.Test;

// Rows of the search along the route (#359).
public final class AlongRouteRowsTest
{
  private static final AlongRouteRows.Strings STRINGS = new AlongRouteRows.Strings() {
    @NonNull
    @Override
    public String distance(double meters)
    {
      return Math.round(meters / 1000) + " km";
    }

    @NonNull
    @Override
    public String detour(int minutes, boolean estimate)
    {
      return (estimate ? "~+" : "+") + minutes + " min";
    }

    @NonNull
    @Override
    public String openState(int openState)
    {
      switch (openState)
      {
      case AlongRouteResult.OPEN_STATE_OPEN: return "Open";
      case AlongRouteResult.OPEN_STATE_CLOSED: return "Closed";
      case AlongRouteResult.OPEN_STATE_24_7: return "24/7";
      default: return "";
      }
    }

    @NonNull
    @Override
    public String otherCarriageway()
    {
      return "other side";
    }
  };

  private static AlongRouteResult result(String title, double distAlongM, double detourS, boolean refined, boolean far,
                                         boolean best, int openState)
  {
    // As the core: the detour plus a tenth of the time ahead.
    final double score = detourS + 0.1 * distAlongM / 30;
    return new AlongRouteResult(FeatureId.EMPTY, 0, 0, 0, 0, distAlongM, distAlongM, distAlongM / 30, detourS, score,
                                refined, far, far, best, 1, 0, title, title, "", "Gas Station", "", openState, "");
  }

  private static AlongRouteResult scored(String title, double distAlongM, double score, boolean far)
  {
    return new AlongRouteResult(FeatureId.EMPTY, 0, 0, 0, 0, distAlongM, distAlongM, distAlongM / 30, 120, score, true,
                                far, far, false, 1, 0, title, title, "", "Gas Station", "",
                                AlongRouteResult.OPEN_STATE_UNKNOWN, "");
  }

  private static AlongRouteResult result(String title, double distAlongM)
  {
    return result(title, distAlongM, 120, true, false, false, AlongRouteResult.OPEN_STATE_UNKNOWN);
  }

  private static List<String> titles(List<AlongRouteResult> results)
  {
    final List<String> titles = new ArrayList<>();
    for (AlongRouteResult r : results)
      titles.add(r.title);
    return titles;
  }

  @Test
  public void farCarriagewayResultsGoLastInDistanceOrder()
  {
    final List<AlongRouteResult> results =
        List.of(result("FarNear", 5_000, 700, true, true, false, 0), result("B", 20_000), result("A", 10_000),
                result("FarFar", 30_000, 700, true, true, false, 0), result("C", 40_000));
    assertEquals(List.of("A", "B", "C", "FarNear", "FarFar"), titles(AlongRouteRows.select(results, 0, 6)));
  }

  @Test
  public void theBestRowsByScoreInDistanceOrderAndOneFarCarriagewayRow()
  {
    // A long detour right ahead (a town by the motorway) loses to quick stops further on.
    final List<AlongRouteResult> results = List.of(
        scored("TownAhead", 5_000, 500, false), scored("Services", 10_000, 150, false), scored("C", 12_000, 400, false),
        scored("D", 20_000, 200, false), scored("E", 25_000, 600, false), scored("F", 30_000, 250, false),
        scored("G", 40_000, 300, false), scored("Far1", 15_000, 900, true), scored("Far2", 35_000, 950, true));
    assertEquals(List.of("Services", "C", "D", "F", "G", "Far1"),
                 titles(AlongRouteRows.select(results, 0, AlongRouteRows.MAX_ROWS)));
  }

  @Test
  public void noFarCarriagewayRowWithoutSuchResults()
  {
    final List<AlongRouteResult> results = new ArrayList<>();
    for (int i = 1; i <= 8; ++i)
      results.add(scored("N" + i, i * 10_000, 1000 - i * 100, false));
    // The best scores are the furthest ones here.
    assertEquals(List.of("N3", "N4", "N5", "N6", "N7", "N8"),
                 titles(AlongRouteRows.select(results, 0, AlongRouteRows.MAX_ROWS)));
  }

  @Test
  public void passedResultsAreLeftOut()
  {
    final List<AlongRouteResult> results =
        List.of(result("Passed", 10_000), result("Here", 12_000), result("Ahead", 30_000));
    // The user is 12 km along the route, 30 m past "Here".
    assertEquals(List.of("Here", "Ahead"), titles(AlongRouteRows.select(results, 12_030, 6)));
    // Unknown position: the distances of the search.
    assertEquals(3, AlongRouteRows.select(results, -1, 6).size());
  }

  @Test
  public void rowText()
  {
    final AlongRouteRows.Row refined = AlongRouteRows.toRow(
        result("Aral", 42_000, 170, true, false, true, AlongRouteResult.OPEN_STATE_24_7), 0, STRINGS);
    assertEquals("Aral", refined.title);
    assertEquals("42 km · +3 min · 24/7", refined.details);
    assertTrue(refined.best);
    assertFalse(refined.greyed);

    // Estimated detour, the user 10 km further, unknown opening hours.
    final AlongRouteRows.Row estimated = AlongRouteRows.toRow(
        result("Shell", 42_000, 170, false, false, false, AlongRouteResult.OPEN_STATE_UNKNOWN), 10_000, STRINGS);
    assertEquals("32 km · ~+3 min", estimated.details);

    final AlongRouteRows.Row far = AlongRouteRows.toRow(
        result("Esso", 44_000, 840, true, true, false, AlongRouteResult.OPEN_STATE_CLOSED), 0, STRINGS);
    assertEquals("44 km · +14 min · Closed · other side", far.details);
    assertTrue(far.greyed);

    // No name or brand: the type.
    final AlongRouteRows.Row untitled = AlongRouteRows.toRow(result("", 1_000), 0, STRINGS);
    assertEquals("Gas Station", untitled.title);
  }

  @Test
  public void detourMinutes()
  {
    assertEquals(1, AlongRouteRows.detourMinutes(0));
    assertEquals(1, AlongRouteRows.detourMinutes(89));
    assertEquals(2, AlongRouteRows.detourMinutes(90));
    assertEquals(15, AlongRouteRows.detourMinutes(900));
  }

  @Test
  public void toRowsUsesTheLivePosition()
  {
    final List<AlongRouteRows.Row> rows =
        AlongRouteRows.toRows(List.of(result("A", 10_000), result("B", 50_000)), 20_000, STRINGS);
    assertEquals(1, rows.size());
    assertEquals("30 km · +2 min", rows.get(0).details);
  }
}
