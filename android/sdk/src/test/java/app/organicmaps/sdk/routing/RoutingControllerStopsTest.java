package app.organicmaps.sdk.routing;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import androidx.annotation.NonNull;
import app.organicmaps.sdk.bookmarks.data.FeatureId;
import app.organicmaps.sdk.bookmarks.data.MapObject;
import app.organicmaps.sdk.bookmarks.data.RoadWarningMarkType;
import app.organicmaps.sdk.search.Popularity;
import java.util.ArrayList;
import java.util.List;
import org.junit.Test;
import org.junit.runner.RunWith;
import org.robolectric.RobolectricTestRunner;

// Adding or removing a stop while navigating keeps navigating (#358).
@RunWith(RobolectricTestRunner.class)
public final class RoutingControllerStopsTest
{
  private static final class FakeNavigationStops implements RoutingController.NavigationStops
  {
    final List<MapObject> mAdded = new ArrayList<>();
    final List<RoutePointInfo> mRemoved = new ArrayList<>();

    @Override
    public boolean add(@NonNull MapObject point)
    {
      mAdded.add(point);
      return true;
    }

    @Override
    public boolean remove(@NonNull RoutePointInfo point)
    {
      mRemoved.add(point);
      return true;
    }
  }

  private static final class RecordingContainer implements RoutingController.Container
  {
    final List<String> mEvents = new ArrayList<>();

    @Override
    public void onAddedStop()
    {
      mEvents.add("addedStop");
    }

    @Override
    public void onRemovedStop()
    {
      mEvents.add("removedStop");
    }

    @Override
    public void refreshNavigationController()
    {
      mEvents.add("refreshNavigation");
    }

    @Override
    public void onResetToPlanningState()
    {
      mEvents.add("resetToPlanning");
    }

    @Override
    public void onNavigationCancelled()
    {
      mEvents.add("navigationCancelled");
    }

    @Override
    public void onPlanningStarted()
    {
      mEvents.add("planningStarted");
    }
  }

  private static MapObject poi(@NonNull String title, double lat, double lon, RoutePointInfo routePointInfo)
  {
    return new MapObject(FeatureId.EMPTY, MapObject.POI, title, null /* secondaryTitle */, "" /* subtitle */,
                         "" /* address */, lat, lon, "" /* apiId */, routePointInfo, MapObject.OPENING_MODE_PREVIEW,
                         Popularity.defaultInstance(), null /* starRating */, 0 /* reviewCount */,
                         null /* reviewEditorAppName */, "" /* wikiArticle */, "" /* osmDescription */,
                         RoadWarningMarkType.UNKNOWN.ordinal(), new String[0]);
  }

  private static RoutingController navigatingController(@NonNull FakeNavigationStops stops,
                                                        @NonNull RecordingContainer container)
  {
    final RoutingController controller = new RoutingController(stops);
    controller.setNavigatingForTesting();
    controller.attach(container);
    return controller;
  }

  @Test
  public void addingAStopWhileNavigatingKeepsNavigating()
  {
    final FakeNavigationStops stops = new FakeNavigationStops();
    final RecordingContainer container = new RecordingContainer();
    final RoutingController controller = navigatingController(stops, container);
    final MapObject fuel = poi("Fuel", 49.61, 6.13, null);

    controller.addStop(fuel);

    assertTrue(controller.isNavigating());
    assertEquals(1, stops.mAdded.size());
    assertSame(fuel, stops.mAdded.get(0));
    assertEquals(List.of("refreshNavigation", "addedStop"), container.mEvents);
  }

  @Test
  public void removingAStopWhileNavigatingKeepsNavigating()
  {
    final FakeNavigationStops stops = new FakeNavigationStops();
    final RecordingContainer container = new RecordingContainer();
    final RoutingController controller = navigatingController(stops, container);
    final RoutePointInfo info = new RoutePointInfo(1 /* Intermediate */, 2 /* intermediateIndex */);

    controller.removeStop(poi("Stop", 49.6, 6.1, info));

    assertTrue(controller.isNavigating());
    assertEquals(1, stops.mRemoved.size());
    assertSame(info, stops.mRemoved.get(0));
    assertEquals(List.of("refreshNavigation", "removedStop"), container.mEvents);
  }

  // Search along the route adds a stop through the core and undoes it by index (#359).
  @Test
  public void undoingAStopFromSearchAlongTheRouteKeepsNavigating()
  {
    final FakeNavigationStops stops = new FakeNavigationStops();
    final RecordingContainer container = new RecordingContainer();
    final RoutingController controller = navigatingController(stops, container);

    controller.onStopAddedWhileNavigating();
    assertTrue(controller.removeStopWhileNavigating(3));

    assertTrue(controller.isNavigating());
    assertEquals(1, stops.mRemoved.size());
    assertEquals(RouteMarkType.Intermediate, stops.mRemoved.get(0).mMarkType);
    assertEquals(3, stops.mRemoved.get(0).mIntermediateIndex);
    assertEquals(List.of("refreshNavigation", "addedStop", "refreshNavigation", "removedStop"), container.mEvents);
  }

  @Test
  public void noUndoWhenNotNavigating()
  {
    final FakeNavigationStops stops = new FakeNavigationStops();
    final RoutingController controller = new RoutingController(stops);

    assertFalse(controller.removeStopWhileNavigating(0));
    assertTrue(stops.mRemoved.isEmpty());
  }
}
