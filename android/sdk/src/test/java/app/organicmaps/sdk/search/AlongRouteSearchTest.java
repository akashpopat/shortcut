package app.organicmaps.sdk.search;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import androidx.annotation.NonNull;
import app.organicmaps.sdk.bookmarks.data.FeatureId;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.junit.Test;
import org.junit.runner.RunWith;
import org.robolectric.RobolectricTestRunner;

// The listeners of search along the route stay in Java, keyed by request id (#359).
@RunWith(RobolectricTestRunner.class)
public final class AlongRouteSearchTest
{
  private static final class FakeNative implements AlongRouteSearch.Native
  {
    long mNextId = 1;
    boolean mHasRoute = true;
    int mCancels;
    final List<Integer> mCategories = new ArrayList<>();
    final List<String> mAdded = new ArrayList<>();

    @Override
    public long search(int category, double aheadM, double maxDetourS, int maxResults)
    {
      mCategories.add(category);
      return mHasRoute ? mNextId++ : 0;
    }

    @Override
    public void cancel()
    {
      ++mCancels;
    }

    @Override
    public double getDistanceAlongRoute()
    {
      return 1234;
    }

    @Override
    public boolean addStop(double mercatorX, double mercatorY, @NonNull String name, @NonNull String brand, int type)
    {
      mAdded.add(name + "|" + brand + "|" + type + "|" + mercatorX + "|" + mercatorY);
      return true;
    }
  }

  private static final class Recorder implements AlongRouteSearch.Listener
  {
    final List<AlongRouteSearch.Update> mUpdates = new ArrayList<>();

    @Override
    public void onUpdate(@NonNull AlongRouteSearch.Update update)
    {
      mUpdates.add(update);
    }
  }

  private static AlongRouteSearch.Update update(long requestId, boolean refining)
  {
    return new AlongRouteSearch.Update(requestId, 7, 0, AlongRouteSearch.STATUS_OK, refining, Collections.emptyList());
  }

  @Test
  public void categoriesMatchTheCore()
  {
    // search::along_route::Category.
    assertEquals(0, AlongRouteSearch.Category.FUEL.ordinal());
    assertEquals(1, AlongRouteSearch.Category.EV_CHARGING.ordinal());
    assertEquals(2, AlongRouteSearch.Category.REST_AREA.ordinal());
    assertEquals(3, AlongRouteSearch.Category.TOILETS.ordinal());
    assertEquals(4, AlongRouteSearch.Category.FOOD.ordinal());
    assertEquals(5, AlongRouteSearch.Category.PARKING.ordinal());
  }

  @Test
  public void updatesReachTheListenerOfTheirRequestUntilTheFinalOne()
  {
    final FakeNative fake = new FakeNative();
    final AlongRouteSearch search = new AlongRouteSearch(fake);
    final Recorder listener = new Recorder();
    final long id = search.search(AlongRouteSearch.Category.EV_CHARGING, listener);
    assertEquals(1, id);
    assertEquals(List.of(1), fake.mCategories);

    search.deliver(update(id, true /* refining */));
    search.deliver(update(id, false /* refining */));
    assertEquals(2, listener.mUpdates.size());
    assertEquals(0, search.getListenerCount());

    // Nothing after the final update.
    search.deliver(update(id, false /* refining */));
    assertEquals(2, listener.mUpdates.size());
  }

  @Test
  public void aNewerSearchDropsTheListenerOfTheOlderOne()
  {
    final AlongRouteSearch search = new AlongRouteSearch(new FakeNative());
    final Recorder first = new Recorder();
    final Recorder second = new Recorder();
    final long firstId = search.search(AlongRouteSearch.Category.FUEL, first);
    final long secondId = search.search(AlongRouteSearch.Category.FOOD, second);
    assertTrue(secondId != firstId);

    // A late update of the first request.
    search.deliver(update(firstId, false));
    search.deliver(update(secondId, true));
    assertEquals(0, first.mUpdates.size());
    assertEquals(1, second.mUpdates.size());
    assertEquals(secondId, second.mUpdates.get(0).requestId);
    assertEquals(1, search.getListenerCount());
  }

  @Test
  public void noRouteKeepsNoListener()
  {
    final FakeNative fake = new FakeNative();
    fake.mHasRoute = false;
    final AlongRouteSearch search = new AlongRouteSearch(fake);
    final Recorder listener = new Recorder();
    assertEquals(0, search.search(AlongRouteSearch.Category.PARKING, listener));
    assertEquals(0, search.getListenerCount());
    search.deliver(update(0, false));
    assertEquals(0, listener.mUpdates.size());
  }

  @Test
  public void cancelDropsTheListener()
  {
    final FakeNative fake = new FakeNative();
    final AlongRouteSearch search = new AlongRouteSearch(fake);
    final Recorder listener = new Recorder();
    final long id = search.search(AlongRouteSearch.Category.TOILETS, listener);

    // Cancelling another request does nothing.
    search.cancel(id + 1);
    assertEquals(0, fake.mCancels);
    assertEquals(1, search.getListenerCount());

    search.cancel(id);
    assertEquals(1, fake.mCancels);
    search.deliver(update(id, false));
    assertEquals(0, listener.mUpdates.size());
  }

  @Test
  public void addStopPassesWhatTheCoreNeeds()
  {
    final FakeNative fake = new FakeNative();
    final AlongRouteSearch search = new AlongRouteSearch(fake);
    final AlongRouteResult r =
        new AlongRouteResult(FeatureId.EMPTY, 49.6, 6.1, 1.5, 2.5, 1000, 500, 30, 120, 123, true, false, true, true, 1,
                             42, "Aral", "", "Aral", "Gas Station", "24/7", AlongRouteResult.OPEN_STATE_24_7, "");
    assertTrue(search.addStop(r));
    assertEquals(List.of("|Aral|42|1.5|2.5"), fake.mAdded);
    assertEquals(1234, search.getDistanceAlongRoute(), 0);
  }

  @Test
  public void distanceAheadFollowsTheUser()
  {
    final AlongRouteResult r =
        new AlongRouteResult(FeatureId.EMPTY, 0, 0, 0, 0, 50_000, 40_000, 1800, 120, 300, false, false, false, false, 1,
                             0, "", "", "", "", "", AlongRouteResult.OPEN_STATE_UNKNOWN, "");
    // Unknown position: the distance when the search ran.
    assertEquals(40_000, r.getDistanceAheadM(-1), 0);
    assertEquals(8_000, r.getDistanceAheadM(42_000), 0);
    assertFalse(r.getDistanceAheadM(51_000) > 0);
  }
}
