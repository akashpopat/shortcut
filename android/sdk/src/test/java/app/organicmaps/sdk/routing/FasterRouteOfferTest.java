package app.organicmaps.sdk.routing;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

// Shortcut (#362): the offer as the UI gets it from the core.
public final class FasterRouteOfferTest
{
  // The values of routing::FasterRouteEvent, which the core passes as numbers.
  @Test
  public void eventsHaveTheValuesOfTheCore()
  {
    assertEquals(0, FasterRouteOffer.EVENT_OFFERED);
    assertEquals(1, FasterRouteOffer.EVENT_ACCEPTED);
    assertEquals(2, FasterRouteOffer.EVENT_AUTO_ACCEPTED);
    assertEquals(3, FasterRouteOffer.EVENT_DECLINED);
    assertEquals(4, FasterRouteOffer.EVENT_TIMED_OUT);
    assertEquals(5, FasterRouteOffer.EVENT_WITHDRAWN);
  }

  @Test
  public void savingIsRoundedToMinutes()
  {
    assertEquals(5, offer(300).getSavingMinutes());
    assertEquals(7, offer(419).getSavingMinutes());
    assertEquals(8, offer(450).getSavingMinutes());
    assertEquals(1, offer(0).getSavingMinutes());
  }

  private static FasterRouteOffer offer(int savingSec)
  {
    return new FasterRouteOffer(FasterRouteOffer.EVENT_OFFERED, 1, savingSec, 600, 2000.0, 15);
  }
}
