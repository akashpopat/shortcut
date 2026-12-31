package app.organicmaps.sdk.traffxml;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import android.app.Application;
import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.net.Uri;
import android.os.Bundle;
import org.junit.Test;
import org.junit.runner.RunWith;
import org.robolectric.RobolectricTestRunner;
import org.robolectric.RuntimeEnvironment;
import org.robolectric.Shadows;
import org.robolectric.annotation.Config;
import org.robolectric.shadows.ShadowApplication;

// The TraFF companion-app sources register their receiver once, unregister only what they registered, and survive
// malformed intents from other apps (#370 follow-up).
@RunWith(RobolectricTestRunner.class)
@Config(sdk = 34)
public final class SourceImplTest
{
  private static final String FILTER = "<filter_list/>";

  private static Application app()
  {
    return RuntimeEnvironment.getApplication();
  }

  private static int registrations(BroadcastReceiver receiver)
  {
    int count = 0;
    for (ShadowApplication.Wrapper wrapper : Shadows.shadowOf(app()).getRegisteredReceivers())
      if (wrapper.getBroadcastReceiver() == receiver)
      {
        // Feeds come from other apps: without the flag, registering throws on Android 14+.
        assertTrue("registered without RECEIVER_EXPORTED", (wrapper.flags & Context.RECEIVER_EXPORTED) != 0);
        ++count;
      }
    return count;
  }

  @Test
  public void v08UnsubscribeWithoutSubscribingDoesNothing()
  {
    final SourceImplV0_8 source = new SourceImplV0_8(app(), 0, "org.example.traff");
    source.unsubscribe();
    source.unsubscribe();
    assertFalse(source.isRegistered());
    assertEquals(0, registrations(source));
  }

  @Test
  public void v08SubscribesOnceAndUnregistersOnce()
  {
    final SourceImplV0_8 source = new SourceImplV0_8(app(), 0, "org.example.traff");
    source.subscribe(FILTER);
    source.subscribe(FILTER);
    assertTrue(source.isRegistered());
    assertEquals(1, registrations(source));

    source.unsubscribe();
    source.unsubscribe();
    assertFalse(source.isRegistered());
    assertEquals(0, registrations(source));
  }

  @Test
  public void v08ChangeWithoutSubscriptionIdSubscribes()
  {
    final SourceImplV0_8 source = new SourceImplV0_8(app(), 0, "org.example.traff");
    source.changeSubscription(FILTER);
    assertTrue(source.isRegistered());
    assertEquals(1, registrations(source));
    source.unsubscribe();
  }

  @Test
  public void v08IgnoresMalformedIntents()
  {
    final SourceImplV0_8 source = new SourceImplV0_8(app(), 0, "org.example.traff");
    source.subscribe(FILTER);

    source.onReceive(app(), null);
    source.onReceive(app(), new Intent());
    // A feed without a subscription ID, from any app.
    source.onReceive(app(), new Intent(AndroidTransport.ACTION_TRAFF_PUSH, Uri.parse("content://org.example/feed")));
    // A subscription ID of the wrong type.
    final Intent wrongType = new Intent(AndroidTransport.ACTION_TRAFF_PUSH, Uri.parse("content://org.example/feed"));
    wrongType.putExtra(AndroidTransport.EXTRA_SUBSCRIPTION_ID, 42);
    source.onReceive(app(), wrongType);
    source.onReceive(app(), new Intent(AndroidTransport.ACTION_TRAFF_UNSUBSCRIBE));
    source.onReceive(app(), new Intent(AndroidTransport.ACTION_TRAFF_HEARTBEAT));
    final Intent change = new Intent(AndroidTransport.ACTION_TRAFF_SUBSCRIPTION_CHANGE);
    change.putExtras(new Bundle());
    source.onReceive(app(), change);

    assertNull(source.getSubscriptionId());
    source.unsubscribe();
  }

  @Test
  public void v07RegistersOnceAndUnregistersOnce()
  {
    final SourceImplV0_7 source = new SourceImplV0_7(app(), 0);
    source.unsubscribe();
    assertEquals(0, registrations(source));

    source.subscribe(null);
    source.subscribe(null);
    assertEquals(1, registrations(source));

    source.unsubscribe();
    source.unsubscribe();
    assertEquals(0, registrations(source));
  }

  @Test
  public void v07IgnoresMalformedIntents()
  {
    final SourceImplV0_7 source = new SourceImplV0_7(app(), 0);
    source.onReceive(app(), null);
    source.onReceive(app(), new Intent());
    // A feed without the feed extra.
    source.onReceive(app(), new Intent(AndroidTransport.ACTION_TRAFF_PUSH));
  }
}
