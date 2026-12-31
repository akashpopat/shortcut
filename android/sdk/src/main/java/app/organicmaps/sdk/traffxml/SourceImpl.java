package app.organicmaps.sdk.traffxml;

import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.IntentFilter;
import androidx.annotation.NonNull;
import androidx.core.content.ContextCompat;
import app.organicmaps.sdk.util.log.Logger;

/**
 * Abstract superclass for TraFF source implementations.
 */
public abstract class SourceImpl extends BroadcastReceiver
{
  /**
   * Creates a new instance.
   *
   * @param context The application context
   */
  public SourceImpl(Context context, long nativeManager)
  {
    super();
    this.context = context;
    this.nativeManager = nativeManager;
  }

  protected Context context;

  /**
   * The native `TraffSourceManager` instance.
   */
  protected long nativeManager;

  /**
   * Whether this receiver is registered with {@link #context}. Guarded by {@code this}.
   */
  private boolean registered = false;

  /**
   * Registers this receiver for {@code filter}, unless it is registered already.
   *
   * <p>The receiver is exported: TraFF feeds come from other apps. Without the flag, registering throws a
   * {@link SecurityException} on Android 14+ for apps that target it.
   *
   * <p>Called from the native traffic thread, or from the main thread when a source is added.
   */
  protected synchronized void registerReceiver(@NonNull IntentFilter filter)
  {
    if (registered)
      return;
    ContextCompat.registerReceiver(context, this, filter, ContextCompat.RECEIVER_EXPORTED);
    registered = true;
  }

  /**
   * Unregisters this receiver if it is registered. Calling it again, or before {@link #registerReceiver}, does
   * nothing.
   */
  protected synchronized void unregisterReceiver()
  {
    if (!registered)
      return;
    registered = false;
    try
    {
      context.unregisterReceiver(this);
    }
    catch (IllegalArgumentException e)
    {
      Logger.w(getClass().getSimpleName(), "Receiver was not registered", e);
    }
  }

  /**
   * @return Whether this receiver is registered.
   */
  public synchronized boolean isRegistered()
  {
    return registered;
  }

  /**
   * Subscribes to a traffic source.
   *
   * @param filterList The filter list in XML format
   */
  public abstract void subscribe(String filterList);

  /**
   * Changes an existing traffic subscription.
   *
   * @param filterList The filter list in XML format
   */
  public abstract void changeSubscription(String filterList);

  /**
   * Unsubscribes from a traffic source we are subscribed to.
   */
  public abstract void unsubscribe();

  /**
   * Forwards a newly received TraFF feed to the traffic module for processing.
   *
   * Called when a TraFF feed is received. This is a wrapper around {@link #onFeedReceivedImpl(long, String)}.
   *
   * @param feed The TraFF feed
   */
  protected void onFeedReceived(String feed)
  {
    onFeedReceivedImpl(nativeManager, feed);
  }

  /**
   * Forwards a newly received TraFF feed to the traffic module for processing.
   *
   * Called when a TraFF feed is received.
   *
   * @param nativeManager The native `TraffSourceManager` instance
   * @param feed The TraFF feed
   */
  protected static native void onFeedReceivedImpl(long nativeManager, String feed);
}
