package app.organicmaps.sdk.traffxml;

import android.Manifest;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.content.IntentFilter.MalformedMimeTypeException;
import android.database.Cursor;
import android.net.Uri;
import android.os.Bundle;
import androidx.annotation.Nullable;
import app.organicmaps.sdk.util.log.Logger;

/**
 * Implementation for a TraFF 0.8 source.
 */
public class SourceImplV0_8 extends SourceImpl
{
  private final String packageName;
  /**
   * The ID of our subscription, null if the source hasn't confirmed one (yet). Set on the main thread, where
   * broadcasts are received, and read on the native traffic thread.
   */
  @Nullable
  private volatile String subscriptionId = null;

  /**
   * Creates a new instance.
   *
   * @param context The application context
   * @param packageName The package name for the source
   */
  public SourceImplV0_8(Context context, long nativeManager, String packageName)
  {
    super(context, nativeManager);
    this.packageName = packageName;
  }

  /**
   * Subscribes to a traffic source.
   *
   * <p>Registers the feed receiver, unless it is registered already, and asks the source for a subscription. The
   * subscription ID arrives later, in the result of the ordered broadcast.
   *
   * @param filterList The filter list in XML format
   */
  @Override
  public void subscribe(String filterList)
  {
    registerReceiver(createFeedFilter());
    sendSubscribe(filterList);
  }

  private static IntentFilter createFeedFilter()
  {
    IntentFilter filter = new IntentFilter();
    filter.addAction(AndroidTransport.ACTION_TRAFF_PUSH);
    filter.addDataScheme(AndroidTransport.CONTENT_SCHEMA);
    try
    {
      filter.addDataType(AndroidTransport.MIME_TYPE_TRAFF);
    }
    catch (MalformedMimeTypeException e)
    {
      // as long as the constant is a well-formed MIME type, this exception never gets thrown
      // TODO revisit logging
      e.printStackTrace();
    }
    return filter;
  }

  private void sendSubscribe(String filterList)
  {
    Bundle extras = new Bundle();
    extras.putString(AndroidTransport.EXTRA_PACKAGE, context.getPackageName());
    extras.putString(AndroidTransport.EXTRA_FILTER_LIST, filterList);
    AndroidConsumer.sendTraffIntent(context, AndroidTransport.ACTION_TRAFF_SUBSCRIBE, null, extras, packageName,
                                    Manifest.permission.ACCESS_COARSE_LOCATION, this);
  }

  /**
   * Changes an existing traffic subscription.
   *
   * @param filterList The filter list in XML format
   */
  @Override
  public void changeSubscription(String filterList)
  {
    final String id = subscriptionId;
    if (id == null)
    {
      // The source hasn't confirmed a subscription (no answer yet, or it failed): ask again with the new filter.
      subscribe(filterList);
      return;
    }
    Bundle extras = new Bundle();
    extras.putString(AndroidTransport.EXTRA_SUBSCRIPTION_ID, id);
    extras.putString(AndroidTransport.EXTRA_FILTER_LIST, filterList);
    AndroidConsumer.sendTraffIntent(context, AndroidTransport.ACTION_TRAFF_SUBSCRIPTION_CHANGE, null, extras,
                                    packageName, Manifest.permission.ACCESS_COARSE_LOCATION, this);
  }

  /**
   * Unsubscribes from a traffic source we are subscribed to.
   *
   * <p>Unsubscribing without a subscription, or again, only makes sure the receiver is unregistered.
   */
  @Override
  public synchronized void unsubscribe()
  {
    // Unregister first, so a SUBSCRIBE answer arriving meanwhile is treated as late and cancelled.
    unregisterReceiver();
    final String id = subscriptionId;
    subscriptionId = null;
    if (id != null)
      sendUnsubscribe(id);
  }

  /**
   * Keeps the subscription the source confirmed. Subscribing again before the source answered (see
   * {@link #changeSubscription}) may get a second one: the older one is cancelled.
   */
  private synchronized void onSubscribed(String id)
  {
    if (!isRegistered())
    {
      // Unsubscribed after the late-answer check in onReceive: cancel instead of keeping it.
      sendUnsubscribe(id);
      return;
    }
    final String old = subscriptionId;
    subscriptionId = id;
    if (old != null && !old.equals(id))
      sendUnsubscribe(old);
  }

  private void sendUnsubscribe(String id)
  {
    Bundle extras = new Bundle();
    extras.putString(AndroidTransport.EXTRA_SUBSCRIPTION_ID, id);
    AndroidConsumer.sendTraffIntent(this.context, AndroidTransport.ACTION_TRAFF_UNSUBSCRIBE, null, extras, packageName,
                                    Manifest.permission.ACCESS_COARSE_LOCATION, this);
  }

  /**
   * @return The subscription ID the source confirmed, null if there is none.
   */
  @Nullable
  String getSubscriptionId()
  {
    return subscriptionId;
  }

  @Override
  public void onReceive(Context context, Intent intent)
  {
    // Any app can send to the exported receiver: don't trust the intent to be well-formed.
    if (intent == null || intent.getAction() == null)
      return;

    if (intent.getAction().equals(AndroidTransport.ACTION_TRAFF_PUSH))
    {
      Uri uri = intent.getData();
      if (uri != null)
      {
        /* 0.8 feed */
        String subscriptionId = getStringExtra(intent, AndroidTransport.EXTRA_SUBSCRIPTION_ID);
        if (subscriptionId != null && subscriptionId.equals(this.subscriptionId))
          fetchMessages(context, uri);
      }
      else
      {
        Logger.w(this.getClass().getSimpleName(), "no URI in feed, ignoring");
      } // uri != null
    }
    else if (intent.getAction().equals(AndroidTransport.ACTION_TRAFF_SUBSCRIBE))
    {
      if (this.getResultCode() != AndroidTransport.RESULT_OK)
      {
        Bundle extras = this.getResultExtras(true);
        if (extras != null)
          Logger.e(this.getClass().getSimpleName(),
                   String.format("subscription to %s failed, %s", getString(extras, AndroidTransport.EXTRA_PACKAGE),
                                 AndroidTransport.formatTraffError(this.getResultCode())));
        else
          Logger.e(this.getClass().getSimpleName(),
                   String.format("subscription failed, %s", AndroidTransport.formatTraffError(this.getResultCode())));
        if (this.getResultCode() == AndroidTransport.RESULT_INTERNAL_ERROR)
          Logger.e(this.getClass().getSimpleName(), "Make sure the TraFF source app has at least coarse location "
                                                        + "permission, even when running in background");
        return;
      }
      Bundle extras = this.getResultExtras(true);
      String data = this.getResultData();
      String packageName = getString(extras, AndroidTransport.EXTRA_PACKAGE);
      if (!this.packageName.equals(packageName))
        return;
      String subscriptionId = getString(extras, AndroidTransport.EXTRA_SUBSCRIPTION_ID);
      if (subscriptionId == null)
      {
        Logger.e(this.getClass().getSimpleName(),
                 String.format("subscription to %s failed: no subscription ID returned", packageName));
        return;
      }
      else if (packageName == null)
      {
        Logger.e(this.getClass().getSimpleName(), "subscription failed: no package name");
        return;
      }
      else if (!isRegistered())
      {
        // Unsubscribed while the source was answering: don't keep a subscription nobody listens to.
        Logger.d(this.getClass().getSimpleName(), "subscription " + subscriptionId + " arrived after unsubscribing");
        sendUnsubscribe(subscriptionId);
        return;
      }
      else if (data == null)
      {
        Logger.w(this.getClass().getSimpleName(),
                 String.format("subscription to %s successful (ID: %s) but no content URI was supplied. "
                                   + "This is an issue with the source and may result in delayed message retrieval.",
                               packageName, subscriptionId));
        onSubscribed(subscriptionId);
        return;
      }
      Logger.d(this.getClass().getSimpleName(),
               "subscription to " + packageName + " successful, ID: " + subscriptionId);
      onSubscribed(subscriptionId);
      fetchMessages(context, Uri.parse(data));
    }
    else if (intent.getAction().equals(AndroidTransport.ACTION_TRAFF_SUBSCRIPTION_CHANGE))
    {
      if (this.getResultCode() != AndroidTransport.RESULT_OK)
      {
        Bundle extras = this.getResultExtras(true);
        if (extras != null)
          Logger.e(this.getClass().getSimpleName(),
                   String.format("subscription change for %s failed: %s",
                                 getString(extras, AndroidTransport.EXTRA_SUBSCRIPTION_ID),
                                 AndroidTransport.formatTraffError(this.getResultCode())));
        else
          Logger.e(
              this.getClass().getSimpleName(),
              String.format("subscription change failed: %s", AndroidTransport.formatTraffError(this.getResultCode())));
        return;
      }
      String data = this.getResultData();
      String subscriptionId = getStringExtra(intent, AndroidTransport.EXTRA_SUBSCRIPTION_ID);
      if (subscriptionId == null)
      {
        Logger.w(this.getClass().getSimpleName(),
                 "subscription change successful but the source did not specify the subscription ID. "
                     + "This is an issue with the source and may result in delayed message retrieval. "
                     + "URI: " + data);
        return;
      }
      else if (!subscriptionId.equals(this.subscriptionId))
      {
        return;
      }
      else if (data == null)
      {
        Logger.w(this.getClass().getSimpleName(),
                 String.format("subscription change for %s successful but no content URI was supplied. "
                                   + "This is an issue with the source and may result in delayed message retrieval.",
                               subscriptionId));
        return;
      }
      Logger.d(this.getClass().getSimpleName(), "subscription change for " + subscriptionId + " successful");
      fetchMessages(context, Uri.parse(data));
    }
    else if (intent.getAction().equals(AndroidTransport.ACTION_TRAFF_UNSUBSCRIBE))
    {
      // unsubscribe() has already dropped our subscription ID: nothing to do unless it is still ours.
      String subscriptionId = getStringExtra(intent, AndroidTransport.EXTRA_SUBSCRIPTION_ID);
      if (subscriptionId != null && subscriptionId.equals(this.subscriptionId))
        this.subscriptionId = null;
      // TODO is there anything to do here? (Comment below is from Navit)
      /*
       * If we ever unsubscribe for reasons other than that we are shutting down or got a feed for
       * a subscription we don’t recognize, or if we start keeping a persistent list of
       * subscriptions, we need to delete the subscription from our list. Until then, there is
       * nothing to do here: either the subscription isn’t in the list, or we are about to shut
       * down and the whole list is about to get discarded.
       */
    }
    else if (intent.getAction().equals(AndroidTransport.ACTION_TRAFF_HEARTBEAT))
    {
      String subscriptionId = getStringExtra(intent, AndroidTransport.EXTRA_SUBSCRIPTION_ID);
      if (subscriptionId != null && subscriptionId.equals(this.subscriptionId))
      {
        Logger.d(this.getClass().getSimpleName(),
                 String.format("got a heartbeat from %s for subscription %s; sending result",
                               getStringExtra(intent, AndroidTransport.EXTRA_PACKAGE), subscriptionId));
        this.setResult(AndroidTransport.RESULT_OK, null, null);
      }
    } // intent.getAction()
  }

  /**
   * A string extra of an intent from another app, or null if it is missing, isn't a string or the extras can't be
   * read (a malformed or hostile intent can make reading them throw).
   */
  @Nullable
  private static String getStringExtra(Intent intent, String name)
  {
    try
    {
      return intent.getStringExtra(name);
    }
    catch (RuntimeException e)
    {
      Logger.w(SourceImplV0_8.class.getSimpleName(), "Malformed extras in a TraFF intent", e);
      return null;
    }
  }

  /**
   * A string from a bundle from another app, or null, see {@link #getStringExtra(Intent, String)}.
   */
  @Nullable
  private static String getString(@Nullable Bundle extras, String name)
  {
    if (extras == null)
      return null;
    try
    {
      return extras.getString(name);
    }
    catch (RuntimeException e)
    {
      Logger.w(SourceImplV0_8.class.getSimpleName(), "Malformed extras in a TraFF result", e);
      return null;
    }
  }

  /**
   * Fetches TraFF messages from a content provider.
   *
   * @param context The context to use for the content resolver
   * @param uri The content provider URI
   */
  private void fetchMessages(Context context, Uri uri)
  {
    try
    {
      Cursor cursor =
          context.getContentResolver().query(uri, new String[] {AndroidTransport.COLUMN_DATA}, null, null, null);
      if (cursor == null)
        return;
      if (cursor.getCount() < 1)
      {
        cursor.close();
        return;
      }
      StringBuilder builder = new StringBuilder("<feed>\n");
      while (cursor.moveToNext())
        builder.append(cursor.getString(cursor.getColumnIndex(AndroidTransport.COLUMN_DATA))).append("\n");
      builder.append("</feed>");
      cursor.close();
      onFeedReceived(builder.toString());
    }
    catch (Exception e)
    {
      Logger.w(this.getClass().getSimpleName(), String.format("Unable to fetch messages from %s", uri.toString()), e);
      e.printStackTrace();
    }
  }
}
