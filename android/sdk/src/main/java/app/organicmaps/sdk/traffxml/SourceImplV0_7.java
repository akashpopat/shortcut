package app.organicmaps.sdk.traffxml;

import android.Manifest;
import android.content.ComponentName;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.content.pm.PackageManager;
import android.content.pm.ResolveInfo;
import app.organicmaps.sdk.util.log.Logger;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/**
 * Implementation for a TraFF 0.7 source.
 */
public class SourceImplV0_7 extends SourceImpl
{
  private final PackageManager pm;

  /**
   * Creates a new instance.
   *
   * @param context The application context
   */
  public SourceImplV0_7(Context context, long nativeManager)
  {
    super(context, nativeManager);
    pm = context.getPackageManager();
  }

  /**
   * Subscribes to a traffic source.
   *
   * @param filterList The filter list in XML format
   */
  @Override
  public void subscribe(String filterList)
  {
    IntentFilter traffFilter07 = new IntentFilter();
    traffFilter07.addAction(AndroidTransport.ACTION_TRAFF_PUSH);

    registerReceiver(traffFilter07);

    // Broadcast a poll intent to all TraFF 0.7-only receivers
    Intent outIntent = new Intent(AndroidTransport.ACTION_TRAFF_POLL);
    List<ResolveInfo> receivers07 = pm.queryBroadcastReceivers(outIntent, 0);
    if (receivers07 != null)
    {
      /*
       * Get receivers which support only TraFF 0.7 and poll them.
       * If there are no TraFF 0.7 sources at the moment, we register the receiver nonetheless.
       * That way, if any new sources are added during the session, we get any messages they send.
       */
      final Set<String> packages08 = getV0_8Packages();
      for (ResolveInfo receiver : receivers07)
      {
        if (packages08.contains(receiver.activityInfo.applicationInfo.packageName))
          continue;
        ComponentName cn =
            new ComponentName(receiver.activityInfo.applicationInfo.packageName, receiver.activityInfo.name);
        outIntent = new Intent(AndroidTransport.ACTION_TRAFF_POLL);
        outIntent.setComponent(cn);
        this.context.sendBroadcast(outIntent, Manifest.permission.ACCESS_COARSE_LOCATION);
      }
    }
  }

  /**
   * Changes an existing traffic subscription.
   *
   * This implementation does nothing, as TraFF 0.7 does not support subscriptions.
   *
   * @param filterList The filter list in XML format
   */
  @Override
  public void changeSubscription(String filterList)
  {
    // NOP
  }

  /**
   * Unsubscribes from a traffic source we are subscribed to.
   *
   * <p>Unregisters the receiver; doing so again, or without having subscribed, does nothing.
   */
  @Override
  public void unsubscribe()
  {
    unregisterReceiver();
  }

  /**
   * @return The packages of the installed TraFF 0.8 sources.
   */
  private Set<String> getV0_8Packages()
  {
    // Compare packages: ResolveInfo has no equals(), and its resolvePackageName is usually null.
    final Set<String> packages = new HashSet<>();
    final List<ResolveInfo> receivers =
        pm.queryBroadcastReceivers(new Intent(AndroidTransport.ACTION_TRAFF_GET_CAPABILITIES), 0);
    if (receivers != null)
      for (ResolveInfo receiver : receivers)
        if (receiver.activityInfo != null)
          packages.add(receiver.activityInfo.packageName);
    return packages;
  }

  @Override
  public void onReceive(Context context, Intent intent)
  {
    // Any app can send to the exported receiver: don't trust the intent to be well-formed.
    if (intent == null || !AndroidTransport.ACTION_TRAFF_PUSH.equals(intent.getAction()))
      return;

    /* 0.7 feed */
    final String packageName;
    final String feed;
    try
    {
      packageName = intent.getStringExtra(AndroidTransport.EXTRA_PACKAGE);
      feed = intent.getStringExtra(AndroidTransport.EXTRA_FEED);
    }
    catch (RuntimeException e)
    {
      Logger.w(this.getClass().getSimpleName(), "Malformed extras in a TraFF feed", e);
      return;
    }
    /*
     * If the feed comes from a TraFF 0.8+ source, skip it (this may happen with “bilingual”
     * TraFF 0.7/0.8 sources). That ensures the only way to get information from such sources is
     * through a TraFF 0.8 subscription. Fetching the list from scratch each time ensures that
     * apps installed during runtime get considered.)
     */
    if (packageName != null && getV0_8Packages().contains(packageName))
      return;
    if (feed == null)
    {
      Logger.w(this.getClass().getSimpleName(), "empty feed, ignoring");
    }
    else
    {
      onFeedReceived(feed);
    }
  }
}
