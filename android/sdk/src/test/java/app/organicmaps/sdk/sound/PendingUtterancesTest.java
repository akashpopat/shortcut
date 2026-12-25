package app.organicmaps.sdk.sound;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class PendingUtterancesTest
{
  @Test
  public void idsAreUnique()
  {
    final PendingUtterances pending = new PendingUtterances();
    assertNotEquals(pending.add(), pending.add());
  }

  @Test
  public void releasesOnlyAfterTheLastUtteranceOfABatch()
  {
    final PendingUtterances pending = new PendingUtterances();
    final String first = pending.add();
    final String second = pending.add();

    assertFalse(pending.finish(first));
    assertFalse(pending.isEmpty());
    assertTrue(pending.finish(second));
    assertTrue(pending.isEmpty());
  }

  @Test
  public void finishedInAnyOrder()
  {
    final PendingUtterances pending = new PendingUtterances();
    final String first = pending.add();
    final String second = pending.add();

    assertFalse(pending.finish(second));
    assertTrue(pending.finish(first));
  }

  @Test
  public void duplicateAndUnknownCallbacksAreIgnored()
  {
    final PendingUtterances pending = new PendingUtterances();
    final String first = pending.add();
    final String second = pending.add();

    assertFalse(pending.finish(first));
    // A second callback for the same utterance (e.g. onStop after onError) must not release the batch early.
    assertFalse(pending.finish(first));
    assertFalse(pending.finish("unknown"));
    assertFalse(pending.finish(null));
    assertTrue(pending.contains(second));
    assertTrue(pending.finish(second));
  }

  @Test
  public void clearForgetsEverything()
  {
    final PendingUtterances pending = new PendingUtterances();
    final String first = pending.add();
    pending.add();

    pending.clear();

    assertTrue(pending.isEmpty());
    assertFalse(pending.contains(first));
    // A late callback for a cleared utterance does not report a release.
    assertFalse(pending.finish(first));
  }

  @Test
  public void callbackForNewerUtteranceFinishesOlderOnes()
  {
    final PendingUtterances pending = new PendingUtterances();
    final String first = pending.add();
    final String second = pending.add();
    final String third = pending.add();

    // The callbacks of the first utterance were lost.
    assertFalse(pending.finishUpTo(second));
    assertFalse(pending.contains(first));
    assertFalse(pending.contains(second));
    assertTrue(pending.contains(third));
    assertTrue(pending.finishUpTo(third));
    assertTrue(pending.isEmpty());
  }

  @Test
  public void lastCallbackReleasesEvenIfOlderCallbacksWereLost()
  {
    final PendingUtterances pending = new PendingUtterances();
    pending.add();
    pending.add();
    final String third = pending.add();

    assertTrue(pending.finishUpTo(third));
    assertTrue(pending.isEmpty());
  }

  @Test
  public void finishUpToKeepsNewerUtterances()
  {
    final PendingUtterances pending = new PendingUtterances();
    final String first = pending.add();
    final String second = pending.add();

    assertFalse(pending.finishUpTo(first));
    assertTrue(pending.contains(second));
    // Late callbacks of older utterances don't touch the newer one.
    assertFalse(pending.finishUpTo(first));
    assertTrue(pending.contains(second));
    assertTrue(pending.finishUpTo(second));
  }

  @Test
  public void finishUpToReportsReleaseOnlyOnce()
  {
    final PendingUtterances pending = new PendingUtterances();
    final String first = pending.add();

    assertTrue(pending.finishUpTo(first));
    // A second callback for the same utterance (e.g. onStop after onError) must not release again.
    assertFalse(pending.finishUpTo(first));
  }

  @Test
  public void finishUpToIgnoresUnknownIds()
  {
    final PendingUtterances pending = new PendingUtterances();
    final String first = pending.add();

    assertFalse(pending.finishUpTo(null));
    assertFalse(pending.finishUpTo("unknown"));
    assertFalse(pending.finishUpTo("shortcut-tts-"));
    assertFalse(pending.finishUpTo("shortcut-tts-x"));
    assertFalse(pending.finishUpTo("shortcut-tts--1"));
    // An ID that was never handed out must not drop the utterances before it.
    assertFalse(pending.finishUpTo("shortcut-tts-100"));
    assertTrue(pending.contains(first));
  }

  @Test
  public void startedUtteranceFinishesOnlyOlderOnes()
  {
    final PendingUtterances pending = new PendingUtterances();
    final String first = pending.add();
    final String second = pending.add();
    final String third = pending.add();

    pending.finishOlderThan(second);

    assertFalse(pending.contains(first));
    assertTrue(pending.contains(second));
    assertTrue(pending.contains(third));

    pending.finishOlderThan(null);
    pending.finishOlderThan("unknown");
    assertTrue(pending.contains(second));
  }

  @Test
  public void idsStayOrderedAfterClear()
  {
    final PendingUtterances pending = new PendingUtterances();
    final String stale = pending.add();
    pending.clear();
    final String fresh = pending.add();

    // A late callback of an utterance from before clear() must not finish the new one.
    assertFalse(pending.finishUpTo(stale));
    assertTrue(pending.contains(fresh));
    assertTrue(pending.finishUpTo(fresh));
  }

  @Test
  public void exactFinishKeepsOlderUtterances()
  {
    final PendingUtterances pending = new PendingUtterances();
    final String first = pending.add();
    final String second = pending.add();

    // The second one could not be queued, the first one is still being spoken.
    assertFalse(pending.finish(second));
    assertTrue(pending.contains(first));
    assertTrue(pending.finishUpTo(first));
  }
}
