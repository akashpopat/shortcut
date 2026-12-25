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
}
