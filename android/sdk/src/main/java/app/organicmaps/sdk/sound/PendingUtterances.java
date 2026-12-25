package app.organicmaps.sdk.sound;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;
import java.util.TreeSet;

/**
 * Tracks voice prompts that were queued but have not finished yet, so that audio focus can be kept for a whole
 * batch of prompts and released after the last one. Not thread-safe: use from one thread only.
 * <p>
 * Utterances are expected to be spoken in the order they were added, so a callback for one utterance also proves
 * that all older ones are over, even if their own callbacks were lost.
 */
final class PendingUtterances
{
  private static final String ID_PREFIX = "shortcut-tts-";
  private static final long INVALID_SEQUENCE = -1;

  // Sequence numbers of the pending utterances. They grow with every add(), so older utterances have lower numbers.
  private final TreeSet<Long> mSequences = new TreeSet<>();
  private long mNextSequence;

  /**
   * Registers a new utterance.
   * @return a unique ID to pass to the TTS engine.
   */
  @NonNull
  String add()
  {
    final long sequence = mNextSequence++;
    mSequences.add(sequence);
    return ID_PREFIX + sequence;
  }

  boolean contains(@Nullable String id)
  {
    final long sequence = parseSequence(id);
    return sequence != INVALID_SEQUENCE && mSequences.contains(sequence);
  }

  /**
   * Marks only this utterance as finished, e.g. when it could not be queued. Older utterances stay pending.
   * @return true if this was the last pending utterance, i.e. audio focus should be released now.
   */
  boolean finish(@Nullable String id)
  {
    final long sequence = parseSequence(id);
    return sequence != INVALID_SEQUENCE && mSequences.remove(sequence) && mSequences.isEmpty();
  }

  /**
   * Marks the utterance and all older ones as finished (done, failed or stopped). The older ones must be over
   * too, because utterances are spoken in order: their callbacks were lost.
   * @return true if the last pending utterances were finished by this call, i.e. audio focus should be released now.
   */
  boolean finishUpTo(@Nullable String id)
  {
    return removeUpTo(parseSequence(id), true) && mSequences.isEmpty();
  }

  /**
   * Marks all utterances older than the given one as finished, e.g. when the given one has started: their
   * callbacks were lost. The given utterance stays pending.
   */
  void finishOlderThan(@Nullable String id)
  {
    removeUpTo(parseSequence(id), false);
  }

  /** Forgets all pending utterances, e.g. when the engine is stopped or replaced. */
  void clear()
  {
    mSequences.clear();
  }

  boolean isEmpty()
  {
    return mSequences.isEmpty();
  }

  // Returns true if something was removed.
  private boolean removeUpTo(long sequence, boolean inclusive)
  {
    if (sequence == INVALID_SEQUENCE)
      return false;
    final int sizeBefore = mSequences.size();
    mSequences.headSet(sequence, inclusive).clear();
    return mSequences.size() != sizeBefore;
  }

  // Returns INVALID_SEQUENCE for IDs that were not returned by add().
  private long parseSequence(@Nullable String id)
  {
    if (id == null || !id.startsWith(ID_PREFIX))
      return INVALID_SEQUENCE;
    try
    {
      final long sequence = Long.parseLong(id.substring(ID_PREFIX.length()));
      return sequence >= 0 && sequence < mNextSequence ? sequence : INVALID_SEQUENCE;
    }
    catch (NumberFormatException e)
    {
      return INVALID_SEQUENCE;
    }
  }
}
