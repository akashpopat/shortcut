package app.organicmaps.sdk.sound;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;
import java.util.HashSet;
import java.util.Set;

/**
 * Tracks voice prompts that were queued but have not finished yet, so that audio focus can be kept for a whole
 * batch of prompts and released after the last one. Not thread-safe: use from one thread only.
 */
final class PendingUtterances
{
  private final Set<String> mIds = new HashSet<>();
  private long mNextId;

  /**
   * Registers a new utterance.
   * @return a unique ID to pass to the TTS engine.
   */
  @NonNull
  String add()
  {
    final String id = "shortcut-tts-" + (mNextId++);
    mIds.add(id);
    return id;
  }

  boolean contains(@Nullable String id)
  {
    return id != null && mIds.contains(id);
  }

  /**
   * Marks the utterance as finished (done, failed or stopped).
   * @return true if this was the last pending utterance, i.e. audio focus should be released now.
   */
  boolean finish(@Nullable String id)
  {
    return id != null && mIds.remove(id) && mIds.isEmpty();
  }

  /** Forgets all pending utterances, e.g. when the engine is stopped or replaced. */
  void clear()
  {
    mIds.clear();
  }

  boolean isEmpty()
  {
    return mIds.isEmpty();
  }
}
