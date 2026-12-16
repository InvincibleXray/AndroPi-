package io.github.invinciblexray.andropi.core

import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow

enum class LogLevel {
  INFO,
  WARNING,
  ERROR,
}

data class LogEntry(
  val id: Long,
  val timestamp: Long,
  val level: LogLevel,
  val tag: String,
  val message: String,
) {
  val clock: String get() = Units.clockLocal(timestamp)
}

/**
 * Bounded, in-memory event log surfaced on the Logs screen.
 *
 * Deliberately capped at [CAPACITY] entries with oldest-first eviction: the node runs
 * unattended for hours on a 2 GB Redmi 6A, so an unbounded log would be a slow memory
 * leak. Nothing is written to disk automatically; the operator can export the current
 * buffer as a text file (Logs tab → EXPORT LOGS) because the main test phone has no ADB.
 * 2000 entries (~a few hundred KB) keeps several minutes of MOTION/WIFI diagnostics.
 */
class Logbook(private val capacity: Int = CAPACITY) {

  private val lock = Any()
  private var nextId = 1L
  private val entries = ArrayDeque<LogEntry>(capacity)

  private val _log = MutableStateFlow<List<LogEntry>>(emptyList())
  val log: StateFlow<List<LogEntry>> = _log.asStateFlow()

  private val _droppedCount = MutableStateFlow(0)

  /** Number of entries evicted because the ring was full (shown on the Logs screen). */
  val droppedCount: StateFlow<Int> = _droppedCount.asStateFlow()

  fun info(tag: String, message: String) = add(LogLevel.INFO, tag, message)

  fun warn(tag: String, message: String) = add(LogLevel.WARNING, tag, message)

  fun error(tag: String, message: String) = add(LogLevel.ERROR, tag, message)

  fun add(level: LogLevel, tag: String, message: String) {
    val snapshot: List<LogEntry>
    var dropped = 0
    synchronized(lock) {
      entries.addLast(LogEntry(nextId++, System.currentTimeMillis(), level, tag, message))
      while (entries.size > capacity) {
        entries.removeFirst()
        dropped++
      }
      // Newest first — that is the useful order while debugging a live rover.
      snapshot = entries.toList().asReversed()
    }
    if (dropped > 0) _droppedCount.value = _droppedCount.value + dropped
    _log.value = snapshot
  }

  /** Thread-safe copy of the buffer in chronological order (oldest first), for export. */
  fun snapshotChronological(): List<LogEntry> = synchronized(lock) { entries.toList() }

  fun clear() {
    synchronized(lock) { entries.clear() }
    _droppedCount.value = 0
    _log.value = emptyList()
  }

  companion object {
    const val CAPACITY = 2000
  }
}

/**
 * Pure text formatter for the "Export logs" action (no Android dependencies, unit-testable).
 *
 * Output: a `key: value` header block, then one line per entry, oldest first:
 * `2026-12-15 10:31:02.123 INFO  [MOTION] message`.
 */
object LogExportFormatter {

  fun format(
    header: List<Pair<String, String>>,
    entries: List<LogEntry>,
    droppedCount: Int,
    generatedAtMs: Long,
  ): String {
    val ts = java.text.SimpleDateFormat("yyyy-MM-dd HH:mm:ss.SSS", java.util.Locale.US)
    val sb = StringBuilder(64 * (entries.size + header.size + 8))
    sb.append("=== AndroPi log export ===\n")
    sb.append("generated_at: ").append(ts.format(java.util.Date(generatedAtMs))).append('\n')
    for ((k, v) in header) {
      sb.append(k).append(": ").append(v.replace('\n', ' ')).append('\n')
    }
    sb.append("log_entries: ").append(entries.size).append('\n')
    sb.append("log_dropped_since_clear: ").append(droppedCount).append('\n')
    sb.append("=== entries (oldest first) ===\n")
    for (e in entries) {
      sb.append(ts.format(java.util.Date(e.timestamp)))
        .append(' ')
        .append(e.level.name.padEnd(7))
        .append(" [").append(e.tag).append("] ")
        .append(e.message.replace('\n', ' '))
        .append('\n')
    }
    return sb.toString()
  }
}

