package io.github.invinciblexray.andropi.sensors

/**
 * Adds up every gyro sample into a heading, so that the turn between two camera pictures is
 * known exactly, also when pictures are skipped or the turn rate changes between them. One rate
 * reading per picture is not enough for that: a short turn between two pictures would be lost.
 *
 * Written for the heading; the rocking about the other two axes is added up the same way.
 *
 * Times are sensor times (elapsedRealtimeNanos base). Thread-safe.
 */
class GyroYawTrack {
  private val times = LongArray(CAPACITY)
  private val yaws = DoubleArray(CAPACITY)
  private var count = 0
  private var next = 0
  private var lastRate = 0.0

  /** [yawRateRadS] is the turn rate of the rover, left positive. */
  @Synchronized
  fun add(timestampNs: Long, yawRateRadS: Double) {
    if (!yawRateRadS.isFinite()) return
    if (count > 0) {
      val last = (next + CAPACITY - 1) % CAPACITY
      val dtNs = timestampNs - times[last]
      if (dtNs <= 0L) return
      if (dtNs > MAX_GAP_NS) {
        clear() // what happened in the gap is unknown
      } else {
        val yaw = yaws[last] + (yawRateRadS + lastRate) / 2.0 * (dtNs / 1e9)
        put(timestampNs, yaw)
        lastRate = yawRateRadS
        return
      }
    }
    put(timestampNs, 0.0)
    lastRate = yawRateRadS
  }

  /** How far the rover turned (rad, left positive), or null when the samples do not cover that time. */
  @Synchronized
  fun turnBetween(fromNs: Long, toNs: Long): Double? {
    val from = yawAt(fromNs) ?: return null
    val to = yawAt(toNs) ?: return null
    return to - from
  }

  /** How far the rover has turned since then, by the newest sample; null when the samples are older than [nowNs] allows. */
  @Synchronized
  fun turnSince(fromNs: Long, nowNs: Long): Double? {
    if (count == 0) return null
    val newest = (next + CAPACITY - 1) % CAPACITY
    if (nowNs - times[newest] > MAX_GAP_NS || fromNs > times[newest]) return null
    val from = yawAt(fromNs) ?: return null
    return yaws[newest] - from
  }

  private fun yawAt(timestampNs: Long): Double? {
    if (count == 0) return null
    var newer = (next + CAPACITY - 1) % CAPACITY
    if (timestampNs >= times[newer]) {
      val aheadNs = timestampNs - times[newer]
      return if (aheadNs <= MAX_AHEAD_NS) yaws[newer] + lastRate * (aheadNs / 1e9) else null
    }
    repeat(count - 1) {
      val older = (newer + CAPACITY - 1) % CAPACITY
      if (timestampNs >= times[older]) {
        val part = (timestampNs - times[older]).toDouble() / (times[newer] - times[older])
        return yaws[older] + (yaws[newer] - yaws[older]) * part
      }
      newer = older
    }
    return null
  }

  @Synchronized
  fun clear() {
    count = 0
    next = 0
  }

  private fun put(timestampNs: Long, yaw: Double) {
    times[next] = timestampNs
    yaws[next] = yaw
    next = (next + 1) % CAPACITY
    if (count < CAPACITY) count++
  }

  private companion object {
    const val CAPACITY = 512 // 2.5 s at 200 Hz
    const val MAX_GAP_NS = 150_000_000L
    const val MAX_AHEAD_NS = 40_000_000L
  }
}
