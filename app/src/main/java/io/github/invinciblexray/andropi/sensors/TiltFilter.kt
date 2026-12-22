package io.github.invinciblexray.andropi.sensors

/**
 * Tilt of the phone from accelerometer and gyro together. The accelerometer alone feels every shake
 * and every start of the motors as a tilt of several degrees; the gyro does not, but drifts slowly.
 * So fast changes come from the gyro and the slow part from the accelerometer.
 */
class TiltFilter(private val settleSec: Float = 0.7f) {
  private var angleDeg = 0f
  private var lastNs = 0L

  /**
   * [measuredDeg] is the tilt by the accelerometer, [turnedDeg] what the gyro turned since the last
   * call (null = unknown: the measured tilt is taken as it is, as on a phone without a gyro).
   */
  fun update(timestampNs: Long, measuredDeg: Float, turnedDeg: Float?): Float {
    val dt = (timestampNs - lastNs) / 1e9f
    angleDeg = if (lastNs == 0L || turnedDeg == null || dt <= 0f || dt > MAX_GAP_SEC || kotlin.math.abs(measuredDeg - angleDeg - turnedDeg) > MAX_OFF_DEG) {
      measuredDeg
    } else {
      val moved = angleDeg + turnedDeg
      moved + (measuredDeg - moved) * (dt / (settleSec + dt))
    }
    lastNs = timestampNs
    return angleDeg
  }

  fun clear() {
    lastNs = 0L
  }

  private companion object {
    const val MAX_GAP_SEC = 0.5f
    /** No shaking looks like this: the phone was put down another way. */
    const val MAX_OFF_DEG = 45f
  }
}
