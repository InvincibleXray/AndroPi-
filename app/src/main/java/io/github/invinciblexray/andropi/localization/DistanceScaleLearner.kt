package io.github.invinciblexray.andropi.localization

import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin

/**
 * Compares the distance the camera measured on the floor with what a range sensor at the front says,
 * while the rover drives straight at something. A camera that sits higher or lower than told makes
 * every distance wrong by the same factor.
 */
class DistanceScaleLearner {
    private class Reading(val x: Float, val y: Float, val yawDeg: Float, val rangeM: Float)

    private val ratios = ArrayDeque<Float>()
    private var first: Reading? = null
    private var last: Reading? = null

    @Synchronized
    fun add(pose: LocalPose, rangeM: Float?) {
        val now = if (rangeM != null && rangeM in MIN_RANGE_M..MAX_RANGE_M && pose.trackingState == TrackingQuality.TRACKING) {
            Reading(pose.xM, pose.yM, pose.yawDeg, rangeM)
        } else null
        val from = first
        val before = last
        last = now
        if (now == null || from == null || before == null || abs(Math.IEEEremainder((now.yawDeg - from.yawDeg).toDouble(), 360.0)) > MAX_TURN_DEG) {
            first = now
            return
        }
        // Another thing came before the sensor, or something moved.
        if (abs((before.rangeM - now.rangeM) - driven(before, now)) > MAX_JUMP_M) {
            first = now
            return
        }
        val driven = driven(from, now)
        if (driven < MIN_DRIVEN_M) return
        ratios.addLast((from.rangeM - now.rangeM) / driven)
        if (ratios.size > MAX_STRETCHES) ratios.removeFirst()
        first = now
    }

    private fun driven(a: Reading, b: Reading): Float {
        val yaw = Math.toRadians(a.yawDeg.toDouble())
        return ((b.x - a.x) * cos(yaw) + (b.y - a.y) * sin(yaw)).toFloat()
    }

    /** True distance divided by measured distance; null while too little was seen or the stretches disagree. */
    @get:Synchronized
    val scale: Float?
        get() {
            if (ratios.size < MIN_STRETCHES) return null
            val sorted = ratios.sorted()
            val middle = sorted[sorted.size / 2]
            val agreeing = sorted.count { abs(it - middle) <= MAX_SPREAD }
            return middle.takeIf { it in 0.6f..1.6f && agreeing * 4 >= sorted.size * 3 }
        }

    @Synchronized
    fun clear() {
        ratios.clear()
        first = null
        last = null
    }

    companion object {
        const val MIN_STRETCHES = 4
        private const val MAX_STRETCHES = 40
        /** Long enough that a centimetre more or less on the sensor is a few percent. */
        const val MIN_DRIVEN_M = 0.20f
        private const val MIN_RANGE_M = 0.10f
        private const val MAX_RANGE_M = 2.0f
        private const val MAX_TURN_DEG = 3.0
        private const val MAX_JUMP_M = 0.06f
        private const val MAX_SPREAD = 0.10f
    }
}
