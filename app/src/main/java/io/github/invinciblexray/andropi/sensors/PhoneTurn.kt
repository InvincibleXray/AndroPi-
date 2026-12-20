package io.github.invinciblexray.andropi.sensors

import kotlin.math.abs

/**
 * Which way round the phone is held, from gravity: 0 = upright, 90 = landscape with its top to the
 * left (seen from the screen), 180 = upside down, 270 = landscape with its top to the right.
 *
 * Android does not tell an app when a phone goes from one landscape to the other, so the rotation
 * that comes with a camera picture can be the one from when the camera was started.
 */
class PhoneTurn {
    @Volatile
    var degrees: Int? = null
        private set
    private var candidate: Int? = null
    private var sinceNs = 0L

    /** [ax], [ay]: accelerometer along the short and the long edge (m/s²), gravity included. */
    fun add(ax: Float, ay: Float, timeNs: Long) {
        val seen = when {
            abs(ax) > MIN_MPS2 && abs(ax) > abs(ay) -> if (ax > 0) 90 else 270
            abs(ay) > MIN_MPS2 && abs(ay) > abs(ax) -> if (ay > 0) 0 else 180
            else -> null // lying flat, or thrown about: says nothing
        }
        if (seen != candidate) {
            candidate = seen
            sinceNs = timeNs
        }
        // The first look counts at once; after that a bump of the rover must not turn the picture.
        if (seen != null && (degrees == null || timeNs - sinceNs >= SETTLE_NS)) degrees = seen
    }

    fun clear() {
        degrees = null
        candidate = null
    }

    private companion object {
        const val MIN_MPS2 = 5.0f
        const val SETTLE_NS = 500_000_000L
    }
}
