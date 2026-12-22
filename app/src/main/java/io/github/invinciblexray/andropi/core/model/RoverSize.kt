package io.github.invinciblexray.andropi.core.model

import kotlin.math.hypot

/**
 * Outline of the rover seen from above, wheels and phone included. Every distance it keeps from things
 * comes from here. The default is on the large side, for a rover nobody has measured.
 */
data class RoverSize(val widthM: Float = DEFAULT_WIDTH_M, val lengthM: Float = DEFAULT_LENGTH_M) {
    /** Something remembered nearer than this to the line it drives on is in the way. */
    val halfWidthM: Float get() = widthM / 2 + PLACE_ERROR_M

    /** Planned ways keep this far from things: a corner of the rover when it turns, and 5 cm for cutting corners. */
    val clearanceM: Float get() = hypot(widthM / 2, lengthM / 2) + 0.055f

    companion object {
        const val DEFAULT_WIDTH_M = 0.35f
        const val DEFAULT_LENGTH_M = 0.45f
        const val MIN_M = 0.10f
        const val MAX_M = 0.80f
        /** Things are remembered about this far from where they stand (simulator, lens position known). */
        const val PLACE_ERROR_M = 0.03f

        fun sanitize(m: Float, default: Float): Float = if (m.isFinite()) m.coerceIn(MIN_M, MAX_M) else default
    }
}
