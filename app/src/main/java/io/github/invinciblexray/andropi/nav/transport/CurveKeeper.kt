package io.github.invinciblexray.andropi.nav.transport

/**
 * Makes the rover drive the curve that was asked for. No motor turns slowly: the firmware lifts every small duty to
 * the one that starts the motors, so the inner wheel of a slow curve ran as fast as the outer one and the rover went
 * nearly straight on, while the planner and the safety gate had looked at the curve (recorded: 0.83 rad/s asked,
 * 0.08 turned). So this adds up how far it should have turned, compares that with the gyro, and when it is
 * behind, the inner wheel stands for one command.
 *
 * It only says which wheel stands. That never makes the rover faster, and what was vetted stays what is aimed for.
 */
internal class CurveKeeper {
    enum class Standing { NONE, LEFT, RIGHT }

    private var atMs: Long? = null
    private var headingDeg = 0f
    private var askedRadS = 0f
    /** Turn still owed, left positive. */
    private var owedDeg = 0.0
    /** What the last command will turn; the heading does not show it yet. */
    private var onItsWayDeg = 0.0

    fun reset() {
        atMs = null
        owedDeg = 0.0
        onItsWayDeg = 0.0
    }

    /**
     * [headingDeg] is where the rover points now, or null when nobody knows: then both wheels drive.
     * [oneWheelRadS]: about how fast it turns while one wheel stands.
     */
    fun next(linearMps: Float, angularRadS: Float, headingDeg: Float?, nowMs: Long, oneWheelRadS: Float): Standing {
        if (headingDeg == null || !headingDeg.isFinite()) {
            reset()
            return Standing.NONE
        }
        val sinceMs = atMs?.let { nowMs - it }
        val turnedDeg = Math.IEEEremainder((headingDeg - this.headingDeg).toDouble(), 360.0)
        // After a pause, or when a place it knows again has moved the pose, there is nothing to make up for.
        if (sinceMs == null || sinceMs !in 0..MAX_GAP_MS || Math.abs(turnedDeg) > MAX_TURNED_DEG) reset()
        else owedDeg = (owedDeg + Math.toDegrees(askedRadS * sinceMs / 1000.0) - turnedDeg).coerceIn(-MAX_OWED_DEG, MAX_OWED_DEG)
        atMs = nowMs
        this.headingDeg = headingDeg
        askedRadS = angularRadS
        val stillOwedDeg = owedDeg - onItsWayDeg
        val pulseDeg = Math.toDegrees(oneWheelRadS * COMMAND_MS / 1000.0)
        onItsWayDeg = if (stillOwedDeg > BAND_DEG) pulseDeg else if (stillOwedDeg < -BAND_DEG) -pulseDeg else 0.0
        // Going ahead it turns left when the left wheel stands, going back when the right one does.
        return when {
            stillOwedDeg > BAND_DEG -> if (linearMps > 0f) Standing.LEFT else Standing.RIGHT
            stillOwedDeg < -BAND_DEG -> if (linearMps > 0f) Standing.RIGHT else Standing.LEFT
            else -> Standing.NONE
        }
    }

    companion object {
        /** So far off the asked heading nothing is done: half of what one command turns, or it would swing to and fro. */
        const val BAND_DEG = 2.5
        /** What a wheel that slips or is held owes is not made up for later in one swing. */
        const val MAX_OWED_DEG = 12.0
        const val MAX_GAP_MS = 400L
        private const val COMMAND_MS = 100.0
        private const val MAX_TURNED_DEG = 40.0
    }
}
