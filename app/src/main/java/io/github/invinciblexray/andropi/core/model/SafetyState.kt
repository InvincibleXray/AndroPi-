package io.github.invinciblexray.andropi.core.model

/**
 * Deterministic safety clearance levels.
 */
enum class SafetyLevel {
    /** All safety metrics well within green thresholds. Full speed permitted. */
    NOMINAL,
    /** Approaching obstacle boundary, moderate tilt, or low visibility. Speed reduced. */
    CAUTION,
    /** Critical obstacle proximity (<0.5m), extreme tilt (>25°), or lost transport heartbeat. Full halt. */
    EMERGENCY_STOP,
}

/**
 * Evaluated safety verdict from the deterministic SafetyController.
 */
data class SafetyState(
    val level: SafetyLevel = SafetyLevel.NOMINAL,
    val isEmergencyStop: Boolean = false,
    val speedLimitMps: Float = 1.0f,
    val reasons: List<String> = emptyList(),
    val minObstacleDistanceM: Float? = null,
    val evaluatedAtMs: Long = System.currentTimeMillis(),
    val telemetryTimestampMs: Long? = null,
    /** Rover's own E-stop latch from fresh telemetry; null = not known (no link, no or stale telemetry). */
    val firmwareEstopLatched: Boolean? = null,
    /** True when missing fresh telemetry is the only reason for the E-stop (e.g. right after connecting). */
    val onlyTelemetryStale: Boolean = false,
    /**
     * Directional proximity stop: an obstacle is close IN FRONT, so forward motion (v > 0) is
     * blocked while reverse and turn-in-place stay allowed (the rover can back away). This is
     * deliberately NOT an emergency stop: an E-stop would also block reverse (deadlock at a wall).
     */
    val forwardBlocked: Boolean = false,
    /** Extra cap for forward speed only (e.g. side obstacle very close). */
    val forwardSpeedLimitMps: Float = Float.MAX_VALUE,
    /**
     * Nothing may move right now, turning and reversing included, but it is not an emergency (yet):
     * the goal stays, and driving goes on when the cause is gone.
     */
    val holdStill: Boolean = false,
) {
    /** Applies the directional forward limits; never changes reverse or angular motion. */
    fun limitForward(linearMps: Float): Float {
        if (linearMps <= 0f) return linearMps
        if (forwardBlocked) return 0f
        return minOf(linearMps, forwardSpeedLimitMps)
    }

    companion object {
        val NOMINAL = SafetyState(
            level = SafetyLevel.NOMINAL,
            isEmergencyStop = false,
            speedLimitMps = 1.0f,
            reasons = emptyList(),
        )
    }
}

