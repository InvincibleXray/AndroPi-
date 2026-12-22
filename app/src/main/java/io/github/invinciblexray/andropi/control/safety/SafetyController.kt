package io.github.invinciblexray.andropi.control.safety

import io.github.invinciblexray.andropi.core.Units
import io.github.invinciblexray.andropi.core.config.RoverBrainConfig
import io.github.invinciblexray.andropi.core.model.Esp32SensorState
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.PhoneSensorState
import io.github.invinciblexray.andropi.core.model.SafetyLevel
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.robot.transport.RobotTransport
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlin.math.abs

/**
 * Deterministic Safety Controller (The Ultimate Hardware Gatekeeper).
 *
 * Rules:
 * 1. Neither UI nor AI components may ever command the hardware transport directly.
 * 2. Every [MotionCommand] MUST pass through [dispatchCommand].
 * 3. If chassis tilt > maxTiltDeg (25°), stale telemetry or link is disconnected: THE CONTROLLER
 *    OVERRIDES MOTOR COMMANDS TO EMERGENCY STOP. Visibility < minVisibility (0.10) stops all motion
 *    at once (one picture can be blurred by turning) and is an EMERGENCY STOP after
 *    [BLIND_ESTOP_MS] without a clear picture.
 * 4. Range-sensor proximity is DIRECTIONAL, never an E-stop (an E-stop would also block reverse
 *    and deadlock the rover at a wall):
 *    - front range (ultrasonic front / ToF front) < eStopDistanceM → forward motion blocked,
 *      reverse and turn-in-place allowed;
 *    - side range < eStopDistanceM → forward speed capped to [SIDE_CLOSE_FORWARD_LIMIT_MPS];
 *    - any range < slowDownDistanceM → CAUTION speed clamp.
 */
class SafetyController(
    val transport: RobotTransport,
    val config: RoverBrainConfig = RoverBrainConfig(),
) {
    private val _safetyState = MutableStateFlow(SafetyState.NOMINAL)
    val safetyState: StateFlow<SafetyState> = _safetyState.asStateFlow()

    /** Since when no picture was clear enough to drive; null while the last one was. */
    private var blindSinceMs: Long? = null

    /**
     * Deterministic evaluation function, completely unit-testable on standard JVM. The only thing it
     * remembers is since when the camera sees nothing.
     */
    @Synchronized
    fun evaluate(
        esp32: Esp32SensorState?,
        phone: PhoneSensorState?,
        visibilityScore: Float?,
        isTransportConnected: Boolean,
        nowMs: Long = System.currentTimeMillis(),
    ): SafetyState {
        val reasons = mutableListOf<String>()
        var level = SafetyLevel.NOMINAL
        var speedLimit = 1.0f
        var forwardBlocked = false
        var forwardSpeedLimit = Float.MAX_VALUE
        var holdStill = false

        var emergencyReasons = 0
        fun escalate(newLevel: SafetyLevel, reason: String) {
            if (newLevel == SafetyLevel.EMERGENCY_STOP) emergencyReasons++
            if (newLevel.ordinal > level.ordinal) level = newLevel
            reasons.add(reason)
        }

        // 1. Transport Link Integrity
        if (!isTransportConnected) {
            escalate(SafetyLevel.EMERGENCY_STOP, "Robot transport link is disconnected")
        }

        // 2. Telemetry Freshness Validation
        // ESP32 streams at 10 Hz (100 ms interval). config.heartbeatTimeoutMs is 1,000 ms.
        // If telemetry is older than 1,000 ms (or invalid/future timestamp > 1,000 ms ahead),
        // reject external sensor values and force Emergency Stop while transport is active.
        val maxTelemetryAgeMs = config.heartbeatTimeoutMs
        val isEsp32Stale = if (esp32 != null) {
            val ageMs = nowMs - esp32.timestampMs
            ageMs > maxTelemetryAgeMs || ageMs < -1_000L
        } else {
            false
        }

        if (isEsp32Stale && isTransportConnected) {
            val ageMs = nowMs - esp32!!.timestampMs
            escalate(
                SafetyLevel.EMERGENCY_STOP,
                "ESP32 telemetry is stale (${ageMs} ms > ${maxTelemetryAgeMs} ms threshold)",
            )
        }

        // 3. Honor an asserted ESP32 E-stop bit when its telemetry is fresh.
        if (!isEsp32Stale && esp32?.hardwareEStop == true) {
            escalate(SafetyLevel.EMERGENCY_STOP, "ESP32 emergency stop is active")
        }

        // 4. Proximity Obstacle Distances (only evaluated if telemetry is fresh). Directional:
        //    a close obstacle blocks motion TOWARD it, never the escape (reverse / turn).
        val minObstacle = if (!isEsp32Stale) esp32?.minObstacleM else null
        val frontRange = if (!isEsp32Stale) listOfNotNull(esp32?.ultrasonicFrontM, esp32?.tofFrontM).minOrNull() else null
        val sideRange = if (!isEsp32Stale) listOfNotNull(esp32?.ultrasonicLeftM, esp32?.ultrasonicRightM).minOrNull() else null
        if (frontRange != null && frontRange < config.eStopDistanceM) {
            escalate(
                SafetyLevel.CAUTION,
                "Obstacle critical proximity ahead: ${"%.2f".format(frontRange)} m < ${config.eStopDistanceM} m " +
                    "(forward blocked, reverse/turn allowed)",
            )
            forwardBlocked = true
        }
        if (sideRange != null && sideRange < config.eStopDistanceM) {
            escalate(
                SafetyLevel.CAUTION,
                "Obstacle critical proximity at side: ${"%.2f".format(sideRange)} m < ${config.eStopDistanceM} m " +
                    "(forward capped to $SIDE_CLOSE_FORWARD_LIMIT_MPS m/s)",
            )
            forwardSpeedLimit = minOf(forwardSpeedLimit, SIDE_CLOSE_FORWARD_LIMIT_MPS)
        }
        if (minObstacle != null && minObstacle < config.slowDownDistanceM) {
            escalate(
                SafetyLevel.CAUTION,
                "Obstacle caution proximity: ${"%.2f".format(minObstacle)} m < ${config.slowDownDistanceM} m",
            )
            speedLimit = speedLimit.coerceAtMost(0.35f)
        }

        // 5. Vehicle Tilt Angles (rollover protection; fresh ESP32 preferred, phone IMU fallback)
        val pitch = (if (!isEsp32Stale) esp32?.chassisImuPitchDeg else null) ?: phone?.imu?.pitchDeg
        val roll = (if (!isEsp32Stale) esp32?.chassisImuRollDeg else null) ?: phone?.imu?.rollDeg
        if (pitch != null && roll != null) {
            val tilt = Units.tiltDeg(pitch, roll)
            if (tilt > config.maxTiltDeg) {
                escalate(
                    SafetyLevel.EMERGENCY_STOP,
                    "Excessive vehicle tilt: ${"%.1f".format(tilt)}° > ${config.maxTiltDeg}° (rollover hazard)",
                )
            }
        }

        // 6. Environmental Visibility
        if (visibilityScore != null && visibilityScore < config.minVisibilityScore) {
            val since = blindSinceMs?.takeIf { it <= nowMs } ?: nowMs
            blindSinceMs = since
            val score = "${"%.2f".format(visibilityScore)} < ${config.minVisibilityScore}"
            if (nowMs - since >= BLIND_ESTOP_MS) {
                escalate(SafetyLevel.EMERGENCY_STOP, "Zero atmospheric visibility score: $score")
            } else {
                holdStill = true
                speedLimit = 0f
                escalate(SafetyLevel.CAUTION, "Picture not clear (visibility $score): holding still until it is")
            }
        } else {
            blindSinceMs = null
        }

        val verdict = SafetyState(
            level = level,
            isEmergencyStop = (level == SafetyLevel.EMERGENCY_STOP),
            speedLimitMps = if (level == SafetyLevel.EMERGENCY_STOP) 0.0f else speedLimit,
            reasons = reasons,
            minObstacleDistanceM = minObstacle,
            evaluatedAtMs = nowMs,
            telemetryTimestampMs = esp32?.timestampMs?.takeUnless { isEsp32Stale },
            onlyTelemetryStale = isEsp32Stale && isTransportConnected && emergencyReasons == 1 && !holdStill,
            firmwareEstopLatched = esp32?.firmwareEstopLatched?.takeUnless { isEsp32Stale || !isTransportConnected },
            forwardBlocked = forwardBlocked,
            forwardSpeedLimitMps = forwardSpeedLimit,
            holdStill = holdStill,
        )

        _safetyState.value = verdict
        return verdict
    }

    /**
     * Vets and dispatches a proposed motion command through the safety policy gate.
     */
    suspend fun dispatchCommand(
        proposed: MotionCommand,
        esp32: Esp32SensorState? = null,
        phone: PhoneSensorState? = null,
        visibilityScore: Float? = null,
    ): Boolean {
        val verdict = evaluate(
            esp32 = esp32,
            phone = phone,
            visibilityScore = visibilityScore,
            isTransportConnected = transport.status.value.isConnected,
        )

        val safeCommand = when (verdict.level) {
            SafetyLevel.EMERGENCY_STOP -> {
                MotionCommand.EMERGENCY_STOP.copy(source = "SAFETY_GATE_ESTOP")
            }
            SafetyLevel.CAUTION -> if (verdict.holdStill) MotionCommand.STOP.copy(source = "SAFETY_GATE_HOLD") else {
                // Clamp forward velocity to safety speed limit
                val clampedLinear = proposed.linearVelocityMps.coerceIn(-verdict.speedLimitMps, verdict.speedLimitMps)
                proposed.copy(linearVelocityMps = verdict.limitForward(clampedLinear))
            }
            SafetyLevel.NOMINAL -> {
                proposed
            }
        }

        return transport.sendCommand(safeCommand)
    }

    /** Forces an unconditional emergency stop on the hardware transport. */
    suspend fun emergencyStop(): Boolean {
        _safetyState.value = SafetyState(
            level = SafetyLevel.EMERGENCY_STOP,
            isEmergencyStop = true,
            speedLimitMps = 0.0f,
            reasons = listOf("Manual / Software emergency stop invoked"),
        )
        return transport.sendCommand(MotionCommand.EMERGENCY_STOP)
    }

    companion object {
        /** Forward speed cap while a side range sensor reports an obstacle closer than eStopDistanceM. */
        const val SIDE_CLOSE_FORWARD_LIMIT_MPS = 0.15f

        /** The rover stands still from the first unclear picture; this long without a clear one is an E-stop. */
        const val BLIND_ESTOP_MS = 1_000L
    }
}

