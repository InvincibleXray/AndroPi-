package io.github.invinciblexray.andropi.nav.transport

import io.github.invinciblexray.andropi.bridge.BridgeCodec
import io.github.invinciblexray.andropi.core.model.CommandedMotion
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.robot.transport.RobotTransport
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import kotlin.math.abs
import kotlin.math.sign

/**
 * Validating transport sender managing command sequencing, timestamping,
 * rate limiting, and keepalive heartbeats for the ESP32 rover chassis.
 *
 * Wire protocol (firmware protocol 1.1, see esp32_controller/README.md):
 * - Every non-zero motion command (manual and autonomous) goes out as ONE continuous
 *   `DRIVE{v, w, ttl_ms}` frame. The firmware does the differential wheel split, so arcs are
 *   no longer quantised into SET_SPEED + MOVE_FORWARD / TURN_LEFT zig-zags.
 * - While motion is non-zero the DRIVE is re-sent at least every [motionRefreshIntervalMs]
 *   even if identical, so the firmware's short per-command TTL ([driveTtlMs]) can stop the
 *   wheels on its own if the phone stalls.
 * - STOP / EMERGENCY_STOP / CLEAR_ESTOP / ping keep their legacy frames. Identical STOP and
 *   EMERGENCY_STOP stay rate-limited to [heartbeatIntervalMs] as before.
 */
class RoverCommandSender(
    val transport: RobotTransport,
    // Kept for constructor backward compatibility; motion pacing is governed by
    // motionRefreshIntervalMs (non-zero motion) and heartbeatIntervalMs (stop/idle).
    private val minCommandIntervalMs: Long = 100L,
    private val heartbeatIntervalMs: Long = 1_000L, // 1 Hz keepalive for the ESP32 comm watchdog
    private val onDiagnostic: (String) -> Unit = {},
    /** Max age of the last identical non-zero DRIVE before it is re-sent (must be well < [driveTtlMs]). */
    private val motionRefreshIntervalMs: Long = DEFAULT_MOTION_REFRESH_MS,
    /** TTL carried by each DRIVE frame; firmware clamps it to 100..1000 ms. */
    private val driveTtlMs: Int = BridgeCodec.DEFAULT_DRIVE_TTL_MS,
    /**
     * Lifetime of an automatic turn on the spot. The rover turns about 200 degrees a second; when the
     * link hangs it must not go on for the whole [driveTtlMs]. Manual turning is not changed.
     */
    private val autoTurnTtlMs: Int = 150,
) {
    private val mutex = Mutex()
    private var sequenceNumber: Long = 1L
    private var lastCommandSentMs: Long = 0L
    private var lastSentCommand: MotionCommand? = null
    private var lastWire: Pair<Float, Float>? = null

    /**
     * The duty from which the rover's motors really turn, for autonomous driving. Cheap gear motors do
     * nothing at the low duty of a slow command. [NO_DRIVE_MIN_PWM] sends every command as it is.
     * [trackWidthM] has to be the one the firmware splits the command with.
     */
    @Volatile var driveMinPwm: Int = NO_DRIVE_MIN_PWM
    @Volatile var trackWidthM: Float = DEFAULT_TRACK_M

    /**
     * (v, w) that makes the firmware give both wheels a duty between [driveMinPwm] and full, in the
     * same order as asked. Manual driving keeps its verified duties, and turning on the spot has its
     * own minimum in the firmware.
     */
    private fun liftedForMotors(c: MotionCommand, headingDeg: Float?, nowMs: Long): Pair<Float, Float> {
        if (abs(c.linearVelocityMps) < PIVOT_LINEAR_MPS || c.source.contains("MANUAL", ignoreCase = true)) {
            curve.reset()
            return c.linearVelocityMps to c.angularVelocityRadS
        }
        val both = bothDriving(c)
        val standing = curve.next(c.linearVelocityMps, c.angularVelocityRadS, headingDeg, nowMs, maxOf(abs(c.linearVelocityMps), NO_DRIVE_MIN_PWM / 255f) / trackWidthM)
        if (standing == CurveKeeper.Standing.NONE) return both
        // The other wheel keeps the speed it was given, but at least what turns it, and at most what the firmware turns.
        val isLeft = standing == CurveKeeper.Standing.LEFT
        val given = if (isLeft) both.first + both.second * trackWidthM / 2f else both.first - both.second * trackWidthM / 2f
        val least = driveMinPwm / 255f
        val wheel = sign(c.linearVelocityMps) * abs(given).coerceAtLeast(least).coerceAtMost(maxOf(least, MAX_TURN_RAD_S * trackWidthM)).coerceAtMost(1f)
        val turn = (if (isLeft) wheel else -wheel) / trackWidthM
        // A narrow rover would turn faster than allowed with one wheel alone.
        return if (abs(turn) > MAX_TURN_RAD_S) both else wheel / 2f to turn
    }

    private val curve = CurveKeeper()

    private fun bothDriving(c: MotionCommand): Pair<Float, Float> {
        val v = c.linearVelocityMps
        val w = c.angularVelocityRadS
        if (driveMinPwm <= NO_DRIVE_MIN_PWM) return v to w
        val min = driveMinPwm / 255f
        fun lift(wheel: Float) = if (abs(wheel) < STILL_WHEEL_MPS) 0f else sign(wheel) * (min + abs(wheel) * (1f - min))
        val left = lift(v - w * trackWidthM / 2f)
        val right = lift(v + w * trackWidthM / 2f)
        val lifted = (right - left) / trackWidthM
        val turn = lifted.coerceIn(-MAX_TURN_RAD_S, MAX_TURN_RAD_S)
        // The rover turns no faster than that. Taken from both wheels, neither would start any more (seen: it stood
        // until the drive was given up). So the wheel that has to do the work keeps its duty.
        val speed = when {
            turn == lifted -> (left + right) / 2f
            abs(left) >= abs(right) -> left + turn * trackWidthM / 2f
            else -> right - turn * trackWidthM / 2f
        }
        return speed.coerceIn(-1f, 1f) to turn
    }

    val currentSeq: Long get() = sequenceNumber

    /**
     * The last motion-relevant command that was actually written successfully to the
     * transport (DRIVE, STOP, EMERGENCY_STOP, failsafe STOP, CLEAR_ESTOP -> stop), with the
     * time it was written. Rate-limited skips and failed writes do NOT update it.
     *
     * This is COMMANDED motion, never measured motion (CONTEXT.md safety rule 3).
     * Null until the first successful write and after [reset] (link dropped -> unknown).
     */
    @Volatile
    var lastSentMotion: CommandedMotion? = null
        private set

    /**
     * Resets command sequencing and last sent command cache upon transport disconnect.
     */
    suspend fun reset() = mutex.withLock {
        lastCommandSentMs = 0L
        lastSentCommand = null
        lastWire = null
        curve.reset()
        lastSentMotion = null
    }

    /** Turning on the spot and going back by itself: on a broken link it must end at once. */
    private fun isShortLived(c: MotionCommand) = !c.emergencyStop && !c.source.contains("MANUAL", ignoreCase = true) &&
        (c.linearVelocityMps < 0.0f || c.linearVelocityMps == 0.0f && c.angularVelocityRadS != 0.0f)

    /**
     * Sends a validated [MotionCommand] across the transport with sequence number and timestamp.
     */
    suspend fun sendCommand(
        command: MotionCommand,
        nowMs: Long = System.currentTimeMillis(),
        force: Boolean = false,
        /** Where the rover points now by its gyro; null = unknown, then curves are not kept (see [CurveKeeper]). */
        headingDeg: Float? = null,
    ): Boolean = mutex.withLock {
        val isMotion = !command.emergencyStop &&
            !(command.linearVelocityMps == 0.0f && command.angularVelocityRadS == 0.0f)

        // Worked out for every command, also one that is not sent: it adds up the time in between.
        val wire = if (isMotion && isValidCommand(command)) liftedForMotors(command, headingDeg, nowMs) else null.also { curve.reset() }

        // Rate limit: skip redundant frames if the command is identical and recent.
        // - Non-zero motion: re-sent at least every motionRefreshIntervalMs so the firmware
        //   DRIVE TTL never expires while the app is still commanding motion.
        // - STOP / E-STOP: identical frames suppressed for heartbeatIntervalMs (unchanged).
        // State transitions (e.g. entering emergency stop or changing speed) are never identical
        // and transmit immediately.
        if (!force) {
            val elapsed = nowMs - lastCommandSentMs
            val isIdentical = lastSentCommand != null &&
                lastSentCommand?.emergencyStop == command.emergencyStop &&
                lastSentCommand?.linearVelocityMps == command.linearVelocityMps &&
                lastSentCommand?.angularVelocityRadS == command.angularVelocityRadS &&
                (headingDeg == null || lastWire == wire)
            val window = if (isShortLived(command)) minOf(motionRefreshIntervalMs, AUTO_TURN_REFRESH_MS) else if (isMotion) motionRefreshIntervalMs else heartbeatIntervalMs

            if (isIdentical && elapsed in 0 until window) {
                return true
            }
        }

        // Validate command parameters
        if (!isValidCommand(command)) {
            // Rejection failsafe: stop motors
            val stopJson = BridgeCodec.encodeCommand("STOP", 0.0f, sequenceNumber++, nowMs)
            val stopped = transmit("invalid-command-stop", stopJson, command)
            if (stopped) {
                lastCommandSentMs = nowMs
                lastSentCommand = MotionCommand.STOP
                lastSentMotion = CommandedMotion(0.0f, 0.0f, emergencyStop = false, sentAtMs = nowMs)
            }
            diagnose("REJECT source=${command.source} reason=invalid_motion_values linear=${command.linearVelocityMps} angular=${command.angularVelocityRadS}")
            return false
        }

        val success: Boolean

        if (command.emergencyStop) {
            val json = BridgeCodec.encodeCommand("EMERGENCY_STOP", 1.0f, sequenceNumber++, nowMs)
            success = transmit("emergency-stop", json, command)
        } else if (!isMotion) {
            val json = BridgeCodec.encodeCommand("STOP", 0.0f, sequenceNumber++, nowMs)
            success = transmit("stop", json, command)
        } else {
            // Active motion: one continuous DRIVE frame carrying both v and w.
            // Straight manual drive (w = 0) maps on the firmware through the same
            // applyMotion(v, 0) -> roundf(|v| / 1.0 * 255) as legacy MOVE_FORWARD, so the
            // physically verified Slow/Normal/Fast PWM 64/128/255 is unchanged.
            val (wireV, wireW) = wire ?: (command.linearVelocityMps to command.angularVelocityRadS)
            val json = BridgeCodec.encodeDrive(
                linearMps = wireV,
                angularRadS = wireW,
                ttlMs = if (isShortLived(command)) minOf(driveTtlMs, autoTurnTtlMs) else driveTtlMs,
                seq = sequenceNumber++,
                timestampMs = nowMs,
            )
            success = transmit("drive", json, command)
        }

        if (success) {
            lastCommandSentMs = nowMs
            lastSentCommand = command
            lastWire = wire
            lastSentMotion = CommandedMotion(
                linearMps = if (command.emergencyStop) 0.0f else command.linearVelocityMps,
                angularRadS = if (command.emergencyStop) 0.0f else command.angularVelocityRadS,
                emergencyStop = command.emergencyStop,
                sentAtMs = nowMs,
            )
        }
        return success
    }

    /**
     * Sends the runtime drive geometry to the firmware (`CONFIG` frame). The firmware does the
     * (v, w) -> wheel split for DRIVE, so its track width is the single source of truth; the
     * app's value comes from settings (physical track width still to be measured by operator).
     *
     * Values are validated against the firmware clamps (track 0.08..0.60 m, PWM 45..255);
     * out-of-range or non-finite input is rejected without transmitting.
     */
    suspend fun sendConfig(
        trackWidthM: Float,
        pivotMinPwm: Int,
        nowMs: Long = System.currentTimeMillis(),
    ): Boolean = mutex.withLock {
        if (trackWidthM.isNaN() || trackWidthM.isInfinite() ||
            trackWidthM !in MIN_TRACK_WIDTH_M..MAX_TRACK_WIDTH_M ||
            pivotMinPwm !in MIN_PIVOT_PWM..MAX_PIVOT_PWM
        ) {
            diagnose("REJECT config track_width=$trackWidthM pivot_min_pwm=$pivotMinPwm reason=out_of_range")
            return false
        }
        val json = BridgeCodec.encodeConfig(trackWidthM, pivotMinPwm, sequenceNumber++, nowMs)
        // CONFIG is not motion: it does not touch lastSentCommand / lastSentMotion, nor the
        // motion pacing clock (so it can never delay a DRIVE refresh).
        return transmit("config", json, MotionCommand.STOP.copy(source = "CONFIG"))
    }

    /** Asks the firmware (protocol 1.2) to send its CAPS line (sensor auto-detect report). */
    suspend fun requestCapabilities(): Boolean = mutex.withLock {
        transmit("get-caps", BridgeCodec.encodeGetCaps(), MotionCommand.STOP.copy(source = "GET_CAPS"))
    }

    /**
     * Turns an optional rover sensor ON/OFF (protocol 1.2 `SENSOR_ENABLE`). The firmware stores
     * the choice in NVS and answers with a fresh CAPS line. Not motion: pacing state untouched.
     */
    suspend fun sendSensorEnable(sensorId: String, on: Boolean): Boolean = mutex.withLock {
        if (!SENSOR_ID_PATTERN.matches(sensorId)) {
            diagnose("REJECT sensor_enable id=$sensorId reason=invalid_id")
            return false
        }
        transmit(
            "sensor-enable",
            BridgeCodec.encodeSensorEnable(sensorId, on),
            MotionCommand.STOP.copy(source = "SENSOR_ENABLE"),
        )
    }

    /**
     * Checks if a keepalive heartbeat is needed to keep the ESP32 comm watchdog fed.
     */
    suspend fun maybeSendHeartbeat(nowMs: Long = System.currentTimeMillis()): Boolean = mutex.withLock {
        if (nowMs - lastCommandSentMs >= heartbeatIntervalMs) {
            val pingJson = BridgeCodec.encodeCommand("ping", 0.0f, sequenceNumber++, nowMs)
            val ok = transmit("heartbeat", pingJson, MotionCommand.STOP)
            if (ok) lastCommandSentMs = nowMs
            return ok
        }
        return false
    }

    /**
     * Transmits an explicit CLEAR_ESTOP command to the ESP32 to release the firmware E-Stop latch.
     * The firmware also brakes the motors on CLEAR_ESTOP, so it is recorded as a stop.
     */
    suspend fun sendClearEstop(nowMs: Long = System.currentTimeMillis()): Boolean = mutex.withLock {
        val clearJson = BridgeCodec.encodeCommand("CLEAR_ESTOP", 0.0f, sequenceNumber++, nowMs)
        val ok = transmit("clear-estop", clearJson, MotionCommand.STOP)
        if (ok) {
            lastCommandSentMs = nowMs
            lastSentCommand = null
            lastSentMotion = CommandedMotion(0.0f, 0.0f, emergencyStop = false, sentAtMs = nowMs)
        }
        return ok
    }

    private fun isValidCommand(cmd: MotionCommand): Boolean {
        if (cmd.linearVelocityMps.isNaN() || cmd.linearVelocityMps.isInfinite()) return false
        if (cmd.angularVelocityRadS.isNaN() || cmd.angularVelocityRadS.isInfinite()) return false
        if (cmd.linearVelocityMps !in -1.0f..1.0f) return false
        if (cmd.angularVelocityRadS !in -2.0f..2.0f) return false
        return true
    }

    private suspend fun transmit(stage: String, payload: String, command: MotionCommand): Boolean {
        diagnose("TX stage=$stage source=${command.source} linear=${command.linearVelocityMps} angular=${command.angularVelocityRadS} payload=$payload")
        val sent = transport.sendRaw(payload)
        diagnose("TX_RESULT stage=$stage write_success=$sent")
        return sent
    }

    private fun diagnose(message: String) {
        runCatching { onDiagnostic(message) }
    }

    companion object {
        /** Between the wheels, unless the operator measured something else. */
        const val DEFAULT_TRACK_M = 0.20f
        /** The firmware turns no faster, whatever is asked. */
        private const val MAX_TURN_RAD_S = 2f
        /** 150 ms with a 10 Hz nav tick => an identical DRIVE goes out every 2nd tick (<= ~200 ms). */
        const val DEFAULT_MOTION_REFRESH_MS = 150L
        /** An automatic turn goes out on every 10 Hz tick, well inside its short lifetime. */
        const val AUTO_TURN_REFRESH_MS = 90L
        /** The firmware's own deadband: at this value nothing is changed. */
        const val NO_DRIVE_MIN_PWM = 45
        /** Below this forward speed the firmware turns on the spot (PIVOT_LINEAR_THRESHOLD_MPS). */
        private const val PIVOT_LINEAR_MPS = 0.05f
        private const val STILL_WHEEL_MPS = 0.02f
        const val MIN_TRACK_WIDTH_M = 0.08f
        const val MAX_TRACK_WIDTH_M = 0.60f
        const val MIN_PIVOT_PWM = 45
        const val MAX_PIVOT_PWM = 255
        private val SENSOR_ID_PATTERN = Regex("[a-z0-9_]{1,24}")
    }
}
