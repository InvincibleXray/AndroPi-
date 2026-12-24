package io.github.invinciblexray.andropi.nav.arbiter

import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.SafetyLevel
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.rust.Got
import io.github.invinciblexray.andropi.rust.NativeGate
import io.github.invinciblexray.andropi.rust.Sent

/**
 * Strict priority tiers for vehicle control commands.
 */
enum class CommandPriority {
    PRIORITY_1_HARDWARE_ESTOP,
    PRIORITY_2_SAFETY_FAULT,
    PRIORITY_3_COMMUNICATION_FAILURE,
    PRIORITY_4_MANUAL_EMERGENCY_OVERRIDE,
    PRIORITY_5_LOCALIZATION_FAILURE,
    PRIORITY_6_AUTONOMOUS_SAFETY_STOP,
    PRIORITY_7_AUTONOMOUS_MOTION,
    PRIORITY_8_IDLE,
}

/**
 * The single authoritative result of command arbitration.
 */
data class ArbitratedCommand(
    val command: MotionCommand,
    val activePriority: CommandPriority,
    val reason: String,
    val timestampMs: Long = System.currentTimeMillis(),
)

/**
 * Single authoritative multiplexer ensuring no lower-priority motion command
 * can ever override a higher-priority safety or fault state.
 *
 * Kotlin always decides. Rust ([NativeGate]) is asked for a second opinion when a motion may come out, and can
 * only make the result stricter.
 */
class CommandArbiter {
    /** Which command counts, the first that applies. The same order stands in `gate.rs`. */
    private enum class Choice(val isEstop: Boolean = false, val mayMove: Boolean = false) {
        HARDWARE_ESTOP(isEstop = true),
        SAFETY_FAULT(isEstop = true),
        COMM_FAILURE,
        MANUAL_ESTOP(isEstop = true),
        LOCALIZATION_LOST,
        MANUAL(mayMove = true),
        AUTONOMOUS_STOP,
        AUTONOMOUS(mayMove = true),
        IDLE,
    }

    private class Inputs(
        val hardwareEStop: Boolean,
        val safetyState: SafetyState,
        val isTransportConnected: Boolean,
        val localizationQuality: TrackingQuality,
        val manualEmergencyStop: Boolean,
        val manualCommand: MotionCommand?,
        val autonomousCommand: MotionCommand?,
        val nowMs: Long,
    ) {
        /** Manual teleop command if provided by operator. */
        val manual: MotionCommand? get() = manualCommand?.takeIf { it.source.contains("MANUAL", ignoreCase = true) }
    }

    /** [linearMps]: the forward speed that is left of the chosen command, 0 when none was chosen. */
    private data class Chosen(val choice: Choice, val linearMps: Float = 0f)

    fun arbitrate(
        hardwareEStop: Boolean,
        safetyState: SafetyState,
        isTransportConnected: Boolean,
        localizationQuality: TrackingQuality,
        manualEmergencyStop: Boolean,
        manualCommand: MotionCommand? = null,
        autonomousCommand: MotionCommand? = null,
        nowMs: Long = System.currentTimeMillis(),
    ): ArbitratedCommand {
        val inputs = Inputs(
            hardwareEStop, safetyState, isTransportConnected, localizationQuality, manualEmergencyStop, manualCommand, autonomousCommand, nowMs,
        )
        val own = choose(inputs)
        val result = commandFor(own, inputs)
        // Emergency stops and a lost link never wait for Rust.
        if (result.command.emergencyStop || manualEmergencyStop || !isTransportConnected || !NativeGate.isAvailable) return result
        val answer = NativeGate.ask { question(inputs) }
        if (answer.isLate) return if (own.choice.mayMove) standStill(NativeGate.LATE, false, nowMs) else result
        val other = chosenBy(answer.numbers ?: return result, inputs)
        if (other == own) return result
        NativeGate.differs("arbiter $own, Rust $other")
        // An answer without sense is none: Kotlin decided alone.
        if (other == null) return result
        val isOwnStricter = !own.choice.mayMove ||
            other.choice == own.choice && NativeGate.isWithin(own.linearMps, other.linearMps)
        return if (!other.choice.isEstop && isOwnStricter) result else standStill(NativeGate.DISAGREE, other.choice.isEstop, nowMs)
    }

    private fun choose(inputs: Inputs): Chosen {
        val safetyState = inputs.safetyState
        val manual = inputs.manual
        val autonomous = inputs.autonomousCommand
        return when {
            // 1. HARDWARE E-STOP
            inputs.hardwareEStop -> Chosen(Choice.HARDWARE_ESTOP)
            // 2. SAFETY FAULT (tilt, critical proximity, zero visibility)
            safetyState.level == SafetyLevel.EMERGENCY_STOP -> Chosen(Choice.SAFETY_FAULT)
            // 3. COMMUNICATION FAILURE
            !inputs.isTransportConnected -> Chosen(Choice.COMM_FAILURE)
            // 4. MANUAL EMERGENCY OVERRIDE. Before a lost place, which only gives a plain STOP: the rover has to latch it.
            inputs.manualEmergencyStop -> Chosen(Choice.MANUAL_ESTOP)
            // 5. LOCALIZATION FAILURE
            inputs.localizationQuality == TrackingQuality.LOST -> Chosen(Choice.LOCALIZATION_LOST)
            manual != null -> Chosen(Choice.MANUAL, limited(manual.linearVelocityMps, safetyState))
            // 6. AUTONOMOUS SAFETY STOP
            autonomous != null &&
                autonomous.linearVelocityMps == 0f &&
                autonomous.angularVelocityRadS == 0f &&
                autonomous.source != "IDLE" -> Chosen(Choice.AUTONOMOUS_STOP)
            // 7. AUTONOMOUS MOTION
            autonomous != null -> Chosen(Choice.AUTONOMOUS, limited(autonomous.linearVelocityMps, safetyState))
            // 8. IDLE
            else -> Chosen(Choice.IDLE)
        }
    }

    /** Directional proximity (forwardBlocked / forward cap) applies to manual too. */
    private fun limited(linearMps: Float, safetyState: SafetyState): Float = safetyState.limitForward(
        if (safetyState.level == SafetyLevel.CAUTION) linearMps.coerceIn(-safetyState.speedLimitMps, safetyState.speedLimitMps) else linearMps
    )

    private fun commandFor(chosen: Chosen, inputs: Inputs): ArbitratedCommand {
        val nowMs = inputs.nowMs
        val atNs = nowMs * 1_000_000L
        fun stop(source: String) = MotionCommand.STOP.copy(source = source, timestampNs = atNs)
        fun estop(source: String) = MotionCommand.EMERGENCY_STOP.copy(source = source, timestampNs = atNs)
        return when (chosen.choice) {
            Choice.HARDWARE_ESTOP -> ArbitratedCommand(
                estop("HARDWARE_ESTOP"), CommandPriority.PRIORITY_1_HARDWARE_ESTOP, "Hardware E-Stop button active on chassis", nowMs,
            )
            Choice.SAFETY_FAULT -> ArbitratedCommand(
                estop("SAFETY_FAULT"), CommandPriority.PRIORITY_2_SAFETY_FAULT,
                inputs.safetyState.reasons.firstOrNull() ?: "Critical safety limit breached", nowMs,
            )
            Choice.COMM_FAILURE -> ArbitratedCommand(
                stop("COMM_FAILURE"), CommandPriority.PRIORITY_3_COMMUNICATION_FAILURE, "ESP32 transport link disconnected", nowMs,
            )
            Choice.LOCALIZATION_LOST -> ArbitratedCommand(
                stop("LOCALIZATION_LOST"), CommandPriority.PRIORITY_5_LOCALIZATION_FAILURE, "Visual-inertial tracking quality is LOST", nowMs,
            )
            Choice.MANUAL_ESTOP -> ArbitratedCommand(
                estop("MANUAL_ESTOP"), CommandPriority.PRIORITY_4_MANUAL_EMERGENCY_OVERRIDE, "Operator manual emergency stop triggered", nowMs,
            )
            Choice.MANUAL -> ArbitratedCommand(
                inputs.manual!!.copy(linearVelocityMps = chosen.linearMps, timestampNs = atNs),
                CommandPriority.PRIORITY_7_AUTONOMOUS_MOTION, "Manual teleoperation command accepted", nowMs,
            )
            Choice.AUTONOMOUS_STOP -> ArbitratedCommand(
                inputs.autonomousCommand!!.copy(timestampNs = atNs),
                CommandPriority.PRIORITY_6_AUTONOMOUS_SAFETY_STOP, "Autonomous stop: ${inputs.autonomousCommand.source}", nowMs,
            )
            Choice.AUTONOMOUS -> ArbitratedCommand(
                inputs.autonomousCommand!!.copy(linearVelocityMps = chosen.linearMps, timestampNs = atNs),
                CommandPriority.PRIORITY_7_AUTONOMOUS_MOTION, "Autonomous navigation command accepted", nowMs,
            )
            Choice.IDLE -> ArbitratedCommand(stop("IDLE"), CommandPriority.PRIORITY_8_IDLE, "System idle; no motion active", nowMs)
        }
    }

    private fun standStill(reason: String, isEstop: Boolean, nowMs: Long) = ArbitratedCommand(
        (if (isEstop) MotionCommand.EMERGENCY_STOP else MotionCommand.STOP).copy(source = NativeGate.SOURCE, timestampNs = nowMs * 1_000_000L),
        CommandPriority.PRIORITY_2_SAFETY_FAULT, reason, nowMs,
    )

    /** The numbers in the order of `arbitrate` in `gate.rs`. */
    private fun question(inputs: Inputs): NativeGate.Question {
        val autonomous = inputs.autonomousCommand
        val numbers = Sent().put(inputs.hardwareEStop).put(inputs.safetyState.level == SafetyLevel.EMERGENCY_STOP)
            .put(inputs.isTransportConnected).put(inputs.localizationQuality == TrackingQuality.LOST).put(inputs.manualEmergencyStop)
            .maybe(inputs.manual?.linearVelocityMps)
            .put(autonomous != null).put(autonomous?.linearVelocityMps ?: 0f).put(autonomous?.angularVelocityRadS ?: 0f).put(autonomous?.source == "IDLE")
        NativeGate.putLimits(numbers, inputs.safetyState)
        return NativeGate.Question(numbers.numbers(), answerSize = 2)
    }

    /** Null when no such choice exists here. */
    private fun chosenBy(numbers: DoubleArray, inputs: Inputs): Chosen? {
        val got = Got(numbers)
        val choice = Choice.entries.getOrNull(got.int()) ?: return null
        if (choice == Choice.MANUAL && inputs.manual == null) return null
        if ((choice == Choice.AUTONOMOUS || choice == Choice.AUTONOMOUS_STOP) && inputs.autonomousCommand == null) return null
        return Chosen(choice, got.float())
    }

    /** For the comparison: what Kotlin says, and whether Rust says the same, emergency stops and lost links included. */
    internal fun compareWithRust(
        hardwareEStop: Boolean, safetyState: SafetyState, isTransportConnected: Boolean, localizationQuality: TrackingQuality,
        manualEmergencyStop: Boolean, manualCommand: MotionCommand?, autonomousCommand: MotionCommand?, nowMs: Long,
    ): Pair<ArbitratedCommand, Boolean> {
        val inputs = Inputs(
            hardwareEStop, safetyState, isTransportConnected, localizationQuality, manualEmergencyStop, manualCommand, autonomousCommand, nowMs,
        )
        val own = choose(inputs)
        val question = question(inputs)
        val numbers = NativeGate.answerNow(question)?.takeIf { NativeGate.isUsable(it, question) }
        return commandFor(own, inputs) to (numbers != null && chosenBy(numbers, inputs) == own)
    }
}
