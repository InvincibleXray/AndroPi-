package io.github.invinciblexray.andropi.nav.control

import io.github.invinciblexray.andropi.core.model.MotionCommand
import kotlin.math.abs
import kotlin.math.roundToInt

/**
 * Turns on the spot in short timed steps, pausing until the heading settles.
 * The rover turns near 200 deg/s regardless of requested rate, coasts after stop,
 * and reports yaw late; learning each side's step size avoids overshoots and long pauses.
 */
class TurnSteps {
    private enum class Side(val label: String, val sign: Double) { LEFT("left", 1.0), RIGHT("right", -1.0) }

    private class SampleWindow {
        private val samples = DoubleArray(SAMPLE_WINDOW)
        private var head = 0
        private var size = 0

        fun add(value: Double) {
            samples[head] = value
            head = (head + 1) % SAMPLE_WINDOW
            if (size < SAMPLE_WINDOW) size++
        }

        // Median resists occasional extra ticks caused by control-loop jitter.
        fun median(): Double? {
            if (size < MIN_SAMPLES) return null
            val sorted = samples.copyOf(size).apply { sort() }
            val mid = size / 2
            return if (size % 2 == 1) sorted[mid] else (sorted[mid - 1] + sorted[mid]) / 2.0
        }

        fun reset() { head = 0; size = 0 }
    }

    private class SideState {
        private val windows = Array(TURN_MAX_TICKS) { SampleWindow() }
        var fallbackTicks = 1
        fun record(ticks: Int, turnedDeg: Double) = windows[ticks - 1].add(turnedDeg)
        fun learnedDeg(ticks: Int): Double? = windows[ticks - 1].median()
        fun format(label: String): String? = (1..TURN_MAX_TICKS).mapNotNull { t -> learnedDeg(t)?.let { "$t:${it.roundToInt()}" } }
            .takeIf { it.isNotEmpty() }?.let { "$label ${it.joinToString(" ")}" }
        fun reset() { windows.forEach { it.reset() }; fallbackTicks = 1 }
    }

    private val sides = Array(Side.entries.size) { SideState() }
    private var lastCallMs: Long? = null
    private var prevPoseMs: Long? = null
    private var prevPoseYawDeg = 0f
    private var lastPoseMs: Long? = null
    private var lastPoseYawDeg = 0f
    private var activeSide: Side? = null
    private var activeTicks = 1
    private var activeStartMs: Long? = null
    private var activeStartYawDeg = 0f
    private var activeStartPoseMs: Long? = null
    private var activePauseStartMs: Long? = null
    private var activeLearn = false
    private var lastStepHadPose = true

    /** Learned step sizes per side for logging, e.g. `"left 1:12 2:25, right 1:11"`. */
    val learned: String
        get() = Side.entries.mapNotNull { sides[it.ordinal].format(it.label) }.joinToString(", ")

    /** Clears all learned step sizes, pending step state, and cached pose history. */
    fun forget() {
        sides.forEach { it.reset() }; lastCallMs = null; clearPoseHistory(); clearActiveStep(); lastStepHadPose = true
    }

    /**
     * Passes non-spot-turn commands unchanged (ending any step under way),
     * returns [command] verbatim during the step, and afterwards stops with
     * source `TURN_PAUSE` until yaw settles or [TURN_PAUSE_MS] elapses.
     */
    fun next(command: MotionCommand?, errorDeg: Double?, yawDeg: Float, poseMs: Long, nowMs: Long): MotionCommand? {
        val hadActive = activeSide != null
        val prevCall = lastCallMs
        val timeBroken = prevCall != null && (nowMs < prevCall || (nowMs - prevCall) !in 0L..MAX_CALL_GAP_MS)
        lastCallMs = nowMs
        if (timeBroken) { clearActiveStep(); clearPoseHistory() }
        val interruptedByTime = timeBroken && hadActive
        val yawValid = yawDeg.isFinite()
        updatePose(yawDeg, yawValid, poseMs)
        if (command == null || command.linearVelocityMps != 0f ||
            command.angularVelocityRadS == 0f || !command.angularVelocityRadS.isFinite()
        ) {
            clearActiveStep(); lastStepHadPose = true; return command
        }
        val side = if (command.angularVelocityRadS > 0f) Side.LEFT else Side.RIGHT
        val interruptedBySide = activeSide != null && activeSide != side
        if (interruptedBySide) clearActiveStep()
        val stepStart = activeStartMs
        if (activeSide == null || stepStart == null) {
            startStep(side, errorDeg, yawDeg, yawValid, nowMs, !interruptedByTime && lastStepHadPose, !interruptedByTime && !interruptedBySide && yawValid)
            return command
        }
        val pauseStart = activePauseStartMs
        if (pauseStart == null) {
            // Negative elapsed time also ends the step so a command can never run forever.
            if (nowMs - stepStart in 0L until stepDurationMs(activeTicks)) return command
            activePauseStartMs = nowMs
            return pauseCommand(nowMs)
        }
        if (nowMs - pauseStart in 0L until TURN_PAUSE_MS && !isSettled(pauseStart, nowMs)) return pauseCommand(nowMs)
        finishStep(yawDeg, yawValid)
        startStep(side, errorDeg, yawDeg, yawValid, nowMs, lastStepHadPose, yawValid)
        return command
    }

    private fun updatePose(yawDeg: Float, yawValid: Boolean, poseMs: Long) {
        val curMs = lastPoseMs
        // Keep the active step timer running on NaN so pauses finish on time.
        if (!yawValid || (curMs != null && poseMs < curMs)) {
            if (activeSide != null) activeLearn = false
            clearPoseHistory()
        }
        if (!yawValid) return
        val latestMs = lastPoseMs
        if (latestMs == null || poseMs > latestMs) {
            prevPoseMs = latestMs; prevPoseYawDeg = lastPoseYawDeg
            lastPoseMs = poseMs; lastPoseYawDeg = yawDeg
        }
    }

    private fun startStep(
        side: Side, errorDeg: Double?, yawDeg: Float, yawValid: Boolean,
        nowMs: Long, useLearned: Boolean, allowLearn: Boolean,
    ) {
        activeSide = side; activeTicks = chooseTicks(sides[side.ordinal], errorDeg, useLearned && yawValid)
        activeStartMs = nowMs; activeStartYawDeg = if (yawValid) yawDeg else 0f
        activeStartPoseMs = if (yawValid) lastPoseMs else null; activePauseStartMs = null; activeLearn = allowLearn
    }

    private fun finishStep(yawDeg: Float, yawValid: Boolean) {
        val side = activeSide ?: return
        val startPoseMs = activeStartPoseMs
        val endPoseMs = lastPoseMs
        val poseAdvanced = startPoseMs != null && endPoseMs != null && endPoseMs > startPoseMs
        lastStepHadPose = poseAdvanced
        if (!activeLearn || !yawValid || !poseAdvanced) return
        val signedTurn = angleDiffDeg(yawDeg, activeStartYawDeg) * side.sign
        if (!signedTurn.isFinite() || signedTurn !in 0.0..MAX_VALID_TURN_DEG) return
        val state = sides[side.ordinal]
        if (state.learnedDeg(activeTicks) == null) {
            if (signedTurn < TURN_TOO_LITTLE_DEG) state.fallbackTicks = minOf(state.fallbackTicks + 1, TURN_MAX_TICKS)
            else if (signedTurn > TURN_TOO_MUCH_DEG) state.fallbackTicks = maxOf(state.fallbackTicks - 1, 1)
        }
        if (signedTurn >= MIN_VALID_TURN_DEG) state.record(activeTicks, signedTurn)
    }

    private fun chooseTicks(state: SideState, errorDeg: Double?, useLearned: Boolean): Int {
        if (!useLearned || errorDeg == null || !errorDeg.isFinite()) return state.fallbackTicks
        val absError = abs(errorDeg)
        var highestLearned: Int? = null
        var bestFit: Int? = null
        for (ticks in TURN_MAX_TICKS downTo 1) {
            val deg = state.learnedDeg(ticks) ?: continue
            if (highestLearned == null) highestLearned = ticks
            if (bestFit == null && deg <= absError + ERROR_MARGIN_DEG) bestFit = ticks
        }
        if (highestLearned == null) return state.fallbackTicks
        // Try one tick longer once the current length is known and ample angle remains.
        if (highestLearned < TURN_MAX_TICKS) {
            val base = state.learnedDeg(highestLearned)!!
            val probe = highestLearned + 1
            if (absError >= maxOf(base * ((probe + 0.5) / highestLearned), base + PROBE_MARGIN_DEG)) return probe
        }
        return bestFit ?: 1
    }

    private fun isSettled(pauseStartMs: Long, nowMs: Long): Boolean {
        val curMs = lastPoseMs ?: return false
        val oldMs = prevPoseMs ?: return false
        if (nowMs - pauseStartMs < MIN_PAUSE_MS || curMs <= oldMs || curMs > nowMs || curMs < pauseStartMs) return false
        return curMs - pauseStartMs >= MIN_PAUSE_MS && abs(angleDiffDeg(lastPoseYawDeg, prevPoseYawDeg)) < SETTLE_DEG
    }

    private fun clearPoseHistory() { prevPoseMs = null; prevPoseYawDeg = 0f; lastPoseMs = null; lastPoseYawDeg = 0f }
    private fun clearActiveStep() {
        activeSide = null; activeTicks = 1; activeStartMs = null; activeStartYawDeg = 0f
        activeStartPoseMs = null; activePauseStartMs = null; activeLearn = false
    }
    private fun stepDurationMs(ticks: Int): Long = TURN_STEP_MS + (ticks.coerceIn(1, TURN_MAX_TICKS) - 1) * TICK_MS
    private fun pauseCommand(nowMs: Long): MotionCommand = MotionCommand.STOP.copy(source = PAUSE_SOURCE, timestampNs = nowMs * NS_PER_MS)
    private fun angleDiffDeg(toDeg: Float, fromDeg: Float): Double = Math.IEEEremainder(toDeg.toDouble() - fromDeg.toDouble(), 360.0)

    companion object {
        const val MIN_PAUSE_MS = 150L
        const val TURN_STEP_MS = 90L
        const val TURN_PAUSE_MS = 400L
        private const val TICK_MS = 100L
        private const val TURN_MAX_TICKS = 3
        private const val TURN_TOO_LITTLE_DEG = 9.0
        private const val TURN_TOO_MUCH_DEG = 25.0
        private const val SETTLE_DEG = 0.7
        private const val ERROR_MARGIN_DEG = 4.0
        private const val MIN_VALID_TURN_DEG = 0.5
        private const val MAX_VALID_TURN_DEG = 90.0
        private const val SAMPLE_WINDOW = 5
        private const val MIN_SAMPLES = 2
        private const val MAX_CALL_GAP_MS = 500L
        private const val PROBE_MARGIN_DEG = 26.0
        private const val PAUSE_SOURCE = "TURN_PAUSE"
        private const val NS_PER_MS = 1_000_000L
    }
}
