package io.github.invinciblexray.andropi.nav.control

import kotlin.math.hypot

/**
 * Finds the duty from which the motors really start, so that nobody has to try values by hand. Only
 * measured motion counts: while an autonomous forward command goes out and the camera sees the rover
 * stand, the duty goes up a step. What did not lead to motion is forgotten when it stops, because
 * a rover that is held by something looks the same as one with weak motors. A stop of a moment is no
 * stop: single pictures often say so just when the motors begin to turn, and the camera shows it later.
 *
 * It never leaves the range the operator could set by hand, and the stall guard still ends a drive
 * that does not get anywhere.
 */
class MotorStartLearner(private val lowest: Int, private val highest: Int) {
    /** What the operator set; learning starts there and never goes below. */
    var setByHand: Int = lowest
        set(value) {
            if (value == field) return
            field = value
            learned = null
            forget()
        }

    /** The duty that was seen to start the motors, if it is not the one set by hand. */
    var learned: Int? = null
        private set
    private var now = lowest
    @Volatile var enabled = true
    private var startedMs: Long? = null
    private var raisedMs = 0L
    /** Since when no forward command went out. */
    private var stoppedMs: Long? = null
    /** How long it was told to stand since the last step up. */
    private var pausedMs = 0L
    private var before = lowest
    private var fromX = 0f
    private var fromY = 0f
    private var moving = false

    /** Takes over what an earlier drive found. */
    fun remember(duty: Int?) {
        learned = duty?.coerceIn(lowest, highest)?.takeIf { it > setByHand }
        forget()
    }

    /** Ends the try under way: the next one starts with what is known. Never more tries than the stall guard counts. */
    fun forget() {
        startedMs = null
        stoppedMs = null
        now = learned ?: setByHand
    }

    /** Call on every control tick; returns the duty to use for the next command. */
    fun tick(forwardSent: Boolean, xM: Float, yM: Float, nowMs: Long): Int {
        val stopped = stoppedMs
        val pause = if (stopped == null) 0L else nowMs - stopped
        if (!enabled || pause !in 0 until FORGET_MS) {
            startedMs = null
            now = learned ?: setByHand
        }
        if (!forwardSent || !enabled) {
            if (stopped == null) stoppedMs = nowMs
            return now
        }
        stoppedMs = null
        pausedMs += pause
        val started = startedMs
        if (started == null) {
            startedMs = nowMs
            // The first motion takes longest to show: a rover that already drives must not get more.
            raisedMs = nowMs + FIRST_MS - STEP_MS
            pausedMs = 0L
            before = now
            fromX = xM
            fromY = yM
            moving = false
            return now
        }
        if (moving) return now
        if (hypot(xM - fromX, yM - fromY) >= MOVED_M) {
            moving = true
            // Seen right after a step up, it was the duty before that started them.
            if (nowMs - raisedMs < CAMERA_LATE_MS) now = before
            learned = now.takeIf { it > setByHand }
            return now
        }
        if (nowMs - raisedMs - pausedMs >= STEP_MS && now < highest) {
            before = now
            now = (now + STEP).coerceAtMost(highest)
            raisedMs = nowMs
            pausedMs = 0L
        }
        return now
    }

    companion object {
        const val MOVED_M = 0.02f
        /** Without motion for this long after the first command, the duty goes up. */
        const val FIRST_MS = 1_000L
        const val STEP_MS = 600L
        /** A stop as long as this ends the try. */
        const val FORGET_MS = 500L
        /** No start shows in the pose sooner than this. */
        const val CAMERA_LATE_MS = 250L
        /** Yellow BO motors (about 75) are found before the stall guard ends the drive (2.5 s). */
        const val STEP = 15
    }
}
