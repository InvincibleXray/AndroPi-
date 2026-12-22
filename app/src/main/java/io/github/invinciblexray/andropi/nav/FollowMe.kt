package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.core.PerceptionObjectType
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.WorldObject
import kotlin.math.hypot

/**
 * Keeps the goal of the navigator [GAP_M] behind one person. It only names goals: the way there is
 * planned, arbitrated and gated like any other, and the gate still stops the rover before people.
 *
 * It follows the person it started with. Only when that track broke off does it take the person that
 * appears where the last one was; with nobody there it drives to the last place, waits, and gives up.
 *
 * Runs on the navigation loop; [start] and [stop] may come from the UI.
 */
class FollowMe {
    sealed interface Step {
        /** Drive there. */
        data class GoTo(val goal: LocalGoal) : Step
        /** The goal it has stays. */
        data object KeepGoal : Step
        /** Near enough, or nobody seen yet: stand. */
        data class Wait(val reason: String) : Step
        data class GaveUp(val reason: String) : Step
    }

    @Volatile var isActive = false
        private set

    private var trackId: Int? = null
    private var personX = 0f
    private var personY = 0f
    private var seenMs = 0L
    private var startedMs: Long? = null
    private var goal: LocalGoal? = null

    @Synchronized
    fun start() {
        trackId = null
        startedMs = null
        goal = null
        isActive = true
    }

    @Synchronized
    fun stop() {
        isActive = false
        goal = null
    }

    @Synchronized
    fun step(objects: List<WorldObject>, pose: LocalPose, nowMs: Long): Step {
        if (!isActive) return Step.Wait("Not following")
        val started = startedMs ?: nowMs.also { startedMs = it }
        val people = objects.filter {
            it.objectType == PerceptionObjectType.PERSON && !it.isCoasting && nowMs - it.timestampMs <= FRESH_MS &&
                it.mapXM?.isFinite() == true && it.mapYM?.isFinite() == true
        }
        fun away(o: WorldObject, x: Float, y: Float) = hypot(o.mapXM!! - x, o.mapYM!! - y)
        val person = when (trackId) {
            null -> people.minByOrNull { away(it, pose.xM, pose.yM) }
            else -> people.firstOrNull { it.trackId == trackId }
                ?: people.minByOrNull { away(it, personX, personY) }?.takeIf { away(it, personX, personY) <= SAME_PERSON_M }
        }
        if (person == null) {
            if (trackId == null) {
                return if (nowMs - started > NOBODY_MS) giveUp("Nobody to follow in view") else Step.Wait("Looking for a person to follow")
            }
            val lostMs = nowMs - seenMs
            if (lostMs > LOST_MS) return giveUp("The person is out of view")
            if (lostMs <= COAST_MS || goal == null) return if (goal != null) Step.KeepGoal else Step.Wait("Person out of view")
            // Round a corner the place where the person was last shows more than here.
            return if (hypot(personX - pose.xM, personY - pose.yM) <= GAP_M) Step.Wait("Person out of view") else Step.KeepGoal
        }
        trackId = person.trackId
        personX = person.mapXM!!
        personY = person.mapYM!!
        seenMs = nowMs
        val distance = hypot(personX - pose.xM, personY - pose.yM)
        // Once standing, a step of the person is no reason to start.
        if (distance <= if (goal == null) GAP_M + START_AGAIN_M else GAP_M) {
            goal = null
            return Step.Wait("Near the person")
        }
        val part = (distance - GAP_M) / distance
        val x = pose.xM + (personX - pose.xM) * part
        val y = pose.yM + (personY - pose.yM) * part
        val last = goal
        if (last != null && hypot(last.targetX - x, last.targetY - y) < NEW_GOAL_M) return Step.KeepGoal
        return Step.GoTo(LocalGoal(x, y, positionToleranceM = TOLERANCE_M, timestampMs = nowMs).also { goal = it })
    }

    private fun giveUp(reason: String): Step {
        stop()
        return Step.GaveUp(reason)
    }

    companion object {
        /** More than the distance at which the gate stops before a person. */
        const val GAP_M = 1.2f
        const val START_AGAIN_M = 0.3f
        /** The distance of a person comes from the picture alone and jumps by this much. */
        const val NEW_GOAL_M = 0.25f
        const val TOLERANCE_M = 0.20f
        const val SAME_PERSON_M = 1.0f
        const val FRESH_MS = 700L
        const val COAST_MS = 1_500L
        const val LOST_MS = 8_000L
        const val NOBODY_MS = 15_000L
    }
}
