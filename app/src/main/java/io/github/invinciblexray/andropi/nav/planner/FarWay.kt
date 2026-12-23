package io.github.invinciblexray.andropi.nav.planner

import io.github.invinciblexray.andropi.localization.KnownPlaces
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import kotlin.math.hypot

/**
 * Leads to a far goal over the places driven before. The map forgets within seconds, so behind the next wall the planner
 * only knows the direction, and that ends in the nearest corner. The way driven is known to lead through. Only the next piece
 * of it is handed to the planner, which goes round whatever stands there now, as on any way.
 */
class FarWay {
    private val wayBack = WayBack()
    private var goal: LocalGoal? = null
    private var version = -1
    private var way: List<Pair<Float, Float>>? = null
    private var passed = 0
    private var target: LocalGoal? = null
    private var isGivenUp = false
    private var askedMs = 0L
    private var nearestM = Float.MAX_VALUE
    private var nearerMs = 0L

    /** Where to drive now for [goal]: the goal itself when it is near, or when no way driven leads there. The same object as long as it is the same place. */
    fun towards(goal: LocalGoal, pose: LocalPose, places: KnownPlaces?, nowMs: Long): LocalGoal {
        if (places == null) return goal
        if (goal !== this.goal || places.version != version) {
            // The same goal, only better known: what was tried without success is not tried again.
            if (this.goal?.timestampMs != goal.timestampMs) isGivenUp = false
            this.goal = goal
            version = places.version
            forgetWay()
        }
        if (isGivenUp || goal.distanceTo(pose.xM, pose.yM) < NEAR_M) return goal
        if (way == null) {
            if (nowMs - askedMs in 0 until ASK_AGAIN_MS) return goal
            askedMs = nowMs
            way = wayBack.route(places.wayDriven(), Pair(pose.xM, pose.yM), Pair(goal.targetX, goal.targetY)) ?: return goal
            passed = 0
        }
        val held = target
        val leftM = held?.distanceTo(pose.xM, pose.yM)
        if (held != null && leftM!! > TAKE_NEXT_M) {
            if (leftM < nearestM - PROGRESS_M) {
                nearestM = leftM
                nearerMs = nowMs
            }
            if (nowMs - nearerMs > NO_PROGRESS_MS) isGivenUp = true
            return if (isGivenUp) goal else held
        }
        val ahead = wayBack.ahead(way!!, Pair(pose.xM, pose.yM), LOOK_M, passed)
        if (ahead.offM > OFF_M) {
            forgetWay()
            return goal
        }
        passed = ahead.passedIndex
        nearestM = Float.MAX_VALUE
        nearerMs = nowMs
        return (if (ahead.isLast) goal else goal.copy(targetX = ahead.x, targetY = ahead.y)).also { target = it }
    }

    private fun forgetWay() {
        way = null
        target = null
        askedMs = 0L
    }

    private companion object {
        /** So near the planner sees for itself. */
        const val NEAR_M = 1.0f
        const val LOOK_M = 1.3f
        const val TAKE_NEXT_M = 0.55f
        const val OFF_M = 1.0f
        const val ASK_AGAIN_MS = 3_000L
        const val PROGRESS_M = 0.05f
        const val NO_PROGRESS_MS = 25_000L
    }
}
