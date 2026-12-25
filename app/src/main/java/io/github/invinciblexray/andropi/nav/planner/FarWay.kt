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
    private var takenFromM = 0f
    private var isGivenUp = false
    private var askedMs = 0L
    private var nearestM = Float.MAX_VALUE
    private var nearerMs = 0L
    /** How many places in a row turned out to be blocked: the next one is taken from another distance. */
    private var blockedInARow = 0
    /** How often every one of them was, since the last place reached. */
    private var roundsInVain = 0
    private var restSinceMs: Long? = null
    /** Straight to a near goal, though the way driven goes far round: how near that got, when, and whether it has failed. */
    private var straightNearestM = Float.MAX_VALUE
    private var straightNearerMs = 0L
    private var isStraightInVain = false

    /** Where to drive now for [goal]: the goal itself when it is near, or when no way driven leads there. The same object as long as it is the same place. */
    @Synchronized
    fun towards(goal: LocalGoal, pose: LocalPose, places: KnownPlaces?, nowMs: Long): LocalGoal {
        if (places == null) return goal
        if (goal !== this.goal || places.version != version) {
            // The same goal, only better known: what was tried without success is not tried again.
            if (this.goal?.timestampMs != goal.timestampMs) {
                isGivenUp = false
                roundsInVain = 0
                restSinceMs = null
                isStraightInVain = false
                straightNearestM = Float.MAX_VALUE
            }
            this.goal = goal
            version = places.version
            forgetWay()
        }
        if (isGivenUp || restSinceMs?.let { nowMs - it in 0 until REST_MS } == true || goal.distanceTo(pose.xM, pose.yM) < NEAR_M) return goal
        if (way == null) {
            if (nowMs - askedMs in 0 until ASK_AGAIN_MS) return goal
            askedMs = nowMs
            val found = wayBack.route(places.wayDriven(), Pair(pose.xM, pose.yM), Pair(goal.targetX, goal.targetY)) ?: return goal
            if (isStraightWorthATry(found, goal, pose, nowMs)) return goal
            way = found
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
        // One that was that near from the start was not driven to.
        if (held != null && takenFromM > TAKE_NEXT_M) {
            blockedInARow = 0
            roundsInVain = 0
        }
        val ahead = wayBack.ahead(way!!, Pair(pose.xM, pose.yM), LOOKS_M[blockedInARow], passed)
        if (ahead.offM > OFF_M) {
            forgetWay()
            return goal
        }
        passed = ahead.passedIndex
        nearestM = Float.MAX_VALUE
        nearerMs = nowMs
        return (if (ahead.isLast) goal else goal.copy(targetX = ahead.x, targetY = ahead.y)).also {
            target = it
            takenFromM = it.distanceTo(pose.xM, pose.yM)
        }
    }

    /**
     * Something stands on [place] or too near to it. It is only a place on the way, any other one on the way does as
     * well: a little further on, or not so far. With none the goal itself is tried for a while.
     */
    @Synchronized
    fun blocked(place: LocalGoal, nowMs: Long) {
        if (place !== target) return
        target = null
        if (++blockedInARow < LOOKS_M.size) return
        blockedInARow = 0
        restSinceMs = nowMs
        // Changing the goal over and over would end every look around before it is done.
        if (++roundsInVain >= MAX_ROUNDS) isGivenUp = true
    }

    /**
     * The way driven goes a long way round though the goal is near: 18 m round the whole house for 1.8 m it had never
     * driven (simulator). Then first straight there, as to any goal, for as long as that gets it nearer.
     */
    private fun isStraightWorthATry(way: List<Pair<Float, Float>>, goal: LocalGoal, pose: LocalPose, nowMs: Long): Boolean {
        if (isStraightInVain) return false
        val leftM = goal.distanceTo(pose.xM, pose.yM)
        val wayM = way.zipWithNext { a, b -> hypot(b.first - a.first, b.second - a.second) }.sum()
        if (wayM <= leftM * LONG_WAY_TIMES + LONG_WAY_M) return false
        if (leftM < straightNearestM - PROGRESS_M) {
            straightNearestM = leftM
            straightNearerMs = nowMs
        }
        isStraightInVain = nowMs - straightNearerMs > STRAIGHT_IN_VAIN_MS
        return !isStraightInVain
    }

    private fun forgetWay() {
        way = null
        target = null
        blockedInARow = 0
        askedMs = 0L
    }

    private companion object {
        /** So near the planner sees for itself. */
        const val NEAR_M = 1.0f
        /** How far along the way the next place is; the others when that one is blocked. */
        val LOOKS_M = floatArrayOf(1.3f, 1.6f, 1.0f, 1.9f, 0.75f, 2.2f)
        const val REST_MS = 3_000L
        const val MAX_ROUNDS = 3
        const val TAKE_NEXT_M = 0.55f
        const val OFF_M = 1.0f
        const val ASK_AGAIN_MS = 3_000L
        const val PROGRESS_M = 0.05f
        const val LONG_WAY_TIMES = 3f
        const val LONG_WAY_M = 2f
        /** Longer than a look all the way round takes. */
        const val STRAIGHT_IN_VAIN_MS = 15_000L
        const val NO_PROGRESS_MS = 25_000L
    }
}
