package io.github.invinciblexray.andropi.nav.control

import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.safety.LosingSight
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.RecommendedCorridor
import io.github.invinciblexray.andropi.vision.WallFoot
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * The camera sees only ahead. When nothing known free leads on, the rover waits a moment and looks where the way to
 * the goal would lead: around every wall found so far. When that shows another wall the way leads elsewhere, and it
 * looks on towards there, 30 degrees further each time, in the end all the way round. It stands still at every look and never drives:
 * unknown stays unknown until it was seen. Every direction of a place is looked at once.
 *
 * Something plain whose place cannot be measured is a dead end until shown otherwise. Then it turns once all the way round, to
 * one side only, and nothing is decided before that ([isCircling]): a small step to a side that is half open, and
 * the next look at the same wall, would go on for ever and end too close to it to see anything.
 *
 * Where a look finds no way on, that is remembered for choosing ways ([applyTo]), and so is the foot of every wall
 * it sees. Plain walls never come into the map by themselves, and without it the planner leads back to them for ever, because they are nearer to
 * the goal than the way out of a dead end. Only when nothing else is left it is no more than a hint.
 */
class LookAround {
    /** [isMeasured]: the foot of a wall; else a guess, somewhere there the way ends. [times]: in how many pictures; [missed]: how many looked there and showed none. */
    private class Spot(val x: Float, val y: Float, val sinceMs: Long, val isMeasured: Boolean, var times: Int = 1, var lastMs: Long = sinceMs, var missed: Int = 0) {
        val isSure get() = !isMeasured || times >= SURE_TIMES && times >= missed
    }

    private var goal: LocalGoal? = null
    private var x = 0f
    private var y = 0f
    /** Looks from this place so far. */
    private var looks = 0
    /** The direction to look in now, on the map. */
    private var targetDeg: Double? = null
    /** Where the way led when it came here; the other directions go by it. */
    private var baseDeg = 0.0
    private var index = 0
    private var offsets = OFFSETS_DEG
    private var startedMs = 0L
    private var hasReversed = false
    private var isTurning = false
    private var waitingSinceMs: Long? = null
    private var facingBlindSinceMs = 0L
    private var facingBlindMs = 0L
    private val openDeg = ArrayList<Float>()
    private val closedDeg = ArrayList<Float>()
    /** Every direction it wanted to look in from here, also without room for it. */
    private val triedDeg = ArrayList<Float>()
    /** The list of the last picture: each picture brings its own. */
    private var lastFeet: Any? = null
    /** One a square of [SPOT_GRID_M], the oldest. */
    private val spots = HashMap<Pair<Int, Int>, Spot>()
    /** [WallFoot.Seen.joined], kept by the same rules, but no way is judged by them. */
    private val ends = HashMap<Pair<Int, Int>, Spot>()
    private val lookedOut = ArrayList<Pair<Float, Float>>()

    /** One of the looks was not possible here for want of room to turn. */
    var hadNoRoom = false
        private set
    var isDone = false
        private set
    private val isCircle get() = offsets !== OFFSETS_DEG

    /** A new drive, or another map. Comes from other threads too. */
    @Synchronized
    fun reset() {
        goal = null
        spots.clear()
        ends.clear()
        lookedOut.clear()
        startAt(LocalPose.ORIGIN)
    }

    /** It went on or turned to a way: the next look waits for the camera first. */
    @Synchronized
    fun interrupt() {
        waitingSinceMs = null
    }

    /** Turning to the next look has no room from here: go on with the one after it. True when it was turning. */
    @Synchronized
    fun skipForNoRoom(nowMs: Long): Boolean {
        if (!isTurning) return false
        isTurning = false
        hadNoRoom = true
        targetDeg = null
        looks++
        waitingSinceMs = nowMs
        return true
    }

    /** In the middle of the looks from this place; turning elsewhere would undo them. */
    @Synchronized
    fun isUnderWay(pose: LocalPose, goal: LocalGoal): Boolean =
        goal === this.goal && (looks > 0 || isTurning) && !isDone && isSamePlace(pose)

    /** Looked all the way round from here for this goal. */
    @Synchronized
    fun isDoneAt(pose: LocalPose, goal: LocalGoal): Boolean = goal === this.goal && isDone && isSamePlace(pose)

    /** The places it looked from in vain on this drive. */
    @Synchronized
    fun lookedFrom(): List<Pair<Float, Float>> = lookedOut.toList()

    /** It looked all the way round from very many places: no more of that. */
    val isGivenUp: Boolean @Synchronized get() = lookedOut.size >= MOST_PLACES

    /**
     * It faces the way it wants to go, and something else than the picture closes it: too near to a thing beside it, for
     * example. That look was not open after all; turning back to it would go on for ever.
     */
    @Synchronized
    fun closeFacing(pose: LocalPose) {
        if (openDeg.removeAll { abs(turnDeg(it, pose.yawDeg)) <= OPEN_WITHIN_DEG }) closedDeg += pose.yawDeg
    }

    /** Turning once all the way round; until that is done no way is chosen. */
    @Synchronized
    fun isCircling(pose: LocalPose, goal: LocalGoal): Boolean = isCircle && isUnderWay(pose, goal)

    /** One of the looks from this place found a way on about there. */
    @Synchronized
    fun sawOpen(headingRad: Float, pose: LocalPose): Boolean =
        isSamePlace(pose) && openDeg.any { abs(turnDeg(Math.toDegrees(headingRad.toDouble()).toFloat(), it)) <= OPEN_WITHIN_DEG }

    /** One of the looks from this place found no way on about there, and none found one. */
    @Synchronized
    fun sawClosed(headingRad: Float, pose: LocalPose): Boolean =
        isSamePlace(pose) && !sawOpen(headingRad, pose) && closedDeg.any { abs(turnDeg(Math.toDegrees(headingRad.toDouble()).toFloat(), it)) <= OPEN_WITHIN_DEG }

    /** The next turn, or null while it stands and looks, and when everything was looked at. */
    @Synchronized
    fun next(world: NavigationWorldModel, goal: LocalGoal, nowMs: Long, wayOn: () -> Float?, isRoomTo: (headingRad: Float) -> Boolean): MotionCommand? {
        val pose = world.pose
        if (goal !== this.goal || !isSamePlace(pose)) {
            this.goal = goal
            startAt(pose)
            startedMs = nowMs
        }
        if (isGivenUp) isDone = true
        if (isDone) return null
        val target = targetDeg ?: choose(world, goal, wayOn, isRoomTo)?.also {
            targetDeg = it
            triedDeg += it.toFloat()
        }
        if (target == null) {
            isDone = true
            if (Pair(x, y) !in lookedOut) lookedOut += Pair(x, y)
            return null
        }
        val since = waitingSinceMs ?: nowMs.also { waitingSinceMs = it }
        val errorDeg = Math.IEEEremainder(target - pose.yawDeg, 360.0)
        if (abs(errorDeg) <= TOLERANCE_DEG) {
            if (isTurning) {
                isTurning = false
                waitingSinceMs = nowMs
            } else if (nowMs - since >= if (looks > 0 && isJudged(world)) JUDGED_MS else WAIT_MS) {
                val isMeasured = note(world, nowMs)
                if (looks == 0 && !isMeasured && (world.isNothingToFollow || world.wayClosedBy == LosingSight.LOSING_SIGHT)) circle(toLeft = isLeftOf(baseDeg, pose))
                looks++
                targetDeg = null
                waitingSinceMs = nowMs - WAIT_MS
            }
            return null
        }
        if (!isTurning && nowMs - since < WAIT_MS) return null
        isTurning = true
        return MotionCommand(
            angularVelocityRadS = if (isTurnLeft(errorDeg, pose)) TURN_RAD_S else -TURN_RAD_S,
            source = SOURCE,
            timestampNs = nowMs * 1_000_000L,
        )
    }

    /**
     * Whether to turn left to get round by [errorDeg]: the short way, unless that leads past a wall so near that the
     * picture shows nothing else, and the long way does not. Held there, it could not turn on.
     */
    @Synchronized
    fun isTurnLeft(errorDeg: Double, pose: LocalPose): Boolean {
        fun passesWall(byDeg: Double): Boolean {
            val steps = (abs(byDeg) / PASS_STEP_DEG).toInt()
            return (1 until steps).any { isTooNear(Math.toRadians(pose.yawDeg + byDeg * it / steps).toFloat(), pose) }
        }
        val isLeft = errorDeg > 0
        return if (passesWall(errorDeg) && !passesWall(errorDeg - if (isLeft) 360.0 else -360.0)) !isLeft else isLeft
    }

    /** Adds what was found closed to the map of this [world], which has to be a copy of its own. */
    @Synchronized
    fun applyTo(world: NavigationWorldModel) {
        // Every picture counts, not only those of a look: so it need not drive into a dead end to know it.
        val picture = world.wallFeet
        if (picture != null && picture !== lastFeet) {
            lastFeet = picture
            // The rover may have turned on since that picture.
            world.wallFeetPose?.let { pose ->
                val seen = picture.feet.associateBy { cellOf(pose, it.xM, it.yM) }
                for ((at, spot) in spots) if (spot.isMeasured && at !in seen && isMissing(spot, picture, pose)) spot.missed++
                seen.values.forEach { add(pose, it.xM, it.yM, world.timestampMs, isMeasured = true) }
                val joined = picture.joined.associateBy { cellOf(pose, it.xM, it.yM) }
                for ((at, spot) in ends) if (at !in joined && isMissing(spot, picture, pose)) spot.missed++
                joined.values.forEach { add(pose, it.xM, it.yM, world.timestampMs, isMeasured = true, spots = ends) }
            }
        }
        // It has been there itself, so nothing stands there.
        for (all in listOf(spots, ends)) all.values.removeAll { hypot(it.x - world.pose.xM, it.y - world.pose.yM) < BEEN_THERE_M }
        world.spatialMap.wallEnds = ends.values.filter { it.isSure }.map { Pair(it.x, it.y) }
        world.spatialMap.deadEnds = spots.values.filter { it.isSure }.map { Pair(it.x, it.y) }
        world.spatialMap.wallFeet = spots.values.filter { it.isSure && it.isMeasured }.map { Pair(it.x, it.y) }
    }

    /**
     * The picture shows the floor there, and no foot of a wall. A real wall is found again in nearly every picture, a
     * shadow or the pattern of a floor now and then.
     */
    private fun isMissing(spot: Spot, picture: WallFoot.Seen, pose: LocalPose): Boolean {
        val yaw = Math.toRadians(pose.yawDeg.toDouble()).toFloat()
        val dx = spot.x - pose.xM
        val dy = spot.y - pose.yM
        val ahead = dx * cos(yaw) + dy * sin(yaw)
        val left = dy * cos(yaw) - dx * sin(yaw)
        if (ahead <= IN_VIEW_FROM_M || ahead >= IN_VIEW_TO_M || picture.feet.any { hypot(it.xM - ahead, it.yM - left) < SAME_FOOT_M }) return false
        // Only where the floor was seen to go on past it. A column that says nothing, or ends before it, is no evidence.
        return (picture.bare + picture.feet).any { it.xM > ahead && abs(it.yM / it.xM - left / ahead) <= HALF_COLUMN }
    }

    /** The next direction to look in from here, or null when all were. */
    private fun choose(world: NavigationWorldModel, goal: LocalGoal, wayOn: () -> Float?, isRoomTo: (headingRad: Float) -> Boolean): Double? {
        val pose = world.pose
        fun rad(deg: Double) = Math.toRadians(deg).toFloat()
        // Something measured right in front there would fill the picture: that look shows nothing of the way.
        // And what a look from another place found closed is not looked at again.
        if (!isCircle) {
            val wayDeg = Math.toDegrees((wayOn() ?: atan2(goal.targetY - pose.yM, goal.targetX - pose.xM)).toDouble())
            if (looks == 0) {
                baseDeg = wayDeg
                if (isKnownClosed(rad(wayDeg), pose)) circle(toLeft = isLeftOf(wayDeg, pose))
            }
            // The next best look: near the way, but above all without turning past others that are still to come.
            if (!isCircle) return OFFSETS_DEG.map { baseDeg + it }
                .filter { !wasLookedAt(it) && !isTooNear(rad(it), pose) && !isKnownClosed(rad(it), pose) && isRoomTo(rad(it)) }
                .minByOrNull { if (looks == 0) aside(it, baseDeg) else aside(it, pose.yawDeg.toDouble()) + OFF_WAY_WEIGHT * aside(it, wayDeg) }
        }
        while (index < offsets.size) {
            val deg = baseDeg + offsets[index++]
            if (isTooNear(rad(deg), pose)) {
                closedDeg += deg.toFloat()
                // It cannot be passed without seeing nothing: the rest of the circle from the other side.
                if (index > 1) {
                    if (hasReversed) break
                    hasReversed = true
                    circle(toLeft = offsets === RIGHT_ROUND_DEG)
                }
            } else if (!wasLookedAt(deg) && !isKnownClosed(rad(deg), pose) && isRoomTo(rad(deg))) {
                return deg
            }
        }
        return null
    }

    private fun aside(deg: Double, from: Double) = abs(Math.IEEEremainder(deg - from, 360.0))

    private fun wasLookedAt(deg: Double) = triedDeg.any { abs(turnDeg(deg.toFloat(), it)) <= TOLERANCE_DEG }

    private fun circle(toLeft: Boolean) {
        offsets = if (toLeft) LEFT_ROUND_DEG else RIGHT_ROUND_DEG
        index = 1
        targetDeg = null
    }

    private fun isLeftOf(goalDeg: Double, pose: LocalPose) = Math.IEEEremainder(pose.yawDeg - goalDeg, 360.0) >= 0

    private fun Spot.isTowards(headingRad: Float, pose: LocalPose, withinM: Float, asideM: Float = KNOWN_CLOSED_ASIDE_M): Boolean {
        val dx = x - pose.xM
        val dy = y - pose.yM
        return dx * cos(headingRad) + dy * sin(headingRad) in 0f..withinM && abs(dy * cos(headingRad) - dx * sin(headingRad)) <= asideM
    }

    private fun isKnownClosed(headingRad: Float, pose: LocalPose) = spots.values.any { it.isSure && (it.isMeasured || it.sinceMs < startedMs) && it.isTowards(headingRad, pose, KNOWN_CLOSED_M) }

    /** A wall there would fill the picture. */
    private fun isTooNear(headingRad: Float, pose: LocalPose) = spots.values.any { it.isMeasured && it.isSure && it.isTowards(headingRad, pose, TOO_NEAR_M) }

    private fun startAt(pose: LocalPose) {
        offsets = OFFSETS_DEG
        hasReversed = false
        x = pose.xM
        y = pose.yM
        index = 0
        isTurning = false
        hadNoRoom = false
        waitingSinceMs = null
        openDeg.clear()
        closedDeg.clear()
        triedDeg.clear()
        targetDeg = null
        looks = 0
        isDone = false
    }

    private fun isSamePlace(pose: LocalPose) = hypot(pose.xM - x, pose.yM - y) <= NEW_PLACE_M

    /** The picture already says what is there; waiting on would show nothing more. */
    private fun isJudged(world: NavigationWorldModel) = world.isStandingAllowance || world.isNothingToFollow

    /** True when it measured a wall there. */
    private fun note(world: NavigationWorldModel, nowMs: Long): Boolean {
        val yaw = Math.toRadians(world.pose.yawDeg.toDouble()).toFloat()
        val isWallAhead = spots.values.any { it.isMeasured && it.isSure && it.isTowards(yaw, world.pose, CLOSED_M, world.roverSize.halfWidthM + ASIDE_M) }
        val isOpen = !isWallAhead && world.geometryTrust != GeometryTrustLevel.UNTRUSTED && world.recommendedCorridor != RecommendedCorridor.NONE_AVAILABLE
        if (isOpen) openDeg += world.pose.yawDeg else close(world.pose, nowMs, isKnown = isWallAhead || !isBlind(world))
        return isWallAhead
    }

    /** The picture shows too little to say what is there. */
    private fun isBlind(world: NavigationWorldModel) =
        world.isNothingToFollow || world.geometryTrust == GeometryTrustLevel.UNTRUSTED || world.wayClosedBy == LosingSight.LOSING_SIGHT

    /**
     * What the camera could see is in the map with its place ([isKnown]). Only without that something is guessed to be
     * ahead: a guess beside things that were seen closed the gaps between them for the whole drive.
     */
    private fun close(pose: LocalPose, nowMs: Long, isKnown: Boolean) {
        closedDeg += pose.yawDeg
        if (!isKnown) for (left in SPOTS_LEFT_M) add(pose, SPOT_AHEAD_M, left, nowMs, isMeasured = false)
    }

    private fun onMap(pose: LocalPose, aheadM: Float, leftM: Float): Pair<Float, Float> {
        val yaw = Math.toRadians(pose.yawDeg.toDouble()).toFloat()
        return Pair(pose.xM + aheadM * cos(yaw) - leftM * sin(yaw), pose.yM + aheadM * sin(yaw) + leftM * cos(yaw))
    }

    private fun cellOf(pose: LocalPose, aheadM: Float, leftM: Float): Pair<Int, Int> =
        onMap(pose, aheadM, leftM).let { (x, y) -> Pair(Math.round(x / SPOT_GRID_M), Math.round(y / SPOT_GRID_M)) }

    private fun add(pose: LocalPose, aheadM: Float, leftM: Float, nowMs: Long, isMeasured: Boolean, spots: HashMap<Pair<Int, Int>, Spot> = this.spots) {
        val at = cellOf(pose, aheadM, leftM)
        val known = spots[at]
        if (known == null || isMeasured && !known.isMeasured) {
            val (x, y) = onMap(pose, aheadM, leftM)
            spots[at] = Spot(x, y, nowMs, isMeasured)
        } else if (isMeasured == known.isMeasured) {
            known.times = if (known.times >= SURE_TIMES || nowMs - known.lastMs <= FORGET_MS) known.times + 1 else 1
            known.lastMs = nowMs
        }
    }

    /**
     * It wants to go on towards [headingRad], and in the last picture there was nothing to see. True while it already
     * faces there. When that lasts, the way is closed there, whatever an earlier look said.
     */
    @Synchronized
    fun isFacingBlind(headingRad: Float, pose: LocalPose, nowMs: Long): Boolean {
        if (abs(turnDeg(Math.toDegrees(headingRad.toDouble()).toFloat(), pose.yawDeg)) > TOLERANCE_DEG) return false
        if (nowMs - facingBlindMs !in 0..BLIND_GAP_MS) facingBlindSinceMs = nowMs
        facingBlindMs = nowMs
        if (nowMs - facingBlindSinceMs < WAIT_MS) return true
        if (!isSamePlace(pose)) startAt(pose)
        if (looks == 0) {
            baseDeg = pose.yawDeg.toDouble()
            circle(toLeft = true)
            looks++
        }
        openDeg.removeAll { abs(turnDeg(it, pose.yawDeg)) <= OPEN_WITHIN_DEG }
        triedDeg += pose.yawDeg
        close(pose, nowMs, isKnown = false)
        return true
    }

    private fun turnDeg(to: Float, from: Float): Float = Math.IEEEremainder((to - from).toDouble(), 360.0).toFloat()

    companion object {
        const val SOURCE = "LOOK_AROUND"
        const val WAIT_MS = 1_000L
        /** Longer than the delay of heading and picture. */
        private const val JUDGED_MS = 400L
        const val TURN_RAD_S = 0.6f
        /** Less than half way to the next look; one step turns about 20 degrees. */
        const val TOLERANCE_DEG = 14.0
        const val NEW_PLACE_M = 0.15f
        private const val OFF_WAY_WEIGHT = 0.5
        private const val OPEN_WITHIN_DEG = 25f
        private const val BLIND_GAP_MS = 300L
        private const val SPOT_AHEAD_M = 0.40f
        /** One picture may be wrong: a shadow, a blur. So many, with no longer pause than [FORGET_MS]. */
        private const val SURE_TIMES = 3
        private const val FORGET_MS = 2_000L
        /** Where a foot would surely be found: not under the picture, not at the end of the measuring, not at its side. */
        private const val IN_VIEW_FROM_M = 0.45f
        private const val IN_VIEW_TO_M = 0.85f
        /** Half the width of a column of [WallFoot], as a slope. */
        private const val HALF_COLUMN = 0.045f
        private const val SAME_FOOT_M = 0.12f
        /** Whoever looked all the way round from so many places of one drive does not find the way. */
        private const val MOST_PLACES = 10
        private const val SPOT_GRID_M = 0.05f
        private const val BEEN_THERE_M = 0.10f
        /** A wall nearer than this ends the way: the rover and the room the camera asks for before it. */
        private const val CLOSED_M = 0.60f
        private const val ASIDE_M = 0.03f
        private val SPOTS_LEFT_M = floatArrayOf(-0.1f, 0f, 0.1f)
        /**
         * Towards the goal, to its left, and then right round. Standing, the floor of the next half metre comes
         * into the map in a strip a quarter of a metre wide: 30 degrees further the next strip joins it.
         */
        internal val OFFSETS_DEG = doubleArrayOf(0.0, 30.0, 60.0, -30.0, -60.0, -90.0, -120.0, -150.0, 180.0, 150.0, 120.0, 90.0)
        private val LEFT_ROUND_DEG = DoubleArray(12) { it * 30.0 }
        private val RIGHT_ROUND_DEG = DoubleArray(12) { it * -30.0 }
        private const val KNOWN_CLOSED_M = 0.55f
        /** Nearer than about 0.45 m the lens sees no floor before a wall any more, and takes it to be just there. */
        private const val TOO_NEAR_M = 0.50f
        private const val PASS_STEP_DEG = 10.0
        private const val KNOWN_CLOSED_ASIDE_M = 0.06f
    }
}
