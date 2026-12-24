package io.github.invinciblexray.andropi.nav.control

import io.github.invinciblexray.andropi.rust.NativeBrain
import io.github.invinciblexray.andropi.rust.NativeDecide
import io.github.invinciblexray.andropi.rust.Sent
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.planner.PlannedPath
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * Chooses the direction of the next decimetres, like a dynamic window planner: every direction is
 * tried out in the map first, with the way the rover really takes into it, and the best one that keeps
 * clear of everything measured and stays on places seen free is taken. It sticks to its choice while
 * the rover has not moved on, because two ways round a thing are often equally good.
 *
 * It only proposes. Every command still passes the arbiter and the safety gate.
 */
class WayChooser {
    /** [headingRad]: map direction to take. [drive]: curve into it; false = turn on the spot first. */
    data class Choice(val headingRad: Float, val drive: Boolean)

    private var lastHeading: Float? = null
    private var placeX = 0f
    private var placeY = 0f
    private val closed = ArrayList<Float>()

    fun reset() {
        lastHeading = null
        closed.clear()
    }

    /**
     * @param mayDrive false while the vision does not allow driving ahead: only turning is chosen then,
     *   and a direction that is already faced counts as closed until the rover has moved.
     * @param isSettled false while the pictures say nothing about the way ahead because the rover still
     *   turns or stops: then no direction is closed, and it goes on with what it does.
     */
    fun choose(path: PlannedPath, pose: LocalPose, map: LocalSpatialMap, halfWidthM: Float, mayDrive: Boolean, isSettled: Boolean = true): Choice? {
        if (path.isEmpty) return null
        if (!isSamePlace(pose)) {
            placeX = pose.xM
            placeY = pose.yM
            lastHeading = null
            closed.clear()
        }
        val yaw = Math.toRadians(pose.yawDeg.toDouble()).toFloat()
        if (!mayDrive && !isSettled) return lastHeading?.takeIf { abs(turn(it, yaw)) >= MIN_SPOT_TURN_RAD }?.let { Choice(it, drive = false) }
        // Plain walls too: the camera has no points on them, only their feet. But those are known less well: when they
        // leave no way at all, it goes by what was measured, as the planner does.
        if (map.wallFeet.isNotEmpty()) {
            val headingBefore = lastHeading
            val closedBefore = closed.size
            val (isFacing, choice) = choose(path, pose, yaw, map, map.solidPoints + map.wallFeet, halfWidthM, mayDrive)
            if (isFacing || choice != null) return choice
            // That try did not count: it neither closes a direction nor forgets the side it goes round.
            lastHeading = headingBefore
            while (closed.size > closedBefore) closed.removeAt(closed.lastIndex)
        }
        return choose(path, pose, yaw, map, map.solidPoints, halfWidthM, mayDrive).second
    }

    /** Whether it faces the way already, and else what it chose; null: there is no way past [things]. */
    private fun choose(
        path: PlannedPath, pose: LocalPose, yaw: Float, map: LocalSpatialMap, things: List<Pair<Float, Float>>, halfWidthM: Float, mayDrive: Boolean,
    ): Pair<Boolean, Choice?> {
        val flatPath = FloatArray(path.waypoints.size * 2) { i -> path.waypoints[i / 2].let { if (i % 2 == 0) it.xM else it.yM } }
        NativeBrain.choose(map, things, flatPath, closed.toFloatArray(), pose, yaw, halfWidthM, mayDrive, lastHeading)?.let { r ->
            if (r.isFacing) return true to null
            if (r.closesYaw) closed.add(yaw)
            lastHeading = r.headingRad
            return false to r.headingRad?.let { Choice(it, r.drive) }
        }
        val (wayX, wayY) = pointAlong(path, pose)
        val bearing = atan2(wayY - pose.yM, wayX - pose.xM)
        val end = path.waypoints.last()
        val reach = (hypot(end.xM - pose.xM, end.yM - pose.yM) + 0.05f).coerceIn(MIN_TRY_M, TRY_M)
        val near = things.filter { (x, y) -> hypot(x - pose.xM, y - pose.yM) < reach + map.clearanceM }

        if (!mayDrive) {
            // Facing the way with nothing in the map to go around: turning is a matter of looking, not of the way.
            if (abs(turn(bearing, yaw)) < FACING_RAD && roomOnLine(pose, yaw, reach, near, map, halfWidthM) != null) return true to null
            if (closed.none { abs(turn(it, yaw)) < CLOSED_WITHIN_RAD / 2 }) closed.add(yaw)
        }

        var best: Choice? = null
        var bestCost = Float.MAX_VALUE
        for (k in -DIRECTIONS / 2 until DIRECTIONS / 2) {
            val heading = turn(bearing + k * STEP_RAD, 0f)
            val toTurn = turn(heading, yaw)
            val aside = abs(k * STEP_RAD)
            if (closed.any { abs(turn(it, heading)) < CLOSED_WITHIN_RAD }) continue
            val room = if (mayDrive && abs(toTurn) <= MAX_CURVE_RAD) roomOnCurve(pose, yaw, heading, reach, near, map, halfWidthM) else null
            val drive = room != null
            val clear = room ?: roomOnLine(pose, heading, reach, near, map, halfWidthM) ?: continue
            if (!drive && abs(toTurn) < MIN_SPOT_TURN_RAD) continue
            var cost = aside + TURN_COST * abs(toTurn) + CLOSE_COST * ((map.clearanceM - clear) / map.clearanceM).coerceAtLeast(0f)
            val isChosen = lastHeading?.let { abs(turn(it, heading)) <= STEP_RAD * 1.5f }
            if (isChosen == false) cost += CHANGE_COST
            if (!drive && isChosen != true) cost += SPOT_COST
            if (cost < bestCost) {
                bestCost = cost
                best = Choice(heading, drive)
            }
        }
        lastHeading = best?.headingRad
        return false to best
    }

    /** There is no room to turn into [headingRad] here. */
    fun close(headingRad: Float, pose: LocalPose) {
        if (!isSamePlace(pose)) {
            closed.clear()
            placeX = pose.xM
            placeY = pose.yM
        }
        lastHeading = null
        if (closed.none { abs(turn(it, headingRad)) < CLOSED_WITHIN_RAD / 2 }) closed.add(headingRad)
    }

    /** Every direction may be tried again: what stood there may be gone from the map by now. */
    fun reopen() = closed.clear()

    /** It only goes back to have room for turning: what is closed stays closed. */
    fun wentBack(pose: LocalPose) {
        placeX = pose.xM
        placeY = pose.yM
    }

    /** The straight way was closed here a moment ago: following the path would turn the rover back to it. */
    fun isGoingAround(pose: LocalPose): Boolean = closed.isNotEmpty() && isSamePlace(pose)

    private fun isSamePlace(pose: LocalPose) = hypot(pose.xM - placeX, pose.yM - placeY) <= SAME_PLACE_M

    /** Nearest distance to a thing on the curve into [heading] and on along it, or null when it is not free. */
    private fun roomOnCurve(
        pose: LocalPose, yaw: Float, heading: Float, reach: Float, near: List<Pair<Float, Float>>, map: LocalSpatialMap, halfWidthM: Float,
    ): Float? {
        var x = pose.xM
        var y = pose.yM
        var h = yaw
        var room = Float.MAX_VALUE
        var s = 0f
        while (s < reach) {
            val left = turn(heading, h)
            h += left.coerceIn(-DS_M / CURVE_RADIUS_M, DS_M / CURVE_RADIUS_M)
            x += DS_M * cos(h)
            y += DS_M * sin(h)
            s += DS_M
            room = minOf(room, roomAt(x, y, pose, near, map, halfWidthM) ?: return null)
            // Its front gets there first. Further on the next pictures decide.
            if (s <= FRONT_TRY_M && !isFree(x + halfWidthM * cos(h), y + halfWidthM * sin(h), map)) return null
        }
        return room
    }

    private fun roomOnLine(
        pose: LocalPose, heading: Float, reach: Float, near: List<Pair<Float, Float>>, map: LocalSpatialMap, halfWidthM: Float,
    ): Float? = roomOnCurve(pose, heading, heading, reach, near, map, halfWidthM)

    private fun roomAt(x: Float, y: Float, pose: LocalPose, near: List<Pair<Float, Float>>, map: LocalSpatialMap, halfWidthM: Float): Float? {
        if (!isFree(x, y, map)) return null
        var room = Float.MAX_VALUE
        for ((ox, oy) in near) {
            val then = hypot(ox - x, oy - y)
            // Already nearer than that: it only must not get nearer still.
            if (then < halfWidthM && then < hypot(ox - pose.xM, oy - pose.yM) - 0.002f) return null
            room = minOf(room, then)
        }
        return room
    }

    /** On a free cell, or so near to the edge of one that the rover cannot tell. */
    private fun isFree(x: Float, y: Float, map: LocalSpatialMap): Boolean {
        fun state(px: Float, py: Float): MapCellState? {
            val gx = Math.round(px / map.resolutionM) + map.gridWidth / 2
            val gy = Math.round(py / map.resolutionM) + map.gridHeight / 2
            return if (gx in 0 until map.gridWidth && gy in 0 until map.gridHeight) map.cells[gx][gy].state else null
        }
        val here = state(x, y)
        if (here == MapCellState.FREE) return true
        if (here != MapCellState.UNCERTAIN) return false
        return state(x + EDGE_M, y) == MapCellState.FREE || state(x - EDGE_M, y) == MapCellState.FREE ||
            state(x, y + EDGE_M) == MapCellState.FREE || state(x, y - EDGE_M) == MapCellState.FREE
    }

    /** The point of the path [AHEAD_M] further on than the place of it nearest to the rover. */
    private fun pointAlong(path: PlannedPath, pose: LocalPose): Pair<Float, Float> {
        val p = path.waypoints
        if (p.size == 1) return p[0].xM to p[0].yM
        var segment = 0
        var at = 0f
        var nearest = Float.MAX_VALUE
        for (i in 0 until p.size - 1) {
            val dx = p[i + 1].xM - p[i].xM
            val dy = p[i + 1].yM - p[i].yM
            val l2 = dx * dx + dy * dy
            val t = if (l2 == 0f) 0f else (((pose.xM - p[i].xM) * dx + (pose.yM - p[i].yM) * dy) / l2).coerceIn(0f, 1f)
            val d = hypot(p[i].xM + t * dx - pose.xM, p[i].yM + t * dy - pose.yM)
            if (d < nearest) {
                nearest = d
                segment = i
                at = t
            }
        }
        var left = AHEAD_M
        while (true) {
            val a = p[segment]
            val b = p[segment + 1]
            val length = hypot(b.xM - a.xM, b.yM - a.yM)
            val rest = length * (1 - at)
            if (rest >= left || segment == p.size - 2) {
                val t = if (length == 0f) 1f else (at + left / length).coerceAtMost(1f)
                return a.xM + t * (b.xM - a.xM) to a.yM + t * (b.yM - a.yM)
            }
            left -= rest
            segment++
            at = 0f
        }
    }

    private fun turn(to: Float, from: Float): Float = Math.IEEEremainder((to - from).toDouble(), 2 * Math.PI).toFloat()

    internal companion object {
        const val DIRECTIONS = 72
        val STEP_RAD = Math.toRadians(5.0).toFloat()
        const val AHEAD_M = 0.30f
        /** So far ahead a direction is tried out. */
        const val TRY_M = 0.40f
        const val MIN_TRY_M = 0.15f
        const val FRONT_TRY_M = 0.15f
        const val DS_M = 0.03f
        /** About how well the rover knows where it is. */
        const val EDGE_M = 0.03f
        const val CURVE_RADIUS_M = 0.15f
        /** Sharper than this the rover turns on the spot. */
        val MAX_CURVE_RAD = Math.toRadians(50.0).toFloat()
        const val FACING_RAD = 0.30f
        val MIN_SPOT_TURN_RAD = Math.toRadians(12.0).toFloat()
        val CLOSED_WITHIN_RAD = Math.toRadians(20.0).toFloat()
        const val TURN_COST = 0.3f
        const val CLOSE_COST = 0.6f
        /** Turning on the spot costs the camera its view for a moment. */
        const val SPOT_COST = 0.35f
        const val CHANGE_COST = 0.5f
        const val SAME_PLACE_M = 0.12f
    }
}

/**
 * Turns a wanted direction into commands the motors really follow. The firmware gives a wheel that
 * moves at all at least [MIN_WHEEL_MPS], so at creep speed a gentle curve comes out as straight ahead.
 * Here the rover drives straight or stops its inner wheel for a moment, in turns, and the mean is right.
 */
class SteerInSteps(private val trackWidthM: Float = 0.20f) {
    private val sent = ArrayDeque<Pair<Long, Float>>()

    /**
     * Turn rate to command with the forward speed [v] to get from [yawRad] to [headingRad].
     * [yawAtMs]: when the picture was taken that [yawRad] comes from, on any clock.
     */
    @Synchronized
    fun turnRate(v: Float, headingRad: Float, yawRad: Float, yawAtMs: Long): Float {
        turnRateInRust(v, headingRad, yawRad, yawAtMs)?.let { return it }
        while (sent.isNotEmpty() && yawAtMs - sent.first().first !in 0..SEEN_AFTER_MS) sent.removeFirst()
        // Commands of the last moments that the measured heading does not show yet.
        val pending = sent.map { it.second }.sum()
        val error = Math.IEEEremainder((headingRad - yawRad - pending).toDouble(), 2 * Math.PI).toFloat()
        val rate = minOf(2 * v / trackWidthM, MAX_TURN_RAD_S)
        val perTick = maxOf(MIN_WHEEL_MPS / trackWidthM, rate) * TICK_S
        if (abs(error) < maxOf(DEAD_BAND_RAD, perTick * 0.6f)) return 0f
        val side = if (error > 0) 1f else -1f
        sent.addLast(yawAtMs to side * perTick)
        return side * rate
    }

    /** The same in Rust (`decide.rs`), or null and nothing has changed. */
    private fun turnRateInRust(v: Float, headingRad: Float, yawRad: Float, yawAtMs: Long): Float? {
        if (!NativeDecide.isAvailable) return null
        val numbers = Sent().put(v).put(headingRad).put(yawRad).put(yawAtMs).put(trackWidthM)
        for ((atMs, turnRad) in sent) numbers.put(atMs).put(turnRad)
        val got = NativeDecide.ask(NativeDecide.STEER, numbers, fixed = 1, each = 2) ?: return null
        val rate = got.float()
        sent.clear()
        while (got.left > 0) sent.addLast(got.long() to got.float())
        return rate
    }

    @Synchronized
    fun reset() = sent.clear()

    companion object {
        /** PWM_MIN_THRESHOLD of the firmware, 45 of 255. */
        const val MIN_WHEEL_MPS = 45f / 255f
        /** The rover takes no command that turns faster, it would stand and be told the same for ever. */
        const val MAX_TURN_RAD_S = 2f

        /** The same curve as [v] and [w], only as slow as the rover can turn. */
        fun withinLimit(v: Float, w: Float): Pair<Float, Float> =
            if (abs(w) <= MAX_TURN_RAD_S) v to w else v * MAX_TURN_RAD_S / abs(w) to if (w > 0) MAX_TURN_RAD_S else -MAX_TURN_RAD_S

        private const val TICK_S = 0.1f
        private const val SEEN_AFTER_MS = 250L
        /** 7 degrees: a turn takes the camera its measure of speed for a moment, so not for less. */
        private const val DEAD_BAND_RAD = 0.12f
    }
}
