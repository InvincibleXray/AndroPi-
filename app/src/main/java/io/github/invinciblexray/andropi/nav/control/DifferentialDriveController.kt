package io.github.invinciblexray.andropi.nav.control

import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.mapping.ObstacleMemory
import io.github.invinciblexray.andropi.vision.SectorClearancePolicy
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.planner.PlannedPath
import io.github.invinciblexray.andropi.nav.planner.Waypoint
import io.github.invinciblexray.andropi.rust.NativeBrain
import io.github.invinciblexray.andropi.rust.NativeDecide
import io.github.invinciblexray.andropi.rust.Sent
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * Deterministic differential drive kinematic controller.
 *
 * Implements pure-pursuit trajectory tracking, heading correction, cross-track error
 * reduction, and smooth deceleration near navigation goals.
 */
class DifferentialDriveController(
    /**
     * Wheel baseline used ONLY for the informational leftWheelMps/rightWheelMps of [MotionIntent].
     * Since protocol 1.1 the app sends (v, w) as one DRIVE frame and the ESP32 firmware does the
     * wheel split with its own track width (default 0.20 m, overridable via the CONFIG command),
     * so the firmware value is the single source of truth. The real value should come from
     * settings -> RoverCommandSender.sendConfig(). Default aligned to the firmware's 0.20 m
     * (was 0.35 m). NOTE: the physical track width has not been measured yet (operator to measure).
     */
    val trackWidthM: Float = 0.20f,
    val maxLinearVelocityMps: Float = 0.35f,
    val maxAngularVelocityRadS: Float = 1.20f,
    val lookaheadDistanceM: Float = 0.30f,
    val headingGainKp: Float = 1.80f,
) {
    /**
     * Computes the [MotionIntent] required to guide the rover along [path] toward [goal].
     */
    fun computeMotion(
        path: PlannedPath,
        currentPose: LocalPose,
        goal: LocalGoal,
        speedLimitMps: Float = maxLinearVelocityMps,
        nowMs: Long = System.currentTimeMillis(),
    ): MotionIntent {
        motionInRust(path, currentPose, goal, speedLimitMps, nowMs)?.let { return it }
        if (path.isEmpty) {
            return MotionIntent.STOP.copy(source = "EMPTY_PATH", timestampMs = nowMs)
        }

        // 1. Goal Reached Check
        val distToGoal = hypot(goal.targetX - currentPose.xM, goal.targetY - currentPose.yM)
        if (distToGoal <= goal.positionToleranceM) {
            return MotionIntent.STOP.copy(source = "GOAL_REACHED", timestampMs = nowMs)
        }

        // 2. Select Lookahead Waypoint
        val targetWp = selectLookaheadWaypoint(path.waypoints, currentPose)

        // 3. Compute Heading Error
        val targetAngleRad = atan2(targetWp.yM - currentPose.yM, targetWp.xM - currentPose.xM)
        val currentYawRad = Math.toRadians(currentPose.yawDeg.toDouble()).toFloat()
        val headingErrorRad = normalizeAngleRad(targetAngleRad - currentYawRad)

        // 4. Compute Cross-Track Error
        val crossTrackErrorM = computeCrossTrackError(currentPose, path.waypoints)

        // 5. Angular Velocity Control
        var w = (headingErrorRad * headingGainKp).coerceIn(-maxAngularVelocityRadS, maxAngularVelocityRadS)

        // 6. Linear Velocity Control with Turn Clamping & Near-Goal Deceleration
        val absHeadingError = Math.abs(headingErrorRad)

        val v: Float
        val direction: MotionDirection

        if (absHeadingError > Math.toRadians(35.0)) {
            // High heading error: Turn in place before advancing to prevent lateral drift
            v = 0.0f
            w = if (headingErrorRad > 0) 0.60f else -0.60f
            direction = if (headingErrorRad > 0) MotionDirection.TURN_LEFT else MotionDirection.TURN_RIGHT
        } else {
            // Forward motion scaled by heading alignment and goal distance
            v = forwardSpeedHere(speedLimitMps, absHeadingError, distToGoal)

            direction = when {
                w > 0.15f -> MotionDirection.ARC_LEFT
                w < -0.15f -> MotionDirection.ARC_RIGHT
                else -> MotionDirection.FORWARD
            }
        }

        // 7. Differential Drive Wheel Velocities
        // V_L = V - (W * B / 2),  V_R = V + (W * B / 2)
        val halfBase = trackWidthM / 2.0f
        val vLeft = v - (w * halfBase)
        val vRight = v + (w * halfBase)

        return MotionIntent(
            direction = direction,
            linearVelocityMps = v,
            angularVelocityRadS = w,
            leftWheelMps = vLeft,
            rightWheelMps = vRight,
            confidence = currentPose.confidence,
            source = "AUTONOMOUS_NAV",
            timestampMs = nowMs,
        )
    }

    /** The same in Rust (`decide.rs`), or null. */
    private fun motionInRust(path: PlannedPath, pose: LocalPose, goal: LocalGoal, speedLimitMps: Float, nowMs: Long): MotionIntent? {
        if (!NativeDecide.isAvailable) return null
        val sent = Sent().put(trackWidthM).put(maxLinearVelocityMps).put(maxAngularVelocityRadS).put(lookaheadDistanceM).put(headingGainKp)
            .put(pose.xM).put(pose.yM).put(Math.toRadians(pose.yawDeg.toDouble()))
            .put(goal.targetX).put(goal.targetY).put(goal.positionToleranceM).put(speedLimitMps)
        val got = NativeDecide.ask(NativeDecide.MOTION, sent, fixed = 6, points = flat(path.waypoints)) ?: return null
        val kind = got.int()
        val direction = MotionDirection.entries.getOrNull(got.int()) ?: return NativeDecide.notUsed()
        return when (kind) {
            0 -> MotionIntent.STOP.copy(source = "EMPTY_PATH", timestampMs = nowMs)
            1 -> MotionIntent.STOP.copy(source = "GOAL_REACHED", timestampMs = nowMs)
            2 -> MotionIntent(
                direction = direction,
                linearVelocityMps = got.float(),
                angularVelocityRadS = got.float(),
                leftWheelMps = got.float(),
                rightWheelMps = got.float(),
                confidence = pose.confidence,
                source = "AUTONOMOUS_NAV",
                timestampMs = nowMs,
            )
            else -> NativeDecide.notUsed()
        }
    }

    private fun flat(waypoints: List<Waypoint>) = FloatArray(waypoints.size * 2) { i -> waypoints[i / 2].let { if (i % 2 == 0) it.xM else it.yM } }

    /** Slower with a large heading error and near the goal. */
    fun forwardSpeed(speedLimitMps: Float, headingErrorRad: Float, distToGoalM: Float): Float {
        if (NativeDecide.isAvailable) {
            val sent = Sent().put(maxLinearVelocityMps).put(speedLimitMps).put(headingErrorRad).put(distToGoalM)
            NativeDecide.ask(NativeDecide.FORWARD_SPEED, sent, fixed = 1)?.let { return it.float() }
        }
        return forwardSpeedHere(speedLimitMps, headingErrorRad, distToGoalM)
    }

    private fun forwardSpeedHere(speedLimitMps: Float, headingErrorRad: Float, distToGoalM: Float): Float {
        val limit = speedLimitMps.coerceIn(0.0f, maxLinearVelocityMps)
        return (limit * cos(headingErrorRad).coerceIn(0.2f, 1.0f) * (distToGoalM / 0.80f).coerceIn(0.35f, 1.0f))
            .coerceAtLeast(minOf(limit, MIN_DRIVE_MPS))
    }

    /**
     * The way ahead is closed: turns on the spot to face the path, or, when something stands in the
     * rover's width there, the nearest direction beside it that is open. Null when there is nothing
     * to turn to. Never moves ahead. [obstacles] are measured positions (x, y) in the map frame.
     */
    fun turnTowards(
        path: PlannedPath, pose: LocalPose, nowMs: Long, obstacles: List<Pair<Float, Float>> = emptyList(), halfWidthM: Float = RoverSize().halfWidthM,
    ): MotionCommand? {
        if (path.isEmpty) return null
        if (NativeDecide.isAvailable) {
            val sent = Sent().put(lookaheadDistanceM).put(pose.xM).put(pose.yM).put(Math.toRadians(pose.yawDeg.toDouble())).put(LOOK_AHEAD_M).put(halfWidthM)
            NativeDecide.ask(NativeDecide.TURN_TOWARDS, sent, fixed = 2, points = flat(path.waypoints), others = NativeBrain.flat(obstacles))?.let { got ->
                return if (got.flag()) turnToPath(got.float(), nowMs) else null
            }
        }
        val target = selectLookaheadWaypoint(path.waypoints, pose)
        val yaw = Math.toRadians(pose.yawDeg.toDouble()).toFloat()
        val bearing = atan2(target.yM - pose.yM, target.xM - pose.xM)
        fun isOpen(direction: Float) = isOpenHere(pose, direction, obstacles, LOOK_AHEAD_M, halfWidthM)
        val offset = OPEN_OFFSETS_RAD.firstOrNull { isOpen(bearing + it) } ?: return null
        val error = normalizeAngleRad(bearing + offset - yaw)
        if (Math.abs(error) < if (isOpen(yaw)) MIN_TURN_RAD else MIN_TURN_ASIDE_RAD) return null
        return turnToPath(if (error > 0) 0.60f else -0.60f, nowMs)
    }

    private fun turnToPath(radS: Float, nowMs: Long) =
        MotionCommand(angularVelocityRadS = radS, source = "TURN_TO_PATH", timestampNs = nowMs * 1_000_000L)

    /** True when nothing of [obstacles] stands in the rover's width up to [aheadM] in the map direction [direction] (radians). */
    fun isOpen(pose: LocalPose, direction: Float, obstacles: List<Pair<Float, Float>>, aheadM: Float, halfWidthM: Float = RoverSize().halfWidthM): Boolean {
        if (NativeDecide.isAvailable) {
            val sent = Sent().put(pose.xM).put(pose.yM).put(direction).put(aheadM).put(halfWidthM)
            NativeDecide.ask(NativeDecide.IS_OPEN, sent, fixed = 1, points = NativeBrain.flat(obstacles))?.let { return it.flag() }
        }
        return isOpenHere(pose, direction, obstacles, aheadM, halfWidthM)
    }

    private fun isOpenHere(pose: LocalPose, direction: Float, obstacles: List<Pair<Float, Float>>, aheadM: Float, halfWidthM: Float): Boolean = obstacles.none { (x, y) ->
        val dx = x - pose.xM
        val dy = y - pose.yM
        val ahead = dx * cos(direction) + dy * sin(direction)
        val left = -dx * sin(direction) + dy * cos(direction)
        ahead > 0f && ahead < aheadM && Math.abs(left) <= halfWidthM
    }

    private companion object {
        /** A smaller turn on the spot would overshoot: the firmware turns with a fixed strong power. */
        const val MIN_TURN_RAD = 0.30f
        /** Beside an obstacle a few degrees decide whether the rover fits past it. */
        const val MIN_TURN_ASIDE_RAD = 0.09f
        /** The free room the vision asks for ahead, from the rover's middle. */
        const val LOOK_AHEAD_M = SectorClearancePolicy.MIN_ROOM_M + ObstacleMemory.FRONT_AHEAD_M
        /** Directions to try, nearest to the path first, up to 60 degrees to either side. */
        val OPEN_OFFSETS_RAD = listOf(0f) + (1..6).flatMap { k -> Math.toRadians(k * 10.0).toFloat().let { listOf(it, -it) } }
        /**
         * The firmware takes a forward speed below 0.05 m/s with any turn rate for a turn on the
         * spot and raises the wheels to a fixed strong power. A gentle correction would become a spin.
         */
        const val MIN_DRIVE_MPS = 0.06f
    }

    private fun selectLookaheadWaypoint(waypoints: List<Waypoint>, currentPose: LocalPose): Waypoint {
        // Only consider waypoints AHEAD of the rover's projection onto the path. Scanning from
        // index 0 picked already-passed waypoints BEHIND the rover once it had moved more than
        // the lookahead distance along a path that was not re-planned (e.g. a simplified
        // 2-waypoint straight path) → spurious turn-in-place back toward the start.
        if (waypoints.size < 2) return waypoints.last()
        var nearestSegment = 0
        var nearestDist = Float.MAX_VALUE
        for (i in 0 until waypoints.size - 1) {
            val p1 = waypoints[i]
            val p2 = waypoints[i + 1]
            val d = distancePointToSegment(currentPose.xM, currentPose.yM, p1.xM, p1.yM, p2.xM, p2.yM)
            if (d < nearestDist) {
                nearestDist = d
                nearestSegment = i
            }
        }
        var selected = waypoints.last()
        for (wp in waypoints.subList(nearestSegment + 1, waypoints.size)) {
            val dist = hypot(wp.xM - currentPose.xM, wp.yM - currentPose.yM)
            if (dist >= lookaheadDistanceM) {
                selected = wp
                break
            }
        }
        return selected
    }

    fun computeCrossTrackError(currentPose: LocalPose, waypoints: List<Waypoint>): Float {
        if (waypoints.size < 2) return 0.0f

        // Find nearest path segment
        var minDistance = Float.MAX_VALUE
        for (i in 0 until waypoints.size - 1) {
            val p1 = waypoints[i]
            val p2 = waypoints[i + 1]
            val d = distancePointToSegment(currentPose.xM, currentPose.yM, p1.xM, p1.yM, p2.xM, p2.yM)
            if (d < minDistance) minDistance = d
        }
        return if (minDistance == Float.MAX_VALUE) 0.0f else minDistance
    }

    private fun distancePointToSegment(
        px: Float, py: Float,
        x1: Float, y1: Float,
        x2: Float, y2: Float,
    ): Float {
        val dx = x2 - x1
        val dy = y2 - y1
        val lenSq = dx * dx + dy * dy
        if (lenSq == 0f) return hypot(px - x1, py - y1)

        val t = (((px - x1) * dx + (py - y1) * dy) / lenSq).coerceIn(0f, 1f)
        val projX = x1 + t * dx
        val projY = y1 + t * dy
        return hypot(px - projX, py - projY)
    }

    fun normalizeAngleRad(angle: Float): Float {
        var a = angle
        while (a > Math.PI) a -= (2.0 * Math.PI).toFloat()
        while (a < -Math.PI) a += (2.0 * Math.PI).toFloat()
        return a
    }
}

