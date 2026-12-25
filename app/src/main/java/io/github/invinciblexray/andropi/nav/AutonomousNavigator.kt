package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.nav.arbiter.ArbitratedCommand
import io.github.invinciblexray.andropi.nav.arbiter.CommandArbiter
import io.github.invinciblexray.andropi.nav.avoidance.AvoidanceAction
import io.github.invinciblexray.andropi.nav.avoidance.LocalObstacleAvoidance
import io.github.invinciblexray.andropi.nav.control.BlindStarts
import io.github.invinciblexray.andropi.nav.control.BackingOff
import io.github.invinciblexray.andropi.nav.control.LookAround
import io.github.invinciblexray.andropi.nav.control.RefusedWays
import io.github.invinciblexray.andropi.nav.control.DifferentialDriveController
import io.github.invinciblexray.andropi.nav.control.MotorStartLearner
import io.github.invinciblexray.andropi.nav.control.SteerInSteps
import io.github.invinciblexray.andropi.nav.control.WayChooser
import io.github.invinciblexray.andropi.nav.control.MotionIntent
import io.github.invinciblexray.andropi.nav.model.GoalValidationResult
import io.github.invinciblexray.andropi.nav.model.GoalValidator
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.planner.AStarGridPlanner
import io.github.invinciblexray.andropi.nav.planner.PathValidator
import io.github.invinciblexray.andropi.nav.planner.PlannedPath
import io.github.invinciblexray.andropi.nav.planner.PlanningResult
import io.github.invinciblexray.andropi.nav.safety.HoldStill
import io.github.invinciblexray.andropi.nav.safety.BodyRoom
import io.github.invinciblexray.andropi.nav.safety.LosingSight
import io.github.invinciblexray.andropi.nav.safety.NavigationSafetyGate
import io.github.invinciblexray.andropi.nav.safety.SafetyGateAction
import io.github.invinciblexray.andropi.nav.safety.SafetyGateVerdict
import io.github.invinciblexray.andropi.nav.state.AutonomousNavigationStateMachine
import io.github.invinciblexray.andropi.nav.state.NavigationState
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.rust.NativeDecide
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.RecommendedCorridor
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlin.math.hypot

/**
 * Master Autonomous Navigation Orchestrator.
 *
 * Implements the deterministic closed-loop pipeline:
 * GOAL -> WORLD MODEL -> LOCALIZATION -> NAVIGATOR (A*) -> LOCAL AVOIDANCE ->
 * MOTION CONTROLLER -> COMMAND ARBITER -> DETERMINISTIC SAFETY GATE -> ESP32 SENDER.
 */
class AutonomousNavigator(
    val planner: AStarGridPlanner = AStarGridPlanner(),
    val pathValidator: PathValidator = PathValidator(),
    val avoidance: LocalObstacleAvoidance = LocalObstacleAvoidance(pathValidator),
    val controller: DifferentialDriveController = DifferentialDriveController(),
    val arbiter: CommandArbiter = CommandArbiter(),
    val safetyGate: NavigationSafetyGate = NavigationSafetyGate(),
    val commandSender: RoverCommandSender,
    val stateMachine: AutonomousNavigationStateMachine = AutonomousNavigationStateMachine(),
    /** Finds the duty that starts the motors; null = use what the sender was given. */
    val motorStart: MotorStartLearner? = null,
) {
    private val ways = WayChooser()
    private val steer = SteerInSteps()
    private val blindStarts = BlindStarts()
    private val refusedWays = RefusedWays()
    private val backingOff = BackingOff()
    /** When the vision last called the way ahead free. */
    private var wayOpenMs = 0L

    /** Tells when the measured position turned out to have drifted: a goal set before then lies elsewhere in it. */
    var places: io.github.invinciblexray.andropi.localization.KnownPlaces? = null
    /** The goal as it was set, and when, see [io.github.invinciblexray.andropi.localization.KnownPlaces.mark]. */
    private var goalAsSet: Pair<LocalGoal, Int>? = null
    private var placesVersion = 0
    private val farWay = io.github.invinciblexray.andropi.nav.planner.FarWay()
    /** What it drives to just now: the goal, or the next piece of a known way there. */
    private var towards: LocalGoal? = null

    private val _activeGoal = MutableStateFlow<LocalGoal?>(null)
    val activeGoal: StateFlow<LocalGoal?> = _activeGoal.asStateFlow()

    private val _activePath = MutableStateFlow<PlannedPath?>(null)
    val activePath: StateFlow<PlannedPath?> = _activePath.asStateFlow()

    private val _lastArbitratedCommand = MutableStateFlow<ArbitratedCommand?>(null)
    val lastArbitratedCommand: StateFlow<ArbitratedCommand?> = _lastArbitratedCommand.asStateFlow()

    private val _lastSafetyVerdict = MutableStateFlow<SafetyGateVerdict?>(null)
    val lastSafetyVerdict: StateFlow<SafetyGateVerdict?> = _lastSafetyVerdict.asStateFlow()

    /** Set by the operator's button, read by the drive loop: two threads. */
    @Volatile
    private var manualEmergencyStop = false
    /** True while the operator has stopped the rover, also when a tick fails before it can say so. */
    val isStoppedByOperator: Boolean get() = manualEmergencyStop
    @Volatile
    private var pendingClearEstop = false
    /** Teleoperation command; a held button's command is only valid until [expiresAtMs]. */
    private class ManualSlot(val command: MotionCommand, val expiresAtMs: Long?)

    @Volatile
    private var manualSlot: ManualSlot? = null
    /** A button was held through an E-stop: it must be released before it may drive again. */
    @Volatile
    private var heldThroughEstop = false
    private var heldUntilMs = 0L

    // Rover's own E-stop latch, as far as this connection has told us (null = not told yet).
    @Volatile
    private var roverLatched: Boolean? = null
    /** The app latched the rover itself for an automatic fault, so it may also release it. */
    private var latchedByApp = false
    private var clearSentAtMs: Long? = null

    private val hold = HoldStill()

    /** Fed with every picture by the loop that builds the world model. */
    val losingSight = LosingSight()

    /** The goal is gone because short troubles never ended; whoever sets goals by himself has to give up too. */
    @Volatile
    var isHeldTooLong = false
        private set

    val pendingManualCommand: MotionCommand? get() = manualSlot?.command

    // N1 odometry stall guard: how long AUTONOMOUS forward motion was sent since the pose last
    // advanced by STALL_MIN_PROGRESS_M. Stops in between do not count, but they do not start it
    // again either: driving in short steps without measuring them is driving blind too.
    // Manual teleop never feeds it.
    private var stallForwardMs = 0L
    private var lastForwardSentMs: Long? = null
    /** Box round every place the camera saw it at since then: to and fro is motion as well. */
    private var stallMinX = 0.0f
    private var stallMaxX = 0.0f
    private var stallMinY = 0.0f
    private var stallMaxY = 0.0f

    /**
     * Submits a new local navigation goal, validating it against world bounds and occupancy.
     */
    fun setGoal(
        goal: LocalGoal, worldModel: NavigationWorldModel, nowMs: Long = System.currentTimeMillis(),
    ): GoalValidationResult {
        val validation = GoalValidator.validate(goal, worldModel)
        if (!validation.isValid) {
            return validation
        }

        takeGoal(goal)
        _activePath.value = null
        resetStallWindow()
        ways.reset()
        blindStarts.reset()
        refusedWays.reset()
        backingOff.reset()
        turnedForCurve = null
        otherSide = null
        noRoomClosedMs = null
        isGoingToLook = false
        leavingFor = null
        lookedInVainMs = null
        look.reset()
        wayOpenMs = 0L
        steer.reset()
        // A manual stop from before must not hold the rover for ever. A button held right now goes on.
        if (manualSlot?.let { it.expiresAtMs == null || nowMs > it.expiresAtMs } == true) manualSlot = null
        // Plan initial path (full path first, known-free frontier subgoal as fallback)
        val outcome = planWay(worldModel, goal, nowMs)
        val plannedPath = outcome.path
        _activePath.value = plannedPath
        when {
            plannedPath == null ->
                stateMachine.transition(
                    NavigationState.STOPPING,
                    if (outcome.reason?.startsWith(WAITING_FOR_PERCEPTION) == true) outcome.reason
                    else if (outcome.reason == GOAL_BLOCKED || outcome.reason == WAY_BLOCKED) outcome.reason!!
                    else "Initial planning failed: ${outcome.reason}",
                )
            plannedPath.isPartial ->
                stateMachine.transition(NavigationState.READY, "Partial path to nearest known-free cell (${plannedPath.size} waypoints, creep)")
            else ->
                stateMachine.transition(NavigationState.READY, "Valid path planned (${plannedPath.size} waypoints)")
        }

        return GoalValidationResult(true)
    }

    private fun takeGoal(goal: LocalGoal) {
        _activeGoal.value = goal
        almostThereMs = null
        val places = places ?: return
        goalAsSet = Pair(goal, places.mark())
        placesVersion = places.version
    }

    /** A place was known again: the goal stays where it is in the room, so its numbers change. The way there is planned anew. */
    private fun followPlaces() {
        val places = places ?: return
        val version = places.version
        if (version == placesVersion) return
        placesVersion = version
        val now = _activeGoal.value ?: return
        val (goal, mark) = goalAsSet ?: return
        val (x, y) = places.where(goal.targetX, goal.targetY, mark)
        if (hypot(x - now.targetX, y - now.targetY) < GOAL_MOVED_M) return
        _activeGoal.value = now.copy(targetX = x, targetY = y)
        _activePath.value = null
    }

    private data class PlanOutcome(val path: PlannedPath?, val reason: String?)

    /**
     * Full A* first. If it fails, try frontier pursuit (known-FREE subgoal nearest the goal,
     * only when the goal is cut off merely by UNCERTAIN cells — see
     * [AStarGridPlanner.planFrontierSubgoal]). UNCERTAIN is never traversed.
     */
    private fun planTowards(worldModel: NavigationWorldModel, goal: LocalGoal, nowMs: Long): PlanOutcome {
        val full = planner.planPath(worldModel, goal)
        if (full is PlanningResult.Success) return PlanOutcome(straighterThan(full.path, worldModel, goal, nowMs) ?: full.path, null)
        val fullReason = (full as PlanningResult.Failure).reason
        return when (val partial = planner.planFrontierSubgoal(worldModel, goal, _activePath.value?.takeIf { it.isPartial }?.waypoints?.lastOrNull())) {
            is PlanningResult.Success -> PlanOutcome(partial.path, null)
            is PlanningResult.Failure -> {
                PlanOutcome(
                    null,
                    when (partial.reason) {
                        AStarGridPlanner.GOAL_ON_OBSTACLE, AStarGridPlanner.GOAL_NEAR_OBSTACLE -> GOAL_BLOCKED
                        AStarGridPlanner.GOAL_WALLED_OFF -> WAY_BLOCKED
                        else -> if (partial.reason.startsWith(WAITING_FOR_PERCEPTION)) partial.reason else "$fullReason; ${partial.reason}"
                    },
                )
            }
        }
    }

    /** The goal towards which it tries the short way first, and since when. */
    private var shortWay: Pair<LocalGoal, Long>? = null

    /**
     * The only way known from end to end goes a long way round, though the goal is near: 18 m round the whole house
     * for 1.8 m straight on whose floor was not seen yet (simulator). Then first towards the goal, over floor seen
     * free as always, and round only when that shows no way on.
     */
    private fun straighterThan(full: PlannedPath, worldModel: NavigationWorldModel, goal: LocalGoal, nowMs: Long): PlannedPath? {
        val directM = hypot(goal.targetX - worldModel.pose.xM, goal.targetY - worldModel.pose.yM)
        if (full.totalLengthM <= directM * LONG_WAY_TIMES + LONG_WAY_M || look.isDoneAt(worldModel.pose, goal)) return null
        val since = shortWay?.takeIf { it.first === goal }?.second ?: nowMs.also { shortWay = goal to it }
        if (nowMs - since !in 0..SHORT_WAY_MS) return null
        // The planner's own partial way would lead round to the goal as well, so this is the straight line itself.
        val map = worldModel.spatialMap
        val pose = worldModel.pose
        val steps = kotlin.math.ceil(directM / (map.resolutionM / 2)).toInt().coerceAtLeast(1)
        val solid = map.solidPoints + map.wallFeet + map.wallEnds + map.deadEnds
        var end = 0
        var isSeen = true
        for (i in 1..steps) {
            val x = pose.xM + (goal.targetX - pose.xM) * i / steps
            val y = pose.yM + (goal.targetY - pose.yM) * i / steps
            val gx = Math.round(x / map.resolutionM) + map.gridWidth / 2
            val gy = Math.round(y / map.resolutionM) + map.gridHeight / 2
            val state = map.cells.getOrNull(gx)?.getOrNull(gy)?.state ?: return null
            // Something known stands in the way.
            if (state == io.github.invinciblexray.andropi.mapping.MapCellState.OCCUPIED || solid.any { hypot(it.first - x, it.second - y) < map.clearanceM }) return null
            if (state != io.github.invinciblexray.andropi.mapping.MapCellState.FREE) isSeen = false
            if (isSeen) end = i
        }
        val way = listOf(0, end).distinct().map { i ->
            val x = pose.xM + (goal.targetX - pose.xM) * i / steps
            val y = pose.yM + (goal.targetY - pose.yM) * i / steps
            io.github.invinciblexray.andropi.nav.planner.Waypoint(x, y, Math.round(x / map.resolutionM) + map.gridWidth / 2, Math.round(y / map.resolutionM) + map.gridHeight / 2)
        }
        return PlannedPath(way, directM * end / steps, isPartial = true)
    }

    /** On the way to a place to look from, because the last one showed no way on. */
    private var isGoingToLook = false

    /**
     * Towards the goal, but not back into a dead end. After a full look around in vain to a place it has not looked
     * from yet, and only when there is none, a dead end is tried again.
     */
    private fun planWay(worldModel: NavigationWorldModel, goal: LocalGoal, nowMs: Long): PlanOutcome {
        noWay?.takeIf { (at, since) -> at === goal && nowMs - since in 0 until NO_WAY_AGAIN_MS && look.isDoneAt(worldModel.pose, goal) }?.let { return it.third }
        noWay = null
        val towards = planTowards(worldModel, goal, nowMs)
        if (goal !== _activeGoal.value && (towards.reason == GOAL_BLOCKED || towards.reason == WAY_BLOCKED)) {
            // Not the goal, only a place on the way to it that was taken from memory: another one will do.
            farWay.blocked(goal, nowMs)
            return PlanOutcome(null, NEXT_PLACE_BLOCKED)
        }
        if (towards.path != null) wayAround(worldModel, goal, nowMs)?.let { return PlanOutcome(it, null) }
        // On the way to a new place, what lies beside the old one is no way on.
        val isBack = isGoingToLook && !look.isGivenUp && towards.path?.takeIf { it.isPartial }?.waypoints?.lastOrNull()?.let { end ->
            look.lookedFrom().any { hypot(it.first - end.xM, it.second - end.yM) < AStarGridPlanner.NEW_PLACE_M }
        } == true
        if (towards.path != null && !isBack || towards.path == null && towards.reason?.startsWith(WAITING_FOR_PERCEPTION) != true) {
            isGoingToLook = false
            return towards
        }
        val isDone = look.isDoneAt(worldModel.pose, goal)
        if (look.isGivenUp || !isDone && !isGoingToLook) return towards
        val lastEnd = _activePath.value?.takeIf { it.isPartial }?.waypoints?.lastOrNull()
        val other = planner.planToNewPlace(worldModel, goal, look.lookedFrom(), lastEnd)
        isGoingToLook = other is PlanningResult.Success
        if (other is PlanningResult.Success) return PlanOutcome(other.path, null)
        if (!isDone) return if (isBack) PlanOutcome(null, WAITING_FOR_PERCEPTION) else towards
        val map = worldModel.spatialMap
        map.earlierPoints += map.deadEnds
        map.deadEnds = emptyList()
        // Standing with no way at all, it need not search ten times a second.
        return planTowards(worldModel, goal, nowMs).also { if (it.path == null) noWay = Triple(goal, nowMs, it) }
    }

    /** The goal for which it leaves a place where the way in the map is closed in truth, and since when. */
    private var leavingFor: Pair<LocalGoal, Long>? = null
    private var lookedInVainMs: Long? = null

    /**
     * The map knows a way to the goal, but here it is closed, and looking all the way round did not open it: that way
     * would hold the rover for good. Then to another place, over floor seen free as always, if a look found the way
     * there open. Null: nothing like that.
     */
    private fun wayAround(worldModel: NavigationWorldModel, goal: LocalGoal, nowMs: Long): PlannedPath? {
        val pose = worldModel.pose
        val since = if (look.isDoneAt(pose, goal)) lookedInVainMs?.takeIf { it <= nowMs } ?: nowMs else null
        lookedInVainMs = since
        val isLeaving = leavingFor?.let { (to, sinceMs) ->
            to === goal && nowMs - sinceMs in 0..LEAVING_MS && look.lookedFrom().any { hypot(it.first - pose.xM, it.second - pose.yM) < AStarGridPlanner.NEW_PLACE_M }
        } == true
        if (!isLeaving) leavingFor = null
        if (look.isGivenUp || !isLeaving && (since == null || nowMs - since < IN_VAIN_MS)) return null
        val lastEnd = _activePath.value?.takeIf { it.isPartial }?.waypoints?.lastOrNull()
        val other = (planner.planToNewPlace(worldModel, goal, look.lookedFrom(), lastEnd) as? PlanningResult.Success)?.path
        if (other != null && isLeaving) return other
        if (other == null || !look.sawOpen(bearingOf(other, pose), pose)) {
            // Not ten times a second.
            lookedInVainMs = nowMs
            return null
        }
        ways.reopen()
        leavingFor = goal to nowMs
        return other
    }

    private var noWay: Triple<LocalGoal, Long, PlanOutcome>? = null

    private val look = LookAround()

    /** Another map or another camera: what was noted about places counts no more. */
    fun forgetPlaces() {
        losingSight.reset()
        look.reset()
    }

    private val noWayReason get() = if (look.hadNoRoom) NavigationSafetyGate.NO_ROOM_TO_TURN else SEEN_NO_WAY
    /** When a direction was last closed for want of room to turn into it; not for ever. */
    private var noRoomClosedMs: Long? = null
    /** Where the last turn on the spot wanted to face. */
    private var spotTurnHeading: Float? = null

    private fun lookAround(worldModel: NavigationWorldModel, goal: LocalGoal, nowMs: Long): MotionCommand? = look.next(worldModel, goal, nowMs, wayOn = { planner.wayOn(worldModel, goal) }) { heading ->
        controller.isOpen(worldModel.pose, heading, worldModel.spatialMap.solidPoints, LOOK_NEED_ROOM_M, worldModel.roverSize.halfWidthM)
    }

    /** Where [path] leads from here. */
    private fun bearingOf(path: PlannedPath, pose: io.github.invinciblexray.andropi.localization.LocalPose): Float {
        val to = path.waypoints.firstOrNull { hypot(it.xM - pose.xM, it.yM - pose.yM) >= PATH_BEARING_M } ?: path.waypoints.last()
        return kotlin.math.atan2(to.yM - pose.yM, to.xM - pose.xM)
    }

    /**
     * Before something plain, where the camera has nothing to follow: turn on, by the gyro, to a way that is known
     * or to the next look. Standing there would never show more.
     */
    private fun lookOnBlind(worldModel: NavigationWorldModel, goal: LocalGoal, nowMs: Long): MotionCommand {
        val path = planWay(worldModel, goal, nowMs).path
        _activePath.value = path
        val heading = path?.takeIf { !it.isEmpty }?.let { bearingOf(it, worldModel.pose) }
            ?.takeIf { !look.isCircling(worldModel.pose, goal) && !look.sawClosed(it, worldModel.pose) }
        fun touches(turn: MotionCommand) = BodyRoom.turnTouches(turn.angularVelocityRadS, worldModel)
        val toWay = heading?.let { turnOnTheSpot(it, worldModel, nowMs) }?.takeUnless(::touches)
        var turn: MotionCommand? = null
        if (heading == null || !look.isFacingBlind(heading, worldModel.pose, nowMs)) {
            turn = toWay ?: lookAround(worldModel, goal, nowMs)
            // This look cannot be had from here: go on with the next one.
            if (turn != null && touches(turn) && look.skipForNoRoom(nowMs)) turn = null
        }
        val isOver = safetyGate.isBlindTurnUsedUp || look.isDone && turn == null
        stateMachine.transition(NavigationState.STOPPING, if (isOver) noWayReason else LOOKING_BLIND, nowMs)
        return turn ?: MotionCommand.STOP.copy(source = WAITING_FOR_PERCEPTION)
    }

    /** Since when the rover is just outside the tolerance of its goal. */
    private var almostThereMs: Long? = null
    private var almostThereTickMs: Long? = null

    /** Since when the planner says the same again and again that nothing leads to the goal: from when on, and the last time. */
    private var blockedMs: Pair<Long, Long>? = null

    private fun blockedForMs(nowMs: Long): Long {
        val since = blockedMs?.takeIf { nowMs - it.second in 0..TICK_GAP_MS }?.first ?: nowMs
        blockedMs = since to nowMs
        return nowMs - since
    }

    /**
     * Just outside the tolerance and still not in after [ALMOST_THERE_MS]: turning about there would go on without end.
     * Time in which it was held or could not see does not count: then it did not try.
     */
    private fun isAsNearAsItGets(distanceM: Float, goal: LocalGoal, isHeld: Boolean, nowMs: Long): Boolean {
        val gapMs = nowMs - (almostThereTickMs ?: nowMs)
        almostThereTickMs = nowMs
        if (isHeld || gapMs !in 0..TICK_GAP_MS) almostThereMs = almostThereMs?.plus(gapMs)
        if (distanceM > goal.positionToleranceM + ALMOST_THERE_M) {
            almostThereMs = null
            return false
        }
        val since = almostThereMs?.takeIf { it <= nowMs } ?: nowMs.also { almostThereMs = it }
        return nowMs - since >= ALMOST_THERE_MS
    }

    private fun arrive(distanceM: Float, nowMs: Long): MotionCommand {
        val isInside = distanceM <= (_activeGoal.value?.positionToleranceM ?: 0f)
        stateMachine.transition(
            NavigationState.GOAL_REACHED,
            if (isInside) "Reached goal tolerance zone ($distanceM m)" else "Stopped as near to the goal as it gets: ${"%.2f".format(distanceM)} m",
            nowMs,
        )
        _activeGoal.value = null
        _activePath.value = null
        resetStallWindow()
        return MotionCommand.STOP.copy(source = "GOAL_REACHED")
    }

    /** The next command along [path], or null when no direction is free. */
    private fun driveAlong(path: PlannedPath, worldModel: NavigationWorldModel, goal: LocalGoal, speedLimitMps: Float, nowMs: Long): MotionCommand? {
        val pose = worldModel.pose
        val way = ways.choose(path, pose, worldModel.spatialMap, worldModel.roverSize.halfWidthM, mayDrive = true) ?: return null
        if (!way.drive) return turnOnTheSpot(way.headingRad, worldModel, nowMs)
        val yaw = Math.toRadians(pose.yawDeg.toDouble()).toFloat()
        val asked = controller.forwardSpeed(speedLimitMps, way.headingRad - yaw, hypot(goal.targetX - pose.xM, goal.targetY - pose.yM))
        val w = steer.turnRate(asked, way.headingRad, yaw, pose.timestampNs / 1_000_000L)
        // In a curve its inner wheel stands, so the rover goes only as fast as it can turn.
        val v = if (w == 0f) asked else minOf(asked, kotlin.math.abs(w) * RoverCommandSender.DEFAULT_TRACK_M / 2)
        // Its side would come too close in the curve: turn on the spot instead of being stopped half way.
        if (w != 0f && safetyGate.wouldTouch(v, w, worldModel)) return turnOnTheSpot(way.headingRad, worldModel, nowMs)
        return MotionCommand(linearVelocityMps = v, angularVelocityRadS = w, source = "AUTONOMOUS_NAV", timestampNs = nowMs * 1_000_000L)
    }

    private fun turnTo(headingRad: Float, pose: io.github.invinciblexray.andropi.localization.LocalPose): Double =
        Math.IEEEremainder(headingRad - Math.toRadians(pose.yawDeg.toDouble()), 2 * Math.PI)

    /** The path follower turns the short way. All turns on the spot need one rule for the side, or two of them undo each other. */
    private fun pastWall(command: MotionCommand, path: PlannedPath, pose: io.github.invinciblexray.andropi.localization.LocalPose): MotionCommand {
        if (command.linearVelocityMps != 0f || command.angularVelocityRadS == 0f) return command
        val errorDeg = Math.toDegrees(turnTo(bearingOf(path, pose), pose))
        val isLeft = look.isTurnLeft(errorDeg, pose)
        return if (isLeft == errorDeg > 0) command
        else command.copy(angularVelocityRadS = kotlin.math.abs(command.angularVelocityRadS) * if (isLeft) 1 else -1)
    }

    private fun turnOnTheSpot(headingRad: Float, worldModel: NavigationWorldModel, nowMs: Long): MotionCommand {
        spotTurnHeading = headingRad
        val error = turnTo(headingRad, worldModel.pose)
        return MotionCommand(
            angularVelocityRadS = if (look.isTurnLeft(Math.toDegrees(error), worldModel.pose)) LOOK_TURN_RAD_S else -LOOK_TURN_RAD_S,
            source = "TURN_TO_PATH",
            timestampNs = nowMs * 1_000_000L,
        )
    }

    private val turnSteps = io.github.invinciblexray.andropi.nav.control.TurnSteps()
    /** What it has learned about how far this rover turns in a step, for the log. */
    val turnsLearned: String get() = turnSteps.learned
    /** Smallest distance seen between the clock of the pictures and the one of the ticks. */
    private var pictureClockMs: Long? = null

    /** When the picture behind [pose] was taken, on the clock of [nowMs]. Taken too early rather than too late: then it only waits longer. */
    private fun takenMs(pose: io.github.invinciblexray.andropi.localization.LocalPose, nowMs: Long): Long {
        val poseMs = pose.timestampNs / 1_000_000L
        val least = minOf(pictureClockMs ?: Long.MAX_VALUE, nowMs - poseMs)
        pictureClockMs = least
        return poseMs + least - PICTURE_AGE_MS
    }

    /**
     * The rover turns on the spot at about 200 degrees a second whatever rate is asked, and its
     * heading arrives some 0.3 s late: a continuous turn swings past its target again and again.
     * So it turns in short steps, stands still until the heading is current, and learns how far each step really went.
     */
    private fun inSteps(command: MotionCommand?, pose: io.github.invinciblexray.andropi.localization.LocalPose, nowMs: Long): MotionCommand? {
        val errorDeg = if (command?.source == "TURN_TO_PATH") spotTurnHeading?.let { Math.toDegrees(turnTo(it, pose)) } else null
        return turnSteps.next(command, errorDeg, pose.yawDeg, takenMs(pose, nowMs), nowMs)
    }

    /** A turn on the spot that goes round the long way, because the short one has no room. */
    private class OtherSide(val isLeft: Boolean, val xM: Float, val yM: Float, val sinceMs: Long) {
        var isOver = false
    }

    private var otherSide: OtherSide? = null
    /** The turn on the spot that is wanted now, 0 for none. */
    private var lastSpotTurn = 0f

    private fun roundTheOtherSide(c: MotionCommand, pose: io.github.invinciblexray.andropi.localization.LocalPose, nowMs: Long): MotionCommand {
        val isSpotTurn = c.linearVelocityMps == 0f && c.angularVelocityRadS != 0f
        val o = otherSide
        // Once it drives or looks around it is over; a pause between two steps is not.
        if (o != null && (c.linearVelocityMps != 0f || nowMs - o.sinceMs !in 0..OTHER_SIDE_MS || hypot(o.xM - pose.xM, o.yM - pose.yM) >= CURVE_AGAIN_M)) o.isOver = true
        val turned = if (isSpotTurn && o != null && !o.isOver && c.source != LookAround.SOURCE) {
            c.copy(angularVelocityRadS = kotlin.math.abs(c.angularVelocityRadS) * if (o.isLeft) 1 else -1)
        } else c
        lastSpotTurn = if (isSpotTurn) turned.angularVelocityRadS else 0f
        return turned
    }

    /** There is no room for the turn it wants. */
    private fun findOtherWay(worldModel: NavigationWorldModel, nowMs: Long) {
        val pose = worldModel.pose
        // This look cannot be had from here: go on with the next one.
        if (look.skipForNoRoom(nowMs)) return
        // A corner is held on this side only: round the long way it gets there too. Not twice at one place, or it would go to and fro.
        val wanted = lastSpotTurn
        val isTried = otherSide?.let { nowMs - it.sinceMs in 0..OTHER_SIDE_AGAIN_MS && hypot(it.xM - pose.xM, it.yM - pose.yM) < CURVE_AGAIN_M } == true
        if (wanted != 0f && !isTried && !io.github.invinciblexray.andropi.nav.safety.BodyRoom.turnTouches(-wanted, worldModel)) {
            otherSide = OtherSide(isLeft = wanted < 0f, pose.xM, pose.yM, nowMs)
            return
        }
        spotTurnHeading?.let { ways.close(it, pose) }
        noRoomClosedMs = nowMs
    }

    /** Turning faster than this while it drives, the camera sees no way any more and the rover has to stop (measured from 25 degrees a second on). */
    private fun seeing(c: MotionCommand): MotionCommand =
        if (c.linearVelocityMps <= 0f || kotlin.math.abs(c.angularVelocityRadS) <= SEEING_TURN_RAD_S) c
        else c.copy(angularVelocityRadS = c.angularVelocityRadS.coerceIn(-SEEING_TURN_RAD_S, SEEING_TURN_RAD_S))

    /** Where and when it last had to turn on the spot instead of driving a curve. */
    private var turnedForCurve: Triple<Float, Float, Long>? = null

    /** A curve the gate would stop: it would take the speed out and leave a turn on the spot without steps, wide of its mark. */
    private fun touchingNothing(c: MotionCommand, path: PlannedPath, worldModel: NavigationWorldModel, nowMs: Long): MotionCommand {
        if (c.linearVelocityMps <= 0f || c.angularVelocityRadS == 0f || !safetyGate.wouldTouch(c.linearVelocityMps, c.angularVelocityRadS, worldModel)) return c
        val heading = bearingOf(path, worldModel.pose)
        // Having gone back to have room for that turn it has to turn, though from there it nearly points the right way:
        // it drove straight back to where it had no room, to and fro (seen in the simulator).
        val isAgain = turnedForCurve?.let { (x, y, ms) -> nowMs - ms in 0..CURVE_AGAIN_MS && hypot(worldModel.pose.xM - x, worldModel.pose.yM - y) < CURVE_AGAIN_M } == true
        val facing = if (isAgain) CURVE_AGAIN_RAD else WayChooser.FACING_RAD
        return when {
            kotlin.math.abs(turnTo(heading, worldModel.pose)) > facing -> {
                if (!isAgain) turnedForCurve = Triple(worldModel.pose.xM, worldModel.pose.yM, nowMs)
                turnOnTheSpot(heading, worldModel, nowMs)
            }
            // It already points there: past what stands beside it straight on, if that is free.
            !safetyGate.wouldTouch(c.linearVelocityMps, 0f, worldModel) -> c.copy(angularVelocityRadS = 0f)
            else -> c
        }
    }

    /** The sender refuses a whole command that turns too fast, and the next one would be the same. */
    private fun withinLimit(c: MotionCommand): MotionCommand {
        // No motor turns an inner wheel slowly backwards. Asked for that the rover drives another
        // curve than the one the safety gate looked at, so that wheel stands instead.
        val most = if (c.linearVelocityMps > 0f) {
            2 * c.linearVelocityMps / commandSender.trackWidthM
        } else Float.MAX_VALUE
        val (v, w) = io.github.invinciblexray.andropi.nav.control.SteerInSteps.withinLimit(c.linearVelocityMps, c.angularVelocityRadS.coerceIn(-most, most))
        return if (w == c.angularVelocityRadS) c else c.copy(linearVelocityMps = v, angularVelocityRadS = w)
    }

    private fun resetStallWindow() {
        stallForwardMs = 0L
        lastForwardSentMs = null
        motorStart?.forget()
    }

    /**
     * The goal of a drive that is under way moves with what it follows. Unlike [setGoal] this forgets nothing
     * of the drive: above all not that the pose has stopped advancing.
     */
    fun moveGoal(goal: LocalGoal, worldModel: NavigationWorldModel, nowMs: Long = System.currentTimeMillis()): GoalValidationResult {
        if (_activeGoal.value == null) return setGoal(goal, worldModel, nowMs)
        val validation = GoalValidator.validate(goal, worldModel)
        if (!validation.isValid) return validation
        takeGoal(goal)
        look.applyTo(worldModel)
        _activePath.value = planWay(worldModel, goal, nowMs).path
        return validation
    }

    fun clearGoal(reason: String = "Goal cleared by operator") {
        _activeGoal.value = null
        _activePath.value = null
        resetStallWindow()
        if (stateMachine.currentState == NavigationState.NAVIGATING ||
            stateMachine.currentState == NavigationState.AVOIDING ||
            stateMachine.currentState == NavigationState.SLOWING
        ) {
            stateMachine.transition(NavigationState.IDLE, reason)
        }
    }

    /** Counts every stop, so that one pressed while the last is just being cleared is not cleared with it. */
    private val stops = java.util.concurrent.atomic.AtomicInteger()
    private val stopLock = Any()

    fun triggerEmergencyStop(reason: String = "Operator Emergency Stop") = synchronized(stopLock) {
        stops.incrementAndGet()
        manualEmergencyStop = true
        pendingClearEstop = false
        dropManualCommand()
        _activeGoal.value = null
        _activePath.value = null
        stateMachine.transition(NavigationState.ESTOP, reason)
    }

    /** Operator's Clear. Without an active E-stop it does nothing, so it cannot release a later one. */
    fun clearEmergencyStop() = synchronized(stopLock) {
        pendingClearEstop = manualEmergencyStop || stateMachine.currentState == NavigationState.ESTOP
    }

    /** A command from before or during a stop must never drive the rover after it. */
    private fun dropManualCommand() {
        manualSlot?.let { slot -> slot.expiresAtMs?.let { holdThroughEstop(slot.command, it) } }
        manualSlot = null
    }

    /**
     * A button held during an E-stop has to be let go first. The app tells when that happens. The
     * backend may not, so there a gap longer than [REMOTE_HOLD_MS] counts as letting go.
     */
    private fun holdThroughEstop(command: MotionCommand, untilMs: Long) {
        heldThroughEstop = true
        heldUntilMs = if (command.source == REMOTE_MANUAL) untilMs else Long.MAX_VALUE
    }

    /** Drops the old teleoperation slot when leaving Manual mode. */
    fun clearManualCommandForModeSwitch() {
        manualSlot = null
    }

    /**
     * Sets the teleoperation command. With [holdMs] it is a held button: it drives only while it is
     * refreshed within that time. Motion is refused during an E-stop.
     */
    fun setManualCommand(command: MotionCommand?, holdMs: Long? = null, nowMs: Long = System.currentTimeMillis()) {
        val isMotion = command != null && (command.linearVelocityMps != 0f || command.angularVelocityRadS != 0f)
        if (!isMotion) {
            heldThroughEstop = false
        } else if (manualEmergencyStop || stateMachine.currentState == NavigationState.ESTOP) {
            if (holdMs != null) holdThroughEstop(command, nowMs + holdMs)
            return
        } else if (holdMs != null && heldThroughEstop) {
            if (nowMs <= heldUntilMs) return holdThroughEstop(command, nowMs + holdMs)
            heldThroughEstop = false
        }
        manualSlot = command?.let { ManualSlot(it, if (isMotion && holdMs != null) nowMs + holdMs else null) }
    }

    /**
     * Follows the rover's own E-stop latch. It outlives an app restart, so a latch this app did not
     * set itself counts as an operator's stop: only Clear may release it.
     */
    private fun followRoverLatch(latched: Boolean?, isTransportConnected: Boolean, nowMs: Long) {
        if (!isTransportConnected) {
            roverLatched = null
            latchedByApp = false
            clearSentAtMs = null
            return
        }
        if (latched == null) return
        roverLatched = latched
        // Telemetry that was already on its way when Clear was sent still says "latched".
        val justCleared = clearSentAtMs?.let { nowMs - it in 0 until CLEAR_SETTLE_MS } == true
        if (latched && !latchedByApp && !justCleared && !manualEmergencyStop) {
            triggerEmergencyStop(ROVER_LATCH_REASON)
        }
    }

    /**
     * Called when transport link is lost. Clears active manual commands and transitions to LINK_LOST.
     */
    fun onTransportDisconnected(nowMs: Long = System.currentTimeMillis()) {
        roverLatched = null
        latchedByApp = false // the next connection may find a latch that somebody else set
        manualSlot = null
        _activeGoal.value = null
        _activePath.value = null
        if (stateMachine.currentState != NavigationState.ESTOP && stateMachine.currentState != NavigationState.FAULT) {
            stateMachine.transition(NavigationState.LINK_LOST, "ESP32 transport disconnected", nowMs)
        }
    }

    /**
     * Primary deterministic navigation tick running at 5-10 Hz.
     */
    suspend fun tick(
        worldModel: NavigationWorldModel,
        safetyState: SafetyState,
        isTransportConnected: Boolean,
        nowMs: Long = System.currentTimeMillis(),
    ): ArbitratedCommand {
        val telemetryAgeMs = safetyState.telemetryTimestampMs?.let { nowMs - it }
        val safetyEvaluationAgeMs = nowMs - safetyState.evaluatedAtMs
        val recoveryPrerequisitesVerified = isTransportConnected &&
            !safetyState.isEmergencyStop && !safetyState.holdStill &&
            telemetryAgeMs != null && telemetryAgeMs in 0..1_000L &&
            safetyEvaluationAgeMs in 0..1_000L &&
            (nowMs - worldModel.timestampMs) in 0..1_000L &&
            worldModel.pose.trackingState != TrackingQuality.LOST &&
            worldModel.geometryTrust != GeometryTrustLevel.UNTRUSTED

        // After a short trouble everything below goes by "hold still" until the rover knows its surroundings again.
        val evaluated = safetyState
        @Suppress("NAME_SHADOWING")
        val safetyState = NativeDecide.unless(manualEmergencyStop || !isTransportConnected) {
            hold.next(evaluated, recoveryPrerequisitesVerified, worldModel.timestampMs, nowMs)
        }
        val heldMs = hold.lastsMs(nowMs)
        if (heldMs != null && heldMs >= HOLD_KEEPS_BUTTON_MS && manualSlot?.expiresAtMs != null) {
            // Nobody expects a button to work again after so long: it has to be pressed anew. A command that does
            // not expire is the backend's STOP, and that must stay.
            dropManualCommand()
        }
        isHeldTooLong = heldMs != null && heldMs >= HOLD_KEEPS_GOAL_MS
        if (isHeldTooLong && _activeGoal.value != null) {
            // Trouble that comes and goes never lasts long enough for an E-stop. Nobody expects the rover to set
            // off minutes later, and somebody may have moved it.
            clearGoal(HELD_TOO_LONG)
        }
        // Standing still here says nothing about the motors; but trouble without end must not hide that they fail.
        if (heldMs != null && !hold.isRepeated) resetStallWindow()

        followRoverLatch(safetyState.firmwareEstopLatched, isTransportConnected, nowMs)
        // Everything else that is untrusted is told to the operator as such.
        val mayLookBlind = _activeGoal.value != null && worldModel.isNothingToFollow && worldModel.geometryTrust == GeometryTrustLevel.UNTRUSTED &&
            !safetyState.holdStill && worldModel.isLocalizationValid && !worldModel.isStale(nowMs)

        if (stateMachine.currentState == NavigationState.ESTOP) {
            // All three at one moment: a STOP pressed between them would pass for the old one and be cleared with it.
            val (stopsBefore, explicitClearRequired, isClearAsked) = synchronized(stopLock) { Triple(stops.get(), manualEmergencyStop, pendingClearEstop) }
            if (recoveryPrerequisitesVerified && (!explicitClearRequired || isClearAsked)) {
                // Never release either software or firmware E-stop until fresh, connected
                // telemetry and navigation prerequisites establish that the cause cleared.
                // Nothing to release on the rover when neither the operator nor the app latched it.
                val roverNeedsClear = explicitClearRequired || latchedByApp
                if (!roverNeedsClear || commandSender.sendClearEstop(nowMs)) synchronized(stopLock) {
                    // The operator may have pressed STOP again while that was sent: then the stop stays, and is sent again below.
                    if (stops.get() == stopsBefore) {
                        if (roverNeedsClear) clearSentAtMs = nowMs
                        manualEmergencyStop = false
                        pendingClearEstop = false
                        latchedByApp = false
                        stateMachine.transition(NavigationState.IDLE, "Safety prerequisites freshly verified", nowMs)
                    }
                }
            }
        }

        // 1. High-Priority Platform Safety Checks
        if (manualEmergencyStop || safetyState.isEmergencyStop) {
            dropManualCommand()
            _activeGoal.value = null
            _activePath.value = null
            stateMachine.transition(NavigationState.ESTOP, safetyState.reasons.firstOrNull() ?: "E-Stop active", nowMs)
        } else if (!isTransportConnected) {
            manualSlot = null // Never retain manual motion command across link loss
            stateMachine.transition(NavigationState.LINK_LOST, "ESP32 transport disconnected", nowMs)
        } else if (stateMachine.currentState == NavigationState.LINK_LOST) {
            // Transport just restored: hold vehicle stationary in READY/STOPPING state
            stateMachine.transition(NavigationState.READY, "Transport restored; held stationary awaiting navigation command", nowMs)
        } else if (worldModel.pose.trackingState == TrackingQuality.LOST) {
            stateMachine.transition(NavigationState.LOCALIZATION_LOST, "Visual-inertial tracking lost", nowMs)
        } else if (worldModel.geometryTrust == GeometryTrustLevel.UNTRUSTED && !mayLookBlind) {
            stateMachine.transition(NavigationState.PERCEPTION_UNCERTAIN, worldModel.visionProblem ?: "Perception geometry untrusted", nowMs)
        }

        followPlaces()
        val finalGoal = _activeGoal.value
        val currentGoal = finalGoal?.let { farWay.towards(it, worldModel.pose, places, nowMs) }
        if (currentGoal !== towards) {
            // Another piece of the way. A new goal has its first path already, made for the goal itself.
            if (towards != null || currentGoal !== finalGoal) _activePath.value = null
            towards = currentGoal
        }
        var autonomousProposed = MotionCommand.STOP

        // 2. Autonomous Navigation Processing
        val estopActive = stateMachine.currentState == NavigationState.ESTOP
        if (currentGoal != null) look.applyTo(worldModel)
        if (currentGoal != null && currentGoal.valid && !estopActive && !manualEmergencyStop && isTransportConnected && mayLookBlind) {
            val distToGoal = hypot(currentGoal.targetX - worldModel.pose.xM, currentGoal.targetY - worldModel.pose.yM)
            // It was measured up to where the picture ended, and it has stood since.
            autonomousProposed = if (currentGoal === finalGoal && distToGoal <= currentGoal.positionToleranceM) arrive(distToGoal, nowMs) else lookOnBlind(worldModel, currentGoal, nowMs)
        } else if (currentGoal != null && currentGoal.valid && !estopActive && !manualEmergencyStop && isTransportConnected && worldModel.isNavigable) {
            val distToGoal = hypot(currentGoal.targetX - worldModel.pose.xM, currentGoal.targetY - worldModel.pose.yM)

            // Check if arrived at goal
            if (currentGoal === finalGoal && (distToGoal <= currentGoal.positionToleranceM || isAsNearAsItGets(distToGoal, currentGoal, safetyState.holdStill, nowMs))) {
                autonomousProposed = arrive(distToGoal, nowMs)
            } else if (isOdometryStalled(worldModel, nowMs)) {
                // N1: forward motion has been commanded for > STALL_WINDOW_MS but the pose did
                // not advance. Commanded motion is not measured motion: never keep driving
                // blind toward a goal the localizer cannot confirm we are approaching.
                val moved = seenMovingM(worldModel.pose)
                _activeGoal.value = null
                _activePath.value = null
                resetStallWindow()
                stateMachine.transition(
                    NavigationState.LOCALIZATION_LOST,
                    "$ODOMETRY_STALLED: told to drive for ${STALL_WINDOW_MS / 1000f} s, but the camera saw only ${"%.2f".format(moved)} m. " +
                        "The floor has no pattern, or the motors do not start (Settings: Autonomous min PWM). Goal cleared",
                    nowMs,
                )
                autonomousProposed = MotionCommand.STOP.copy(source = ODOMETRY_STALLED)
            } else if (safetyState.holdStill) {
                // The goal and its path stay: driving goes on with the next clear picture.
                stateMachine.transition(NavigationState.STOPPING, safetyState.reasons.lastOrNull() ?: "Holding still", nowMs)
                autonomousProposed = MotionCommand.STOP.copy(source = "HOLD_STILL")
            } else {
                // N2: while there is no path, or only a partial (frontier) path, re-plan every
                // tick so the route grows with the map; hold STOP if no progress is possible.
                val pathBeforeTick = _activePath.value
                var waitingReason: String? = null
                if (pathBeforeTick == null || pathBeforeTick.isPartial) {
                    val outcome = planWay(worldModel, currentGoal, nowMs)
                    _activePath.value = outcome.path
                    if (outcome.path == null) waitingReason = outcome.reason
                }

                val isBlocked = _activePath.value == null && (waitingReason == GOAL_BLOCKED || waitingReason == WAY_BLOCKED)
                val blockedForMs = if (isBlocked) blockedForMs(nowMs) else 0L
                if (_activePath.value == null && waitingReason == GOAL_BLOCKED && currentGoal === finalGoal &&
                    distToGoal <= currentGoal.positionToleranceM + BLOCKED_GOAL_NEAR_M && blockedForMs >= BLOCKED_SURE_MS
                ) {
                    // Something stands beside the goal and it is almost there: nearer it will not get. One wrong point is no such thing.
                    autonomousProposed = arrive(distToGoal, nowMs)
                } else if (_activePath.value == null) {
                    // Hold STOP; the goal stays active so the next tick re-plans as the map grows.
                    val reason = waitingReason ?: "No path available"
                    val isWaiting = reason.startsWith(WAITING_FOR_PERCEPTION)
                    // One misplaced point can close every way in the map, and standing there nothing would ever correct it.
                    val isShutIn = reason == WAY_BLOCKED && blockedForMs >= SHUT_IN_MS
                    val turn = if (isWaiting || isShutIn) lookAround(worldModel, currentGoal, nowMs) else null
                    stateMachine.transition(
                        NavigationState.STOPPING,
                        when {
                            turn != null -> LOOKING_AROUND
                            isWaiting && look.isDone -> noWayReason
                            isWaiting || reason == GOAL_BLOCKED || reason == WAY_BLOCKED || reason == NEXT_PLACE_BLOCKED -> reason
                            else -> "NO_PATH: $reason"
                        },
                        nowMs,
                    )
                    autonomousProposed = turn
                        ?: MotionCommand.STOP.copy(source = if (isWaiting) WAITING_FOR_PERCEPTION else "NO_PATH")
                } else if (isAtPartialPathEnd(_activePath.value, worldModel)) {
                    // At the edge of known-free space: wait for perception instead of spinning on
                    // a sub-lookahead target or entering unknown cells.
                    val turn = lookAround(worldModel, currentGoal, nowMs)
                    stateMachine.transition(
                        NavigationState.STOPPING,
                        if (turn != null) LOOKING_AROUND
                        else if (look.isDone) noWayReason
                        else "$WAITING_FOR_PERCEPTION: at nearest known-free cell, goal still behind unknown space",
                        nowMs,
                    )
                    autonomousProposed = turn ?: MotionCommand.STOP.copy(source = WAITING_FOR_PERCEPTION)
                } else {
                    // Tactical Avoidance & Corridor Assessment
                    // Starting and turning take the camera its measure of speed for a moment. What it saw
                    // free just before is still there.
                    val isUsedUp = worldModel.isStandingAllowance && blindStarts.isUsedUp(worldModel.pose, BodyRoom.isAheadFree(worldModel), nowMs)
                    val isOpen = worldModel.recommendedCorridor != RecommendedCorridor.NONE_AVAILABLE && !isUsedUp
                    val isRefused = refusedWays.isClosed(worldModel.pose, nowMs)
                    if (isOpen) wayOpenMs = nowMs
                    val isStillOpen = worldModel.isWayAheadUnmeasured && nowMs - wayOpenMs in 0..WAY_OPEN_MS
                    val avoidanceAction = avoidance.evaluate(
                        when {
                            isRefused -> worldModel.copy(recommendedCorridor = RecommendedCorridor.NONE_AVAILABLE, wayClosedBy = NavigationSafetyGate.TOO_CLOSE_BESIDE)
                            isUsedUp -> worldModel.copy(recommendedCorridor = RecommendedCorridor.NONE_AVAILABLE)
                            isStillOpen -> worldModel.copy(recommendedCorridor = RecommendedCorridor.CENTER_CREEP)
                            else -> worldModel
                        }, _activePath.value, nowMs,
                    )
                    var effectiveSpeedLimit = controller.maxLinearVelocityMps

                    when (avoidanceAction) {
                        AvoidanceAction.Clear -> {
                            stateMachine.transition(NavigationState.NAVIGATING, "Path clear", nowMs)
                        }
                        is AvoidanceAction.SlowDown -> {
                            stateMachine.transition(NavigationState.SLOWING, avoidanceAction.reason, nowMs)
                            effectiveSpeedLimit = avoidanceAction.speedLimitMps
                        }
                        is AvoidanceAction.Stop -> {
                            stateMachine.transition(NavigationState.STOPPING, avoidanceAction.reason, nowMs)
                            effectiveSpeedLimit = 0.0f
                            // The map may know by now what closed the way: look for a path around it.
                            if (avoidanceAction.turnAllowed) _activePath.value = planWay(worldModel, currentGoal, nowMs).path
                        }
                        is AvoidanceAction.EmergencyBrake -> {
                            stateMachine.transition(NavigationState.STOPPING, avoidanceAction.reason, nowMs)
                            effectiveSpeedLimit = 0.0f
                        }
                        is AvoidanceAction.ReplanRequired -> {
                            stateMachine.transition(NavigationState.REPLANNING, avoidanceAction.reason, nowMs)
                            // Trigger dynamic replan (full path first, frontier subgoal fallback)
                            val replan = planWay(worldModel, currentGoal, nowMs)
                            _activePath.value = replan.path
                            if (replan.path != null) {
                                stateMachine.transition(NavigationState.NAVIGATING, "Replanned around obstacle", nowMs)
                            } else {
                                val blocked = replan.reason == GOAL_BLOCKED || replan.reason == WAY_BLOCKED || replan.reason == NEXT_PLACE_BLOCKED
                                stateMachine.transition(
                                    NavigationState.STOPPING, if (blocked) replan.reason!! else "Replan failed: ${replan.reason}", nowMs,
                                )
                                effectiveSpeedLimit = 0.0f
                            }
                        }
                    }

                    // Compute motion intent if path is available and speed > 0
                    val activeOrReplannedPath = _activePath.value
                    if (activeOrReplannedPath != null && activeOrReplannedPath.isPartial) {
                        // Frontier pursuit: creep speed only.
                        effectiveSpeedLimit = minOf(effectiveSpeedLimit, FRONTIER_CREEP_SPEED_MPS)
                    }
                    val wayAheadClosed = (avoidanceAction as? AvoidanceAction.Stop)?.turnAllowed == true
                    val isSettled = worldModel.isStandingAllowance || !worldModel.isWayAheadUnmeasured
                    // Something measured stands ahead: slowly past it, on places seen free, instead of
                    // standing until the whole way straight ahead is free.
                    if (wayAheadClosed && worldModel.isKnownThingAhead && !isRefused) effectiveSpeedLimit = FRONTIER_CREEP_SPEED_MPS
                    if (noRoomClosedMs?.let { nowMs - it !in 0..RefusedWays.CLOSED_MS } == true) {
                        ways.reopen()
                        noRoomClosedMs = null
                    }
                    val mayDrive = activeOrReplannedPath != null && !activeOrReplannedPath.isEmpty && effectiveSpeedLimit > 0.0f
                    val isCircling = activeOrReplannedPath?.isPartial == true && look.isCircling(worldModel.pose, currentGoal)
                    // Before all looks are done: back to where one of them found nothing would undo the others.
                    val isBackToClosed = activeOrReplannedPath != null && !activeOrReplannedPath.isEmpty && look.isUnderWay(worldModel.pose, currentGoal) &&
                        (isCircling || look.sawClosed(bearingOf(activeOrReplannedPath, worldModel.pose), worldModel.pose))
                    if (wayAheadClosed && isSettled && activeOrReplannedPath != null && !activeOrReplannedPath.isEmpty &&
                        kotlin.math.abs(turnTo(bearingOf(activeOrReplannedPath, worldModel.pose), worldModel.pose)) <= maxOf(Math.toRadians(LookAround.TOLERANCE_DEG), WayChooser.FACING_RAD.toDouble())
                    ) look.closeFacing(worldModel.pose)
                    val drive = if (activeOrReplannedPath != null && mayDrive && !isBackToClosed) {
                        // The path is checked and keeps clear of everything; only past something close it takes a look at every curve.
                        if (wayAheadClosed || ways.isGoingAround(worldModel.pose)) driveAlong(activeOrReplannedPath, worldModel, currentGoal, effectiveSpeedLimit, nowMs)
                        else controller.computeMotion(
                            path = activeOrReplannedPath, currentPose = worldModel.pose, goal = currentGoal, speedLimitMps = effectiveSpeedLimit, nowMs = nowMs,
                        ).toMotionCommand().let { pastWall(it, activeOrReplannedPath, worldModel.pose) }.let { touchingNothing(seeing(it), activeOrReplannedPath, worldModel, nowMs) }
                    } else null
                    blindStarts.note(
                        worldModel.pose, drivesForward = drive != null && drive.linearVelocityMps > 0f, isAllowance = worldModel.isStandingAllowance,
                        isMeasuredFree = isOpen && !worldModel.isStandingAllowance, nowMs = nowMs,
                    )
                    if (drive != null) {
                        if (!wayAheadClosed) look.interrupt()
                        if (wayAheadClosed && drive.linearVelocityMps > 0f) {
                            look.interrupt()
                            stateMachine.transition(NavigationState.AVOIDING, PASSING, nowMs)
                        }
                        autonomousProposed = drive
                    } else {
                        val isWaiting = stateMachine.snapshot.value.reason.contains(WAITING_FOR_PERCEPTION)
                        // Once it looks to the sides, turning back to the path would undo every look.
                        var turn = if (wayAheadClosed && !isCircling && activeOrReplannedPath != null && (
                                !look.isUnderWay(worldModel.pose, currentGoal) || look.sawOpen(bearingOf(activeOrReplannedPath, worldModel.pose), worldModel.pose)
                            )
                        ) {
                            ways.choose(activeOrReplannedPath, worldModel.pose, worldModel.spatialMap, worldModel.roverSize.halfWidthM, mayDrive = false, isSettled = isSettled)
                                ?.let { turnOnTheSpot(it.headingRad, worldModel, nowMs) }
                        } else null
                        if (turn != null) {
                            look.interrupt()
                        } else if (wayAheadClosed || mayDrive) {
                            // Already facing the path and yet not free, with nothing in the map to go around:
                            // standing here would never show more. Look to the sides.
                            turn = lookAround(worldModel, currentGoal, nowMs)
                            if (turn != null) stateMachine.transition(NavigationState.STOPPING, LOOKING_AROUND, nowMs)
                            else if (look.isDone) stateMachine.transition(NavigationState.STOPPING, noWayReason, nowMs)
                        } else {
                            look.interrupt()
                        }
                        autonomousProposed = turn ?: MotionCommand.STOP.copy(
                            source = if (isWaiting) WAITING_FOR_PERCEPTION else "STOPPED_${stateMachine.currentState}",
                        )
                    }
                }
            }
            // The path follower turns on the spot too, without a heading of its own.
            if (autonomousProposed.source != "TURN_TO_PATH") {
                spotTurnHeading = Math.toRadians(worldModel.pose.yawDeg.toDouble()).toFloat() + kotlin.math.sign(autonomousProposed.angularVelocityRadS) * NO_ROOM_TURN_RAD
            }
            autonomousProposed = backingOff.check(roundTheOtherSide(autonomousProposed, worldModel.pose, nowMs), worldModel, nowMs)
            when (backingOff.doing) {
                BackingOff.Doing.SETTLING -> stateMachine.transition(NavigationState.AVOIDING, BACKING_OFF, nowMs)
                BackingOff.Doing.GOING_BACK -> {
                    refusedWays.wentBack(worldModel.pose)
                    ways.wentBack(worldModel.pose)
                    stateMachine.transition(NavigationState.AVOIDING, BACKING_OFF, nowMs)
                }
                BackingOff.Doing.GOING_ON -> stateMachine.transition(NavigationState.AVOIDING, GOING_ON, nowMs)
                BackingOff.Doing.NO_ROOM -> {
                    stateMachine.transition(NavigationState.STOPPING, NavigationSafetyGate.NO_ROOM_TO_TURN, nowMs)
                    if (backingOff.needsOtherWay(nowMs)) findOtherWay(worldModel, nowMs)
                }
                BackingOff.Doing.NOTHING -> Unit
            }
        } else if (currentGoal == null && stateMachine.currentState == NavigationState.READY) {
            stateMachine.transition(NavigationState.IDLE, "No active goal", nowMs)
        }

        val manualCommand = manualSlot?.let { slot ->
            // Dead-man: a held button that is no longer refreshed means stop.
            if (slot.expiresAtMs != null && nowMs > slot.expiresAtMs) MotionCommand.STOP.copy(source = "MANUAL_HOLD_EXPIRED")
            else slot.command
        }

        // 3. Command Arbitration (Deterministic Priority Hierarchy)
        val arbitrated = arbiter.arbitrate(
            hardwareEStop = false,
            safetyState = safetyState,
            isTransportConnected = isTransportConnected,
            localizationQuality = worldModel.pose.trackingState,
            manualEmergencyStop = manualEmergencyStop || estopActive,
            manualCommand = manualCommand,
            autonomousCommand = if (currentGoal != null) inSteps(withinLimit(autonomousProposed), worldModel.pose, nowMs) else null,
            nowMs = nowMs,
        )
        _lastArbitratedCommand.value = arbitrated

        // 4. Deterministic Safety Gate
        val verdict = safetyGate.vetCommand(
            proposed = arbitrated.command,
            worldModel = worldModel,
            safetyState = safetyState,
            isTransportConnected = isTransportConnected,
            nowMs = nowMs,
        )
        _lastSafetyVerdict.value = verdict
        // Also a curve whose speed something else took, and for whose turn there is no room.
        val isRefused = NavigationSafetyGate.TOO_CLOSE_BESIDE in verdict.reasons ||
            arbitrated.command.linearVelocityMps > 0f && NavigationSafetyGate.NO_ROOM_TO_TURN in verdict.reasons
        if (backingOff.doing == BackingOff.Doing.NOTHING) refusedWays.note(worldModel.pose, isRefused, nowMs)
        if (!isRefused) backingOff.notHeld() else if (backingOff.held(nowMs)) findOtherWay(worldModel, nowMs)

        // 5. Transmit Safe Command to ESP32 (only if transport is connected)
        var sentOk = false
        if (isTransportConnected) {
            // Nothing wrong with the rover, the app only waits for its camera or for rover data: a plain STOP
            // holds it as well. A latch set now would hide that an operator had already stopped it, and after a
            // reconnect the app would take its own latch for an operator's. Real faults still latch.
            val automaticStop = verdict.safeCommand.emergencyStop && !manualEmergencyStop
            val noFault = !safetyState.isEmergencyStop || safetyState.onlyTelemetryStale
            val toSend = if (automaticStop && noFault) {
                MotionCommand.STOP.copy(source = verdict.safeCommand.source, timestampNs = verdict.safeCommand.timestampNs)
            } else {
                verdict.safeCommand
            }
            sentOk = commandSender.sendCommand(toSend, nowMs, headingDeg = worldModel.pose.yawDeg)
            // Only what the rover says right now counts: in a gap of its data somebody else may have latched it.
            if (toSend.emergencyStop && automaticStop && safetyState.firmwareEstopLatched == false) latchedByApp = true
            commandSender.maybeSendHeartbeat(nowMs)
        }

        // 6. N1 stall-guard bookkeeping: only AUTONOMOUS forward commands that actually went out
        // (manual teleop selected by the arbiter never counts).
        val manualSelected = manualCommand?.source?.contains("MANUAL", ignoreCase = true) == true
        val autonomousForwardSent = sentOk &&
            !manualSelected &&
            _activeGoal.value != null &&
            !verdict.safeCommand.emergencyStop &&
            verdict.safeCommand.linearVelocityMps > STALL_MIN_FORWARD_MPS
        updateStallWindow(autonomousForwardSent, manualSelected, worldModel, nowMs)
        motorStart?.let { commandSender.driveMinPwm = it.tick(autonomousForwardSent, worldModel.pose.xM, worldModel.pose.yM, nowMs) }

        return arbitrated
    }

    private fun updateStallWindow(
        autonomousForwardSent: Boolean, manualSelected: Boolean, worldModel: NavigationWorldModel, nowMs: Long,
    ) {
        if (manualSelected || _activeGoal.value == null) {
            resetStallWindow()
            return
        }
        stallForwardMs += sinceForwardSentMs(nowMs)
        val moved = seenMovingM(worldModel.pose)
        if (stallForwardMs == 0L || moved >= STALL_MIN_PROGRESS_M) {
            // (Re)start the window at the current pose: progress was measured (or nothing sent yet).
            stallForwardMs = 0L
            stallMinX = worldModel.pose.xM
            stallMaxX = worldModel.pose.xM
            stallMinY = worldModel.pose.yM
            stallMaxY = worldModel.pose.yM
        }
        lastForwardSentMs = if (autonomousForwardSent) nowMs else null
    }

    /** How far apart the places are at which the camera saw the rover since the stall window began. */
    private fun seenMovingM(pose: io.github.invinciblexray.andropi.localization.LocalPose): Float {
        stallMinX = minOf(stallMinX, pose.xM)
        stallMaxX = maxOf(stallMaxX, pose.xM)
        stallMinY = minOf(stallMinY, pose.yM)
        stallMaxY = maxOf(stallMaxY, pose.yM)
        return hypot(stallMaxX - stallMinX, stallMaxY - stallMinY)
    }

    /** How long the last forward command has been running; one command never counts for long. */
    private fun sinceForwardSentMs(nowMs: Long): Long =
        lastForwardSentMs?.let { (nowMs - it).coerceIn(0L, STALL_MAX_STEP_MS) } ?: 0L

    private fun isAtPartialPathEnd(path: PlannedPath?, worldModel: NavigationWorldModel): Boolean {
        if (path == null || !path.isPartial) return false
        val end = path.waypoints.lastOrNull() ?: return true
        return hypot(end.xM - worldModel.pose.xM, end.yM - worldModel.pose.yM) < FRONTIER_ARRIVAL_M
    }

    private fun isOdometryStalled(worldModel: NavigationWorldModel, nowMs: Long): Boolean {
        if (stallForwardMs + sinceForwardSentMs(nowMs) <= STALL_WINDOW_MS) return false
        val moved = seenMovingM(worldModel.pose)
        return moved < STALL_MIN_PROGRESS_M
    }

    companion object {
        const val ODOMETRY_STALLED = "ODOMETRY_STALLED"
        const val WAITING_FOR_PERCEPTION = "WAITING_FOR_PERCEPTION"

        const val GOAL_BLOCKED = "Goal blocked: something stands on it or too close to it. Choose another goal"
        /**
         * With the goal itself too near to a thing, this much further off counts as being there: the middle of the
         * rover keeps 21 cm from a thing, so it cannot come much nearer.
         */
        const val BLOCKED_GOAL_NEAR_M = 0.15f
        const val ALMOST_THERE_M = 0.10f
        const val ALMOST_THERE_MS = 12_000L
        /** So long the map has to say it before "something stands beside the goal" counts as having arrived. */
        const val BLOCKED_SURE_MS = 1_000L
        /** So long no way at all in the map before it looks around for itself. */
        const val SHUT_IN_MS = 3_000L
        /** After looking all the way round in vain, before it tries another place. */
        private const val IN_VAIN_MS = 2_000L
        private const val LEAVING_MS = 15_000L
        /** A longer pause between two ticks was no driving. */
        private const val TICK_GAP_MS = 500L
        const val WAY_BLOCKED = "Goal blocked: obstacles close every way to it. Choose another goal"
        const val NEXT_PLACE_BLOCKED = "Something stands on the way driven before: taking another place on it"
        const val SEEN_NO_WAY = "$WAITING_FOR_PERCEPTION: looked around and saw no free way to the goal. Choose another goal"

        /** A motion command from the backend drives this long unless it is sent again. */
        const val REMOTE_HOLD_MS = 1_000L
        const val REMOTE_MANUAL = "REMOTE_MANUAL"

        const val ROVER_LATCH_REASON = "Rover E-STOP is on. Press Clear to release it"

        /** A button held through a stop that lasted this long must be let go before it drives again. */
        const val HOLD_KEEPS_BUTTON_MS = 1_000L
        /** Trouble without an end takes the goal away too. */
        const val HOLD_KEEPS_GOAL_MS = 10_000L
        const val HELD_TOO_LONG = "Goal dropped: the rover had to hold still for too long"

        /** Latched telemetry this soon after Clear was sent before the rover handled it. */
        const val CLEAR_SETTLE_MS = 1_000L

        /** N1: forward (> this) autonomous command counts toward the stall window. */
        const val STALL_MIN_FORWARD_MPS = 0.05f
        /** N1: time of forward driving (stops not counted) after which a frozen pose means "stalled". */
        const val STALL_WINDOW_MS = 2_500L
        /** The rover stops by itself when commands stay away longer than this. */
        const val STALL_MAX_STEP_MS = 500L
        private const val GOAL_MOVED_M = 0.02f
        /** N1: pose displacement that counts as real progress (resets the window). */
        const val STALL_MIN_PROGRESS_M = 0.05f

        /** N2: speed cap while following a partial (frontier) path. */
        private const val SEEING_TURN_RAD_S = 0.35f
        /** A known way this much longer than straight to the goal is a long way round. */
        private const val LONG_WAY_TIMES = 2f
        private const val LONG_WAY_M = 2f
        /** So long it tries the short way, also when that ends in front of a wall. */
        private const val SHORT_WAY_MS = 15_000L
        /** Further than it goes back to have room. */
        private const val CURVE_AGAIN_M = 0.20f
        private const val CURVE_AGAIN_MS = 10_000L
        /** Time for a whole turn in steps. */
        private const val OTHER_SIDE_MS = 15_000L
        private const val OTHER_SIDE_AGAIN_MS = 30_000L
        /** What the steps of a turn on the spot can hit. */
        private const val CURVE_AGAIN_RAD = 0.12f
        const val FRONTIER_CREEP_SPEED_MPS = 0.12f
        /** N2: closer than this to the partial path end => wait for perception. */
        const val FRONTIER_ARRIVAL_M = 0.15f

        /** At creep speed 7 cm; the way ahead had been seen free for half a metre. */
        const val WAY_OPEN_MS = 400L
        const val PASSING = "Slowly past something close"
        const val BACKING_OFF = "Slowly back a little, to have room to turn"
        const val GOING_ON = "Slowly on a little, to have room to turn"
        /** 30 degrees: a turn is checked so far ahead. */
        private const val NO_WAY_AGAIN_MS = 1_000L
        private const val NO_ROOM_TURN_RAD = 0.52f
        const val LOOKING_AROUND = "Turning on the spot to see more of the way to the goal"
        const val LOOKING_BLIND = "Nothing to see by here: turning on to look elsewhere"
        private const val PATH_BEARING_M = 0.25f
        /** Nothing within this distance of the middle of the rover, or there is nothing else to see. */
        const val LOOK_NEED_ROOM_M = 0.35f
        /** One 10 Hz tick of turning, then a pause longer than the delay of heading and picture. */
        /** The youngest picture is at least this old when it is used (measured on the phone: 124 ms). */
        private const val PICTURE_AGE_MS = 100L
        const val LOOK_TURN_RAD_S = 0.6f
    }
}

