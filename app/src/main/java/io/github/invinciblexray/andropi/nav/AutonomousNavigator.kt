package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.nav.arbiter.ArbitratedCommand
import io.github.invinciblexray.andropi.nav.arbiter.CommandArbiter
import io.github.invinciblexray.andropi.nav.avoidance.AvoidanceAction
import io.github.invinciblexray.andropi.nav.avoidance.LocalObstacleAvoidance
import io.github.invinciblexray.andropi.nav.control.DifferentialDriveController
import io.github.invinciblexray.andropi.nav.control.MotionIntent
import io.github.invinciblexray.andropi.nav.model.GoalValidationResult
import io.github.invinciblexray.andropi.nav.model.GoalValidator
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.planner.AStarGridPlanner
import io.github.invinciblexray.andropi.nav.planner.PathValidator
import io.github.invinciblexray.andropi.nav.planner.PlannedPath
import io.github.invinciblexray.andropi.nav.planner.PlanningResult
import io.github.invinciblexray.andropi.nav.safety.NavigationSafetyGate
import io.github.invinciblexray.andropi.nav.safety.SafetyGateAction
import io.github.invinciblexray.andropi.nav.safety.SafetyGateVerdict
import io.github.invinciblexray.andropi.nav.state.AutonomousNavigationStateMachine
import io.github.invinciblexray.andropi.nav.state.NavigationState
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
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
) {
    private val _activeGoal = MutableStateFlow<LocalGoal?>(null)
    val activeGoal: StateFlow<LocalGoal?> = _activeGoal.asStateFlow()

    private val _activePath = MutableStateFlow<PlannedPath?>(null)
    val activePath: StateFlow<PlannedPath?> = _activePath.asStateFlow()

    private val _lastArbitratedCommand = MutableStateFlow<ArbitratedCommand?>(null)
    val lastArbitratedCommand: StateFlow<ArbitratedCommand?> = _lastArbitratedCommand.asStateFlow()

    private val _lastSafetyVerdict = MutableStateFlow<SafetyGateVerdict?>(null)
    val lastSafetyVerdict: StateFlow<SafetyGateVerdict?> = _lastSafetyVerdict.asStateFlow()

    private var manualEmergencyStop = false
    @Volatile
    private var pendingClearEstop = false
    private var manualCommand: MotionCommand? = null
    val pendingManualCommand: MotionCommand? get() = manualCommand

    // N1 odometry stall guard: window during which AUTONOMOUS forward motion was sent
    // continuously. Reset whenever the pose advances >= STALL_MIN_PROGRESS_M or the sent
    // command is not autonomous-forward (manual teleop never feeds this window).
    private var stallWindowStartMs: Long? = null
    private var stallWindowStartX = 0.0f
    private var stallWindowStartY = 0.0f

    /**
     * Submits a new local navigation goal, validating it against world bounds and occupancy.
     */
    fun setGoal(goal: LocalGoal, worldModel: NavigationWorldModel): GoalValidationResult {
        val validation = GoalValidator.validate(goal, worldModel)
        if (!validation.isValid) {
            return validation
        }

        _activeGoal.value = goal
        resetStallWindow()
        // Plan initial path (full path first, known-free frontier subgoal as fallback)
        val outcome = planWithFrontierFallback(worldModel, goal)
        val plannedPath = outcome.path
        _activePath.value = plannedPath
        when {
            plannedPath == null ->
                stateMachine.transition(
                    NavigationState.STOPPING,
                    if (outcome.reason?.startsWith(WAITING_FOR_PERCEPTION) == true) outcome.reason
                    else "Initial planning failed: ${outcome.reason}",
                )
            plannedPath.isPartial ->
                stateMachine.transition(NavigationState.READY, "Partial path to nearest known-free cell (${plannedPath.size} waypoints, creep)")
            else ->
                stateMachine.transition(NavigationState.READY, "Valid path planned (${plannedPath.size} waypoints)")
        }

        return GoalValidationResult(true)
    }

    private data class PlanOutcome(val path: PlannedPath?, val reason: String?)

    /**
     * Full A* first. If it fails, try frontier pursuit (known-FREE subgoal nearest the goal,
     * only when the goal is cut off merely by UNCERTAIN cells — see
     * [AStarGridPlanner.planFrontierSubgoal]). UNCERTAIN is never traversed.
     */
    private fun planWithFrontierFallback(worldModel: NavigationWorldModel, goal: LocalGoal): PlanOutcome {
        val full = planner.planPath(worldModel, goal)
        if (full is PlanningResult.Success) return PlanOutcome(full.path, null)
        val fullReason = (full as PlanningResult.Failure).reason
        return when (val partial = planner.planFrontierSubgoal(worldModel, goal)) {
            is PlanningResult.Success -> PlanOutcome(partial.path, null)
            is PlanningResult.Failure -> {
                val waiting = partial.reason.startsWith(WAITING_FOR_PERCEPTION)
                PlanOutcome(null, if (waiting) partial.reason else "$fullReason; ${partial.reason}")
            }
        }
    }

    private fun resetStallWindow() {
        stallWindowStartMs = null
    }

    fun clearGoal() {
        _activeGoal.value = null
        _activePath.value = null
        resetStallWindow()
        if (stateMachine.currentState == NavigationState.NAVIGATING ||
            stateMachine.currentState == NavigationState.AVOIDING ||
            stateMachine.currentState == NavigationState.SLOWING
        ) {
            stateMachine.transition(NavigationState.IDLE, "Goal cleared by operator")
        }
    }

    fun triggerEmergencyStop(reason: String = "Operator Emergency Stop") {
        manualEmergencyStop = true
        _activeGoal.value = null
        _activePath.value = null
        stateMachine.transition(NavigationState.ESTOP, reason)
    }

    fun clearEmergencyStop() {
        pendingClearEstop = true
    }

    /** Drops the old teleoperation slot when leaving Manual mode. */
    fun clearManualCommandForModeSwitch() {
        manualCommand = null
    }

    fun setManualCommand(command: MotionCommand?) {
        manualCommand = command
    }

    /**
     * Called when transport link is lost. Clears active manual commands and transitions to LINK_LOST.
     */
    fun onTransportDisconnected(nowMs: Long = System.currentTimeMillis()) {
        manualCommand = null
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
            !safetyState.isEmergencyStop &&
            telemetryAgeMs != null && telemetryAgeMs in 0..1_000L &&
            safetyEvaluationAgeMs in 0..1_000L &&
            (nowMs - worldModel.timestampMs) in 0..1_000L &&
            worldModel.pose.trackingState != TrackingQuality.LOST &&
            worldModel.geometryTrust != GeometryTrustLevel.UNTRUSTED

        if (stateMachine.currentState == NavigationState.ESTOP) {
            val explicitClearRequired = manualEmergencyStop
            if (recoveryPrerequisitesVerified && (!explicitClearRequired || pendingClearEstop)) {
                // Never release either software or firmware E-stop until fresh, connected
                // telemetry and navigation prerequisites establish that the cause cleared.
                if (commandSender.sendClearEstop(nowMs)) {
                    manualEmergencyStop = false
                    pendingClearEstop = false
                    stateMachine.transition(NavigationState.IDLE, "Safety prerequisites freshly verified", nowMs)
                }
            }
        }

        // 1. High-Priority Platform Safety Checks
        if (manualEmergencyStop || safetyState.isEmergencyStop) {
            _activeGoal.value = null
            _activePath.value = null
            stateMachine.transition(NavigationState.ESTOP, safetyState.reasons.firstOrNull() ?: "E-Stop active", nowMs)
        } else if (!isTransportConnected) {
            manualCommand = null // Never retain manual motion command across link loss
            stateMachine.transition(NavigationState.LINK_LOST, "ESP32 transport disconnected", nowMs)
        } else if (stateMachine.currentState == NavigationState.LINK_LOST) {
            // Transport just restored: hold vehicle stationary in READY/STOPPING state
            stateMachine.transition(NavigationState.READY, "Transport restored; held stationary awaiting navigation command", nowMs)
        } else if (worldModel.pose.trackingState == TrackingQuality.LOST) {
            stateMachine.transition(NavigationState.LOCALIZATION_LOST, "Visual-inertial tracking lost", nowMs)
        } else if (worldModel.geometryTrust == GeometryTrustLevel.UNTRUSTED) {
            stateMachine.transition(NavigationState.PERCEPTION_UNCERTAIN, "Perception geometry untrusted", nowMs)
        }

        val currentGoal = _activeGoal.value
        var autonomousProposed = MotionCommand.STOP

        // 2. Autonomous Navigation Processing
        val estopActive = stateMachine.currentState == NavigationState.ESTOP
        if (currentGoal != null && currentGoal.valid && !estopActive && !manualEmergencyStop && isTransportConnected && worldModel.isNavigable) {
            val distToGoal = hypot(currentGoal.targetX - worldModel.pose.xM, currentGoal.targetY - worldModel.pose.yM)

            // Check if arrived at goal
            if (distToGoal <= currentGoal.positionToleranceM) {
                stateMachine.transition(NavigationState.GOAL_REACHED, "Reached goal tolerance zone ($distToGoal m)", nowMs)
                _activeGoal.value = null
                _activePath.value = null
                resetStallWindow()
                autonomousProposed = MotionCommand.STOP.copy(source = "GOAL_REACHED")
            } else if (isOdometryStalled(worldModel, nowMs)) {
                // N1: forward motion has been commanded for > STALL_WINDOW_MS but the pose did
                // not advance. Commanded motion is not measured motion: never keep driving
                // blind toward a goal the localizer cannot confirm we are approaching.
                val moved = hypot(worldModel.pose.xM - stallWindowStartX, worldModel.pose.yM - stallWindowStartY)
                _activeGoal.value = null
                _activePath.value = null
                resetStallWindow()
                stateMachine.transition(
                    NavigationState.LOCALIZATION_LOST,
                    "$ODOMETRY_STALLED: forward command for > ${STALL_WINDOW_MS} ms but pose moved only ${"%.3f".format(moved)} m; goal cleared",
                    nowMs,
                )
                autonomousProposed = MotionCommand.STOP.copy(source = ODOMETRY_STALLED)
            } else {
                // N2: while there is no path, or only a partial (frontier) path, re-plan every
                // tick so the route grows with the map; hold STOP if no progress is possible.
                val pathBeforeTick = _activePath.value
                var waitingReason: String? = null
                if (pathBeforeTick == null || pathBeforeTick.isPartial) {
                    val outcome = planWithFrontierFallback(worldModel, currentGoal)
                    _activePath.value = outcome.path
                    if (outcome.path == null) waitingReason = outcome.reason
                }

                if (_activePath.value == null) {
                    // Hold STOP; the goal stays active so the next tick re-plans as the map grows.
                    val reason = waitingReason ?: "No path available"
                    val isWaiting = reason.startsWith(WAITING_FOR_PERCEPTION)
                    stateMachine.transition(NavigationState.STOPPING, if (isWaiting) reason else "NO_PATH: $reason", nowMs)
                    autonomousProposed = MotionCommand.STOP.copy(source = if (isWaiting) WAITING_FOR_PERCEPTION else "NO_PATH")
                } else if (isAtPartialPathEnd(_activePath.value, worldModel)) {
                    // At the edge of known-free space: wait for perception instead of spinning on
                    // a sub-lookahead target or entering unknown cells.
                    stateMachine.transition(
                        NavigationState.STOPPING,
                        "$WAITING_FOR_PERCEPTION: at nearest known-free cell, goal still behind unknown space",
                        nowMs,
                    )
                    autonomousProposed = MotionCommand.STOP.copy(source = WAITING_FOR_PERCEPTION)
                } else {
                    // Tactical Avoidance & Corridor Assessment
                    val avoidanceAction = avoidance.evaluate(worldModel, _activePath.value, nowMs)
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
                        }
                        is AvoidanceAction.EmergencyBrake -> {
                            stateMachine.transition(NavigationState.STOPPING, avoidanceAction.reason, nowMs)
                            effectiveSpeedLimit = 0.0f
                        }
                        is AvoidanceAction.ReplanRequired -> {
                            stateMachine.transition(NavigationState.REPLANNING, avoidanceAction.reason, nowMs)
                            // Trigger dynamic replan (full path first, frontier subgoal fallback)
                            val replan = planWithFrontierFallback(worldModel, currentGoal)
                            _activePath.value = replan.path
                            if (replan.path != null) {
                                stateMachine.transition(NavigationState.NAVIGATING, "Replanned around obstacle", nowMs)
                            } else {
                                stateMachine.transition(NavigationState.STOPPING, "Replan failed: ${replan.reason}", nowMs)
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
                    if (activeOrReplannedPath != null && !activeOrReplannedPath.isEmpty && effectiveSpeedLimit > 0.0f) {
                        val intent = controller.computeMotion(
                            path = activeOrReplannedPath,
                            currentPose = worldModel.pose,
                            goal = currentGoal,
                            speedLimitMps = effectiveSpeedLimit,
                            nowMs = nowMs,
                        )
                        autonomousProposed = intent.toMotionCommand()
                    } else {
                        val isWaiting = stateMachine.snapshot.value.reason.contains(WAITING_FOR_PERCEPTION)
                        autonomousProposed = MotionCommand.STOP.copy(
                            source = if (isWaiting) WAITING_FOR_PERCEPTION else "STOPPED_${stateMachine.currentState}",
                        )
                    }
                }
            }
        } else if (currentGoal == null && stateMachine.currentState == NavigationState.READY) {
            stateMachine.transition(NavigationState.IDLE, "No active goal", nowMs)
        }

        // 3. Command Arbitration (Deterministic Priority Hierarchy)
        val arbitrated = arbiter.arbitrate(
            hardwareEStop = false,
            safetyState = safetyState,
            isTransportConnected = isTransportConnected,
            localizationQuality = worldModel.pose.trackingState,
            manualEmergencyStop = manualEmergencyStop || estopActive,
            manualCommand = manualCommand,
            autonomousCommand = if (currentGoal != null) autonomousProposed else null,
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

        // 5. Transmit Safe Command to ESP32 (only if transport is connected)
        var sentOk = false
        if (isTransportConnected) {
            sentOk = commandSender.sendCommand(verdict.safeCommand, nowMs)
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
        updateStallWindow(autonomousForwardSent, worldModel, nowMs)

        return arbitrated
    }

    private fun updateStallWindow(autonomousForwardSent: Boolean, worldModel: NavigationWorldModel, nowMs: Long) {
        if (!autonomousForwardSent) {
            resetStallWindow()
            return
        }
        val start = stallWindowStartMs
        val moved = hypot(worldModel.pose.xM - stallWindowStartX, worldModel.pose.yM - stallWindowStartY)
        if (start == null || moved >= STALL_MIN_PROGRESS_M || nowMs < start) {
            // (Re)start the window at the current pose: progress was measured (or first tick).
            stallWindowStartMs = nowMs
            stallWindowStartX = worldModel.pose.xM
            stallWindowStartY = worldModel.pose.yM
        }
    }

    private fun isAtPartialPathEnd(path: PlannedPath?, worldModel: NavigationWorldModel): Boolean {
        if (path == null || !path.isPartial) return false
        val end = path.waypoints.lastOrNull() ?: return true
        return hypot(end.xM - worldModel.pose.xM, end.yM - worldModel.pose.yM) < FRONTIER_ARRIVAL_M
    }

    private fun isOdometryStalled(worldModel: NavigationWorldModel, nowMs: Long): Boolean {
        val start = stallWindowStartMs ?: return false
        if (nowMs - start <= STALL_WINDOW_MS) return false
        val moved = hypot(worldModel.pose.xM - stallWindowStartX, worldModel.pose.yM - stallWindowStartY)
        return moved < STALL_MIN_PROGRESS_M
    }

    companion object {
        const val ODOMETRY_STALLED = "ODOMETRY_STALLED"
        const val WAITING_FOR_PERCEPTION = "WAITING_FOR_PERCEPTION"

        /** N1: forward (> this) autonomous command counts toward the stall window. */
        const val STALL_MIN_FORWARD_MPS = 0.05f
        /** N1: continuous forward command duration after which a frozen pose means "stalled". */
        const val STALL_WINDOW_MS = 2_500L
        /** N1: pose displacement that counts as real progress (resets the window). */
        const val STALL_MIN_PROGRESS_M = 0.05f

        /** N2: speed cap while following a partial (frontier) path. */
        const val FRONTIER_CREEP_SPEED_MPS = 0.12f
        /** N2: closer than this to the partial path end => wait for perception. */
        const val FRONTIER_ARRIVAL_M = 0.15f
    }
}

