package io.github.invinciblexray.andropi.nav.safety

import io.github.invinciblexray.andropi.core.PerceptionObjectType
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.SafetyLevel
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.nav.control.LookAround
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.model.WorldObject
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

enum class SafetyGateAction {
    ALLOW,
    SLOW,
    STOP,
    ESTOP,
}

data class SafetyGateVerdict(
    val safeCommand: MotionCommand,
    val action: SafetyGateAction,
    val reasons: List<String>,
    val timestampMs: Long = System.currentTimeMillis(),
) {
    /** Operator text for why nothing moves, or null while motion is allowed. Display only. */
    fun heldReason(simulatorMode: Boolean): String? = when {
        action != SafetyGateAction.STOP && action != SafetyGateAction.ESTOP -> null
        reasons.any { it != ESTOP_COMMANDED } -> reasons.filter { it != ESTOP_COMMANDED }.joinToString("\n")
        simulatorMode -> "E-STOP is active. Press Clear E-STOP to drive again."
        else -> "E-STOP is active. It clears only while the camera sees the scene clearly and rover data is fresh."
    }

    companion object {
        const val ESTOP_COMMANDED = "Emergency stop commanded"
    }
}

/**
 * Tunables for the semantic (YOLO) forward-corridor check in [NavigationSafetyGate].
 *
 * Dynamic stop distance: `d_stop = base (+ person extra) + v·t_react + v²/(2·a_brake)`.
 * Inside d_stop → forward motion stopped; inside 2·d_stop → forward speed clamped.
 * All distances are monocular ESTIMATES; the margins are deliberately generous.
 */
data class SemanticSafetyPolicy(
    val baseStopDistanceM: Float = 0.30f,
    val reactionTimeS: Float = 0.5f,
    val brakeDecelMps2: Float = 0.5f,
    val personExtraStopM: Float = 0.30f,
    /** Lateral margin added to half the rover width for ordinary objects. */
    val objectCorridorMarginM: Float = 0.15f,
    /** Lateral margin added to half the rover width for persons. */
    val personCorridorMarginM: Float = 0.30f,
    /** Cap on the (estimated) object half-width used to widen the hit test. */
    val maxObjectHalfWidthM: Float = 0.50f,
    /** Objects older than this are ignored. */
    val maxObjectAgeMs: Long = 1_000L,
    /** Floor for the slow-band speed so the rover can still creep up to d_stop. */
    val minSlowSpeedMps: Float = 0.05f,
    /** Objects with unknown distance within this bearing (deg) of straight ahead slow the rover. */
    val unknownDistanceBearingDeg: Float = 20f,
    val unknownDistanceSpeedMps: Float = 0.10f,
) {
    fun stopDistanceM(speedMps: Float, isPerson: Boolean): Float {
        val v = speedMps.coerceAtLeast(0f)
        return baseStopDistanceM + (if (isPerson) personExtraStopM else 0f) +
            v * reactionTimeS + v * v / (2f * brakeDecelMps2)
    }

    /** Largest speed v with `2·d_stop(v) <= distanceM` (0 if none). */
    fun maxSpeedForSlowBandMps(distanceM: Float, isPerson: Boolean): Float {
        val base = baseStopDistanceM + (if (isPerson) personExtraStopM else 0f)
        val c = distanceM / 2f - base
        if (c <= 0f) return 0f
        val k = 1f / (2f * brakeDecelMps2)
        val t = reactionTimeS
        val v = (-t + kotlin.math.sqrt(t * t + 4f * k * c)) / (2f * k)
        return if (v.isFinite()) v.coerceAtLeast(0f) else 0f
    }
}

/**
 * Deterministic safety gatekeeper independent from AI, planners, and UI.
 *
 * Ensures all safety invariants are strictly upheld before any command reaches the motor transport.
 */
class NavigationSafetyGate(
    val policy: SemanticSafetyPolicy = SemanticSafetyPolicy(),
) {

    /** How long it has turned by now since the camera last had something to follow. */
    @Volatile private var blindTurnMs = 0L
    private var lastBlindTurnAtMs = 0L
    private var seesSinceMs: Long? = null
    /** It has turned as long as it may without seeing anything. */
    val isBlindTurnUsedUp: Boolean get() = blindTurnMs >= MAX_BLIND_TURN_MS

    /**
     * Before a plain wall the camera has nothing to follow, and standing there it never will. Only turning on
     * the spot to look elsewhere is allowed then: the gyro measures it, the rover stays where it is, and its
     * corners need room as always. Not for ever: after [MAX_BLIND_TURN_MS] of turning it stands.
     */
    private fun mayTurnBlind(proposed: MotionCommand, worldModel: NavigationWorldModel, nowMs: Long): Boolean {
        if (!worldModel.isNothingToFollow || worldModel.visionProblem != null) return false
        if (proposed.linearVelocityMps != 0f || proposed.angularVelocityRadS == 0f || proposed.source !in BLIND_TURN_SOURCES) return false
        if (isBlindTurnUsedUp || BodyRoom.turnTouches(proposed.angularVelocityRadS, worldModel)) return false
        blindTurnMs += (nowMs - lastBlindTurnAtMs).coerceIn(0L, BLIND_TICK_MS)
        lastBlindTurnAtMs = nowMs
        return true
    }

    fun vetCommand(
        proposed: MotionCommand,
        worldModel: NavigationWorldModel,
        safetyState: SafetyState,
        isTransportConnected: Boolean,
        nowMs: Long = System.currentTimeMillis(),
    ): SafetyGateVerdict {
        val reasons = mutableListOf<String>()
        // Every return before step 4 ends the time of sight.
        val sawSinceMs = seesSinceMs
        seesSinceMs = null

        // 1. Hardware / Platform Emergency Stop
        if (safetyState.isEmergencyStop || proposed.emergencyStop) {
            reasons.addAll(safetyState.reasons)
            if (proposed.emergencyStop && reasons.isEmpty()) reasons.add(SafetyGateVerdict.ESTOP_COMMANDED)
            return SafetyGateVerdict(
                safeCommand = MotionCommand.EMERGENCY_STOP.copy(
                    source = "SAFETY_GATE_ESTOP",
                    timestampNs = nowMs * 1_000_000L,
                ),
                action = SafetyGateAction.ESTOP,
                reasons = reasons,
                timestampMs = nowMs,
            )
        }

        // 2. Transport Link Loss
        if (!isTransportConnected) {
            return SafetyGateVerdict(
                safeCommand = MotionCommand.STOP.copy(
                    source = "LINK_DISCONNECTED",
                    timestampNs = nowMs * 1_000_000L,
                ),
                action = SafetyGateAction.STOP,
                reasons = listOf("Transport connection dropped"),
                timestampMs = nowMs,
            )
        }

        // 2b. The picture is not clear right now: no motion at all, also no turning or reversing.
        if (safetyState.holdStill) {
            return SafetyGateVerdict(
                safeCommand = MotionCommand.STOP.copy(
                    source = "HOLD_STILL",
                    timestampNs = nowMs * 1_000_000L,
                ),
                action = SafetyGateAction.STOP,
                reasons = safetyState.reasons,
                timestampMs = nowMs,
            )
        }

        // 3. Localization Loss
        if (worldModel.pose.trackingState == TrackingQuality.LOST) {
            return SafetyGateVerdict(
                safeCommand = MotionCommand.STOP.copy(
                    source = "LOCALIZATION_LOST",
                    timestampNs = nowMs * 1_000_000L,
                ),
                action = SafetyGateAction.STOP,
                reasons = listOf("Visual-inertial tracking quality is LOST"),
                timestampMs = nowMs,
            )
        }

        // 4. Scene Geometry Untrusted
        if (worldModel.geometryTrust != GeometryTrustLevel.UNTRUSTED) {
            // One good picture in between is not seeing again.
            val since = sawSinceMs ?: nowMs
            seesSinceMs = since
            if (nowMs - since >= SEES_AGAIN_MS) blindTurnMs = 0L
        } else if (!mayTurnBlind(proposed, worldModel, nowMs)) {
            return SafetyGateVerdict(
                safeCommand = MotionCommand.STOP.copy(
                    source = "GEOMETRY_UNTRUSTED",
                    timestampNs = nowMs * 1_000_000L,
                ),
                action = SafetyGateAction.STOP,
                reasons = listOf(worldModel.visionProblem ?: "Scene geometry untrusted: optical flow erratic or unverified"),
                timestampMs = nowMs,
            )
        }

        // 5. World Model Staleness
        if (worldModel.isStale(nowMs)) {
            return SafetyGateVerdict(
                safeCommand = MotionCommand.STOP.copy(
                    source = "MAP_STALE",
                    timestampNs = nowMs * 1_000_000L,
                ),
                action = SafetyGateAction.STOP,
                reasons = listOf("Perception / map evidence is stale (>1000ms old)"),
                timestampMs = nowMs,
            )
        }

        // 6. Caution Zone: Clamp Linear Velocity (both directions)
        var safeLinear = proposed.linearVelocityMps
        var action = SafetyGateAction.ALLOW
        val gateReasons = mutableListOf<String>()
        if (safetyState.level == SafetyLevel.CAUTION) {
            safeLinear = safeLinear.coerceIn(-safetyState.speedLimitMps, safetyState.speedLimitMps)
            action = SafetyGateAction.SLOW
            gateReasons.addAll(safetyState.reasons)
        }

        // 6b. Directional proximity (range sensors): block / cap FORWARD motion only.
        //     Reverse and turn-in-place stay allowed so the rover can back away from a wall.
        val directional = safetyState.limitForward(safeLinear)
        if (directional != safeLinear) {
            safeLinear = directional
            action = if (directional == 0f) SafetyGateAction.STOP else SafetyGateAction.SLOW
            if (gateReasons.isEmpty()) gateReasons.addAll(safetyState.reasons)
        } else if (safetyState.forwardBlocked && safeLinear == 0f) {
            // The arbiter already zeroed forward motion upstream: still report it as a forward
            // STOP (same meaning as the semantic STOP below: v = 0, turn-in-place kept).
            action = SafetyGateAction.STOP
        }

        // 7. Semantic (YOLO) objects in the forward corridor. Can only reduce forward speed:
        //    never increases speed, never touches reverse / turn-in-place, never clears an e-stop.
        if (safeLinear > 0f) {
            val semantic = assessSemanticObjects(safeLinear, worldModel, nowMs)
            if (semantic.stopForward) {
                safeLinear = 0f
                action = SafetyGateAction.STOP
                gateReasons.addAll(semantic.reasons)
            } else if (semantic.speedLimitMps != null && semantic.speedLimitMps < safeLinear) {
                safeLinear = semantic.speedLimitMps.coerceAtLeast(0f)
                if (action == SafetyGateAction.ALLOW) action = SafetyGateAction.SLOW
                gateReasons.addAll(semantic.reasons)
            }
        }

        // 7b. Remembered obstacles beside the rover: a curve must not bring its side closer to one.
        //     Turning on the spot and driving away stay possible. The operator decides in Manual.
        if (safeLinear > 0f && !proposed.source.contains("MANUAL", ignoreCase = true) &&
            wouldTouch(safeLinear, proposed.angularVelocityRadS, worldModel)
        ) {
            safeLinear = 0f
            action = SafetyGateAction.STOP
            gateReasons.add(TOO_CLOSE_BESIDE)
        }

        // 7c. Backwards only over floor seen free: no sensor looks there. The operator decides in Manual.
        var safeAngular = proposed.angularVelocityRadS
        if (!proposed.source.contains("MANUAL", ignoreCase = true)) {
            if (safeLinear < 0f && !BodyRoom.isBackFree(worldModel)) {
                safeLinear = 0f
                action = SafetyGateAction.STOP
                gateReasons.add(NOT_FREE_BEHIND)
            }
            // 7d. What is left is a turn on the spot, also when 7b took the speed out of a curve.
            if (safeAngular != 0f && kotlin.math.abs(safeLinear) < SPOT_MPS && BodyRoom.turnTouches(safeAngular, worldModel)) {
                safeLinear = 0f
                safeAngular = 0f
                action = SafetyGateAction.STOP
                gateReasons.add(NO_ROOM_TO_TURN)
            }
        }

        // 8. Nominal clear / clamped result
        return SafetyGateVerdict(
            safeCommand = proposed.copy(
                linearVelocityMps = safeLinear,
                angularVelocityRadS = safeAngular,
                timestampNs = nowMs * 1_000_000L,
            ),
            action = action,
            reasons = gateReasons,
            timestampMs = nowMs,
        )
    }

    /** True when the next moments of this motion bring the rover nearer than its half width, or in a curve one of its corners, to a remembered obstacle. */
    internal fun wouldTouch(v: Float, w: Float, worldModel: NavigationWorldModel): Boolean {
        if (kotlin.math.abs(w) > STRAIGHT_RAD_S && BodyRoom.curveTouches(v, w, worldModel, LOOK_AHEAD_S, LOOK_AHEAD_STEPS)) return true
        // The same width as for the way ahead: with more, the rover would face an open way and not be allowed to take it.
        val keepM = worldModel.roverSize.halfWidthM
        val pose = worldModel.pose
        val yaw = Math.toRadians(pose.yawDeg.toDouble())
        // What is only supposed behind a thing may be nearer to a rover going exactly straight on, see BodyRoom.
        val guessKeepM = if (w == 0f) minOf(keepM, worldModel.roverSize.widthM / 2 + BodyRoom.BESIDE_M) else keepM
        val all = worldModel.spatialMap.obstaclePoints.map { it to keepM } + worldModel.spatialMap.hiddenPoints.map { it to guessKeepM }
        // Exactly straight on, what is beside the rover already comes no nearer, and must not hold it there. What its
        // front would only just pass has to stop it before, while there is still room to turn.
        if (w == 0f && all.any { (p, keep) -> BodyRoom.isPassedTooClose(p.first, p.second, worldModel, v * LOOK_AHEAD_S, keep) }) return true
        val near = all.filter { (p, keep) ->
            hypot(p.first - pose.xM, p.second - pose.yM) < keep + v * LOOK_AHEAD_S && !(w == 0f && BodyRoom.isBeside(p.first, p.second, worldModel))
        }
        if (near.isEmpty()) return false
        for (step in 1..LOOK_AHEAD_STEPS) {
            val t = LOOK_AHEAD_S * step / LOOK_AHEAD_STEPS
            val heading = yaw + w * t / 2 // middle of the arc
            val x = pose.xM + v * t * cos(heading)
            val y = pose.yM + v * t * sin(heading)
            for ((p, keep) in near) {
                val (ox, oy) = p
                val then = hypot(ox - x, oy - y)
                if (then < keep && then < hypot(ox - pose.xM, oy - pose.yM) - 0.002) return true
            }
        }
        return false
    }

    companion object {
        const val TOO_CLOSE_BESIDE = "Too close to something beside the rover"
        const val NO_ROOM_TO_TURN = "No room to turn on the spot beside something"
        /** About twice what a full circle takes. */
        const val MAX_BLIND_TURN_MS = 5_000L
        private const val BLIND_TICK_MS = 100L
        private const val SEES_AGAIN_MS = 500L
        private val BLIND_TURN_SOURCES = setOf(LookAround.SOURCE, "TURN_TO_PATH")
        const val NOT_FREE_BEHIND = "Behind the rover is not known to be free"
        /** Below this forward speed the firmware turns on the spot. */
        private const val SPOT_MPS = 0.05f
        private const val LOOK_AHEAD_S = 0.6f
        private const val LOOK_AHEAD_STEPS = 4
        /** Slower turning than this is driving straight on. */
        private const val STRAIGHT_RAD_S = 0.1f
    }

    /** Result of the semantic corridor check for a forward command. */
    data class SemanticAssessment(
        val stopForward: Boolean,
        /** Max allowed forward speed, or null when no semantic object limits it. */
        val speedLimitMps: Float?,
        val reasons: List<String>,
    )

    /**
     * Checks fresh semantic objects (projected YOLO tracks) against the rover's forward
     * corridor for a forward speed [forwardMps] (> 0).
     *
     * Frames: [WorldObject.roverXM]/[WorldObject.roverYM] are body-frame coordinates
     * (+X forward, +Y left, metres from the camera) measured at detection time
     * ([WorldObject.timestampMs]). The map-frame fields are derived each tick from the
     * *current* pose (see ObjectWorldProjection), so transforming them back adds no
     * information; instead the body-frame forward distance is shrunk by
     * `forwardMps × age` as a conservative allowance for motion since detection.
     * This uses the proposed command only to make the check stricter, never as
     * measured displacement.
     */
    fun assessSemanticObjects(
        forwardMps: Float,
        worldModel: NavigationWorldModel,
        nowMs: Long,
    ): SemanticAssessment {
        if (forwardMps <= 0f || worldModel.semanticObjects.isEmpty()) {
            return SemanticAssessment(stopForward = false, speedLimitMps = null, reasons = emptyList())
        }
        var stop = false
        var limit: Float? = null
        val reasons = mutableListOf<String>()
        val roverHalfWidth = worldModel.roverSize.widthM / 2f

        for (obj in worldModel.semanticObjects) {
            val ageMs = (nowMs - obj.timestampMs).coerceAtLeast(0L) // future stamp => treat as fresh
            if (ageMs > policy.maxObjectAgeMs) continue // stale: ignored (cannot make motion less safe)

            val isPerson = isPerson(obj)
            val x = obj.roverXM
            val y = obj.roverYM
            if (x == null || y == null || !x.isFinite() || !y.isFinite()) {
                // Unknown distance: unknown is never safe. If roughly ahead, slow down.
                if (kotlin.math.abs(obj.roverBearingDeg) <= policy.unknownDistanceBearingDeg) {
                    limit = minOf(limit ?: Float.MAX_VALUE, policy.unknownDistanceSpeedMps)
                    reasons.add("Semantic ${obj.label}#${obj.trackId} ahead with unknown distance: slow")
                }
                continue
            }

            val corridorHalfWidth = roverHalfWidth +
                (if (isPerson) policy.personCorridorMarginM else policy.objectCorridorMarginM)
            val objHalfWidth = ((obj.widthM ?: 0f) / 2f).let { if (it.isFinite()) it else 0f }
                .coerceIn(0f, policy.maxObjectHalfWidthM)
            val lateralGap = kotlin.math.abs(y) - objHalfWidth
            if (lateralGap > corridorHalfWidth) continue // outside the forward corridor

            val forwardM = x - forwardMps * (ageMs / 1000f)
            val dStop = policy.stopDistanceM(forwardMps, isPerson)
            if (forwardM <= dStop) {
                stop = true
                reasons.add(
                    "Semantic ${obj.label}#${obj.trackId} in corridor at ${"%.2f".format(forwardM)} m " +
                        "<= stop distance ${"%.2f".format(dStop)} m: forward motion stopped"
                )
            } else if (forwardM <= 2f * dStop) {
                val allowed = maxOf(policy.minSlowSpeedMps, policy.maxSpeedForSlowBandMps(forwardM, isPerson))
                limit = minOf(limit ?: Float.MAX_VALUE, allowed)
                reasons.add(
                    "Semantic ${obj.label}#${obj.trackId} in corridor at ${"%.2f".format(forwardM)} m " +
                        "<= ${"%.2f".format(2f * dStop)} m: slow to ${"%.2f".format(allowed)} m/s"
                )
            }
        }
        return SemanticAssessment(stopForward = stop, speedLimitMps = limit, reasons = reasons)
    }

    private fun isPerson(obj: WorldObject): Boolean =
        obj.objectType == PerceptionObjectType.PERSON || obj.label.contains("person", ignoreCase = true)
}

