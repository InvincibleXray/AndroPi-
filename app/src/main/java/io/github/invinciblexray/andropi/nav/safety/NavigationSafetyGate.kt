package io.github.invinciblexray.andropi.nav.safety

import io.github.invinciblexray.andropi.core.PerceptionObjectType
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.SafetyLevel
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.nav.control.LookAround
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.model.WorldObject
import io.github.invinciblexray.andropi.rust.Got
import io.github.invinciblexray.andropi.rust.NativeBrain
import io.github.invinciblexray.andropi.rust.NativeGate
import io.github.invinciblexray.andropi.rust.Sent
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
 *
 * Kotlin always decides. Rust ([NativeGate]) works out the same as a second opinion and can only make the
 * verdict stricter.
 */
class NavigationSafetyGate(
    val policy: SemanticSafetyPolicy = SemanticSafetyPolicy(),
) {

    /** [turnMs]: how long it has turned by now since the camera last had something to follow. */
    private data class Blind(val turnMs: Long = 0L, val lastTurnAtMs: Long = 0L, val seesSinceMs: Long? = null)

    /** A verdict, and what to know for the next one. */
    private data class Vetted(val verdict: SafetyGateVerdict, val blind: Blind)

    @Volatile private var blind = Blind()
    /** It has turned as long as it may without seeing anything. */
    val isBlindTurnUsedUp: Boolean get() = blind.turnMs >= MAX_BLIND_TURN_MS

    /**
     * Before a plain wall the camera has nothing to follow, and standing there it never will. Only turning on
     * the spot to look elsewhere is allowed then: the gyro measures it, the rover stays where it is, and its
     * corners need room as always. Not for ever: after [MAX_BLIND_TURN_MS] of turning it stands.
     */
    private fun mayTurnBlind(proposed: MotionCommand, worldModel: NavigationWorldModel, nowMs: Long): Boolean {
        if (!worldModel.isNothingToFollow || worldModel.visionProblem != null) return false
        if (proposed.linearVelocityMps != 0f || proposed.angularVelocityRadS == 0f || proposed.source !in BLIND_TURN_SOURCES) return false
        if (isBlindTurnUsedUp || BodyRoom.turnTouches(proposed.angularVelocityRadS, worldModel)) return false
        blind = blind.copy(turnMs = blind.turnMs + (nowMs - blind.lastTurnAtMs).coerceIn(0L, BLIND_TICK_MS), lastTurnAtMs = nowMs)
        return true
    }

    fun vetCommand(
        proposed: MotionCommand,
        worldModel: NavigationWorldModel,
        safetyState: SafetyState,
        isTransportConnected: Boolean,
        nowMs: Long = System.currentTimeMillis(),
    ): SafetyGateVerdict {
        val before = blind
        val own = vetHere(proposed, worldModel, safetyState, isTransportConnected, nowMs)
        // Emergency stops and a lost link never wait for Rust.
        if (own.action == SafetyGateAction.ESTOP || !isTransportConnected || !NativeGate.isAvailable) return own
        val answer = NativeGate.ask { question(proposed, worldModel, safetyState, isTransportConnected, nowMs, before) }
        if (answer.isLate) return if (own.action == SafetyGateAction.STOP && isAtRest(own.safeCommand)) own else standStill(NativeGate.LATE, false, nowMs)
        val numbers = answer.numbers ?: return own
        val other = vettedBy(numbers, proposed, worldModel, safetyState, nowMs)
        if (other == Vetted(own, blind)) return own
        NativeGate.differs("gate $own, Rust ${other?.verdict}")
        // An answer without sense is none: Kotlin decided alone.
        return if (other == null) own else stricter(own, other.verdict, nowMs)
    }

    private fun isAtRest(c: MotionCommand) = c.linearVelocityMps == 0f && c.angularVelocityRadS == 0f

    /**
     * The stricter of two verdicts that are not the same. A slower motion that only Rust asks for is not taken over:
     * Kotlin has not looked whether that one has room (a slower curve is a tighter one), so the rover stands still for this tick.
     */
    private fun stricter(own: SafetyGateVerdict, other: SafetyGateVerdict, nowMs: Long): SafetyGateVerdict {
        val a = own.safeCommand
        val b = other.safeCommand
        val isOwnStricter = own.action >= other.action &&
            NativeGate.isWithin(a.linearVelocityMps, b.linearVelocityMps) && NativeGate.isWithin(a.angularVelocityRadS, b.angularVelocityRadS)
        return if (isOwnStricter) own else standStill(NativeGate.DISAGREE, other.action == SafetyGateAction.ESTOP, nowMs)
    }

    private fun standStill(reason: String, isEstop: Boolean, nowMs: Long) = SafetyGateVerdict(
        safeCommand = (if (isEstop) MotionCommand.EMERGENCY_STOP else MotionCommand.STOP).copy(source = NativeGate.SOURCE, timestampNs = nowMs * 1_000_000L),
        action = if (isEstop) SafetyGateAction.ESTOP else SafetyGateAction.STOP,
        reasons = listOf(reason),
        timestampMs = nowMs,
    )

    /** Why nothing at all may move. The same order stands in `gate.rs`. */
    private enum class Held(val source: String) {
        ESTOP("SAFETY_GATE_ESTOP"),
        LINK("LINK_DISCONNECTED"),
        HOLD_STILL("HOLD_STILL"),
        LOST("LOCALIZATION_LOST"),
        UNTRUSTED("GEOMETRY_UNTRUSTED"),
        STALE("MAP_STALE"),
    }

    private fun held(
        by: Held, proposed: MotionCommand, worldModel: NavigationWorldModel, safetyState: SafetyState, nowMs: Long,
    ): SafetyGateVerdict = SafetyGateVerdict(
        safeCommand = (if (by == Held.ESTOP) MotionCommand.EMERGENCY_STOP else MotionCommand.STOP).copy(
            source = by.source,
            timestampNs = nowMs * 1_000_000L,
        ),
        action = if (by == Held.ESTOP) SafetyGateAction.ESTOP else SafetyGateAction.STOP,
        reasons = when (by) {
            Held.ESTOP ->
                if (proposed.emergencyStop && safetyState.reasons.isEmpty()) listOf(SafetyGateVerdict.ESTOP_COMMANDED) else safetyState.reasons.toList()
            Held.LINK -> listOf("Transport connection dropped")
            Held.HOLD_STILL -> safetyState.reasons
            Held.LOST -> listOf("Visual-inertial tracking quality is LOST")
            Held.UNTRUSTED -> listOf(worldModel.visionProblem ?: "Scene geometry untrusted: optical flow erratic or unverified")
            Held.STALE -> listOf("Perception / map evidence is stale (>1000ms old)")
        },
        timestampMs = nowMs,
    )

    private fun vetHere(
        proposed: MotionCommand,
        worldModel: NavigationWorldModel,
        safetyState: SafetyState,
        isTransportConnected: Boolean,
        nowMs: Long,
    ): SafetyGateVerdict {
        fun stop(by: Held) = held(by, proposed, worldModel, safetyState, nowMs)
        // Every return before step 4 ends the time of sight.
        val sawSinceMs = blind.seesSinceMs
        blind = blind.copy(seesSinceMs = null)

        // 1. Hardware / Platform Emergency Stop
        if (safetyState.isEmergencyStop || proposed.emergencyStop) return stop(Held.ESTOP)

        // 2. Transport Link Loss
        if (!isTransportConnected) return stop(Held.LINK)

        // 2b. The picture is not clear right now: no motion at all, also no turning or reversing.
        if (safetyState.holdStill) return stop(Held.HOLD_STILL)

        // 3. Localization Loss
        if (worldModel.pose.trackingState == TrackingQuality.LOST) return stop(Held.LOST)

        // 4. Scene Geometry Untrusted
        if (worldModel.geometryTrust != GeometryTrustLevel.UNTRUSTED) {
            // One good picture in between is not seeing again.
            val since = sawSinceMs ?: nowMs
            blind = blind.copy(seesSinceMs = since, turnMs = if (nowMs - since >= SEES_AGAIN_MS) 0L else blind.turnMs)
        } else if (!mayTurnBlind(proposed, worldModel, nowMs)) return stop(Held.UNTRUSTED)

        // 5. World Model Staleness
        if (worldModel.isStale(nowMs)) return stop(Held.STALE)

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

    /** The numbers in the order of `Asked::of` in `gate.rs`. */
    private fun question(
        proposed: MotionCommand, worldModel: NavigationWorldModel, safetyState: SafetyState, isTransportConnected: Boolean, nowMs: Long, before: Blind,
    ): NativeGate.Question {
        val isManual = proposed.source.contains("MANUAL", ignoreCase = true)
        val numbers = Sent().put(safetyState.isEmergencyStop || proposed.emergencyStop).put(isTransportConnected).put(safetyState.holdStill)
            .put(worldModel.pose.trackingState == TrackingQuality.LOST).put(worldModel.geometryTrust == GeometryTrustLevel.UNTRUSTED)
            .put(proposed.linearVelocityMps).put(proposed.angularVelocityRadS).put(isManual).put(proposed.source in BLIND_TURN_SOURCES)
            .put(worldModel.isNothingToFollow).put(worldModel.visionProblem != null).put(nowMs).put(nowMs - worldModel.timestampMs)
            .put(before.turnMs).put(before.lastTurnAtMs).maybe(before.seesSinceMs)
        NativeGate.putLimits(numbers, safetyState)
        numbers.put(policy.baseStopDistanceM).put(policy.reactionTimeS).put(policy.brakeDecelMps2).put(policy.personExtraStopM)
            .put(policy.objectCorridorMarginM).put(policy.personCorridorMarginM).put(policy.maxObjectHalfWidthM).put(policy.maxObjectAgeMs)
            .put(policy.minSlowSpeedMps).put(policy.unknownDistanceBearingDeg).put(policy.unknownDistanceSpeedMps)
        val cells = NativeGate.putBody(numbers, worldModel, withCells = !isManual && proposed.linearVelocityMps < 0f)
        val things = Sent()
        for (obj in worldModel.semanticObjects) {
            val x = obj.roverXM?.takeIf { it.isFinite() }
            val y = obj.roverYM?.takeIf { it.isFinite() }
            val isKnown = x != null && y != null
            things.put(nowMs - obj.timestampMs).put(isPerson(obj)).put(obj.roverBearingDeg)
                .put(isKnown).put(if (isKnown) x ?: 0f else 0f).put(if (isKnown) y ?: 0f else 0f)
                .put(obj.widthM?.takeIf { it.isFinite() } ?: 0f)
        }
        val map = worldModel.spatialMap
        return NativeGate.Question(
            numbers.numbers(), answerSize = 9 + 4 * worldModel.semanticObjects.size,
            things.numbers(), NativeBrain.flat(map.solidPoints), NativeGate.walls(map), cells,
        )
    }

    /** What Rust answered, with the texts that go with it; null when it makes no sense. */
    private fun vettedBy(
        numbers: DoubleArray, proposed: MotionCommand, worldModel: NavigationWorldModel, safetyState: SafetyState, nowMs: Long,
    ): Vetted? {
        val got = Got(numbers)
        val kind = got.int()
        val action = SafetyGateAction.entries.getOrNull(got.int()) ?: return null
        val linear = got.float()
        val angular = got.float()
        val why = got.int()
        val after = Blind(got.long(), got.long(), got.longOrNull())
        Held.entries.getOrNull(kind)?.let { return Vetted(held(it, proposed, worldModel, safetyState, nowMs), after) }
        if (kind != Held.entries.size) return null
        val reasons = mutableListOf<String>()
        if (why and BY_SAFETY_STATE != 0) reasons.addAll(safetyState.reasons)
        for (obj in worldModel.semanticObjects) {
            val meaning = got.int()
            val forwardM = got.float()
            val dStop = got.float()
            val allowed = got.float()
            if (why and BY_OBJECTS == 0) continue
            when (meaning) {
                0 -> Unit
                1 -> reasons.add(unknownDistance(obj))
                2 -> reasons.add(tooNear(obj, forwardM, dStop))
                3 -> reasons.add(slowFor(obj, forwardM, dStop, allowed))
                else -> return null
            }
        }
        if (why and BY_BESIDE != 0) reasons.add(TOO_CLOSE_BESIDE)
        if (why and BY_BEHIND != 0) reasons.add(NOT_FREE_BEHIND)
        if (why and BY_NO_ROOM != 0) reasons.add(NO_ROOM_TO_TURN)
        return Vetted(
            SafetyGateVerdict(
                safeCommand = proposed.copy(linearVelocityMps = linear, angularVelocityRadS = angular, timestampNs = nowMs * 1_000_000L),
                action = action,
                reasons = reasons,
                timestampMs = nowMs,
            ),
            after,
        )
    }

    /** For the comparison: what Kotlin says, and whether Rust says the same, emergency stops and lost links included. */
    internal fun compareWithRust(
        proposed: MotionCommand, worldModel: NavigationWorldModel, safetyState: SafetyState, isTransportConnected: Boolean, nowMs: Long,
    ): Pair<SafetyGateVerdict, Boolean> {
        val question = question(proposed, worldModel, safetyState, isTransportConnected, nowMs, blind)
        val own = vetHere(proposed, worldModel, safetyState, isTransportConnected, nowMs)
        val numbers = NativeGate.answerNow(question)?.takeIf { NativeGate.isUsable(it, question) }
        return own to (numbers != null && vettedBy(numbers, proposed, worldModel, safetyState, nowMs) == Vetted(own, blind))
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

        // What Rust gives as reasons, one bit each; the same in `gate.rs`.
        private const val BY_SAFETY_STATE = 1
        private const val BY_OBJECTS = 2
        private const val BY_BESIDE = 4
        private const val BY_BEHIND = 8
        private const val BY_NO_ROOM = 16

        private fun unknownDistance(obj: WorldObject) = "Semantic ${obj.label}#${obj.trackId} ahead with unknown distance: slow"

        private fun tooNear(obj: WorldObject, forwardM: Float, dStop: Float) =
            "Semantic ${obj.label}#${obj.trackId} in corridor at ${"%.2f".format(forwardM)} m " +
                "<= stop distance ${"%.2f".format(dStop)} m: forward motion stopped"

        private fun slowFor(obj: WorldObject, forwardM: Float, dStop: Float, allowed: Float) =
            "Semantic ${obj.label}#${obj.trackId} in corridor at ${"%.2f".format(forwardM)} m " +
                "<= ${"%.2f".format(2f * dStop)} m: slow to ${"%.2f".format(allowed)} m/s"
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
                    reasons.add(unknownDistance(obj))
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
                reasons.add(tooNear(obj, forwardM, dStop))
            } else if (forwardM <= 2f * dStop) {
                val allowed = maxOf(policy.minSlowSpeedMps, policy.maxSpeedForSlowBandMps(forwardM, isPerson))
                limit = minOf(limit ?: Float.MAX_VALUE, allowed)
                reasons.add(slowFor(obj, forwardM, dStop, allowed))
            }
        }
        return SemanticAssessment(stopForward = stop, speedLimitMps = limit, reasons = reasons)
    }

    private fun isPerson(obj: WorldObject): Boolean =
        obj.objectType == PerceptionObjectType.PERSON || obj.label.contains("person", ignoreCase = true)
}

