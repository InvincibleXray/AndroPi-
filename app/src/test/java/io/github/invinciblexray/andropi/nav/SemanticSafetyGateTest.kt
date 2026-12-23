package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.core.PerceptionObjectType
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.SafetyLevel
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.nav.model.DistanceCertainty
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.model.WorldObject
import io.github.invinciblexray.andropi.nav.safety.NavigationSafetyGate
import io.github.invinciblexray.andropi.nav.safety.SafetyGateAction
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * F6: YOLO (semantic) objects in the forward corridor stop / slow FORWARD motion in the
 * NavigationSafetyGate. They never increase speed, never block reverse or turn-in-place,
 * and the e-stop still wins.
 */
class SemanticSafetyGateTest {

    private val now = 1_000_000L
    private val gate = NavigationSafetyGate()

    private fun obj(
        xM: Float?,
        yM: Float?,
        type: PerceptionObjectType = PerceptionObjectType.PERSON,
        label: String = if (type == PerceptionObjectType.PERSON) "person" else "box",
        widthM: Float? = 0.40f,
        bearingDeg: Float = 0f,
        timestampMs: Long = now,
    ) = WorldObject(
        trackId = 7,
        label = label,
        objectType = type,
        confidence = 0.9f,
        timestampMs = timestampMs,
        roverDistanceM = if (xM != null && yM != null) kotlin.math.hypot(xM, yM) else null,
        roverBearingDeg = bearingDeg,
        roverXM = xM,
        roverYM = yM,
        widthM = widthM,
        distanceCertainty = if (xM != null) DistanceCertainty.ESTIMATED_PRIOR else DistanceCertainty.UNKNOWN,
    )

    private fun model(vararg objects: WorldObject) = NavigationWorldModel(
        pose = LocalPose.ORIGIN.copy(trackingState = TrackingQuality.TRACKING),
        spatialMap = LocalSpatialMap().apply {
            for (gx in 0 until gridWidth) for (gy in 0 until gridHeight) updateCell(gx, gy, io.github.invinciblexray.andropi.mapping.MapCellState.FREE, 0.9f, 1L)
        },
        geometryTrust = io.github.invinciblexray.andropi.vision.GeometryTrustLevel.TRUSTED,
        timestampMs = now,
        semanticObjects = objects.toList(),
    )

    private fun vet(cmd: MotionCommand, wm: NavigationWorldModel, safety: SafetyState = SafetyState.NOMINAL) =
        gate.vetCommand(cmd, wm, safety, isTransportConnected = true, nowMs = now)

    @Test
    fun personInCorridorAt40cm_forwardCommand_isStopped() {
        val v = vet(MotionCommand(linearVelocityMps = 0.2f, source = "OPERATOR_MANUAL"), model(obj(0.4f, 0.0f)))
        assertEquals(SafetyGateAction.STOP, v.action)
        assertEquals(0f, v.safeCommand.linearVelocityMps, 1e-6f)
        assertTrue(v.reasons.any { it.contains("person") })
    }

    @Test
    fun samePersonOutsideCorridor_commandUnchanged() {
        val v = vet(MotionCommand(linearVelocityMps = 0.2f), model(obj(0.4f, 1.0f)))
        assertEquals(SafetyGateAction.ALLOW, v.action)
        assertEquals(0.2f, v.safeCommand.linearVelocityMps, 1e-6f)
    }

    @Test
    fun noSemanticObjects_commandUnchanged() {
        val v = vet(MotionCommand(linearVelocityMps = 0.3f, angularVelocityRadS = 0.2f), model())
        assertEquals(SafetyGateAction.ALLOW, v.action)
        assertEquals(0.3f, v.safeCommand.linearVelocityMps, 1e-6f)
        assertEquals(0.2f, v.safeCommand.angularVelocityRadS, 1e-6f)
    }

    @Test
    fun obstacleInSlowBand_forwardSpeedIsClampedButNotStopped() {
        // v = 0.3: d_stop = 0.30 + 0.15 + 0.09 = 0.54 m, slow band up to 1.08 m.
        val wm = model(obj(1.0f, 0.0f, type = PerceptionObjectType.OBSTACLE, widthM = 0.3f))
        val v = vet(MotionCommand(linearVelocityMps = 0.3f), wm)
        assertEquals(SafetyGateAction.SLOW, v.action)
        val expected = gate.policy.maxSpeedForSlowBandMps(1.0f, isPerson = false) // ~0.262 m/s
        assertEquals(expected, v.safeCommand.linearVelocityMps, 1e-4f)
        assertTrue(v.safeCommand.linearVelocityMps > 0f)
        assertTrue(v.safeCommand.linearVelocityMps < 0.3f)
    }

    @Test
    fun personInSlowBand_isSlowed() {
        // Person, v = 0.2: d_stop = 0.30 + 0.30 + 0.10 + 0.04 = 0.74 m; 1.2 m is in the slow band.
        val v = vet(MotionCommand(linearVelocityMps = 0.2f), model(obj(1.2f, 0.1f)))
        assertEquals(SafetyGateAction.SLOW, v.action)
        assertTrue(v.safeCommand.linearVelocityMps < 0.2f)
        assertTrue(v.safeCommand.linearVelocityMps > 0f)
    }

    @Test
    fun objectBeyondSlowBand_noEffect() {
        val v = vet(MotionCommand(linearVelocityMps = 0.2f), model(obj(2.5f, 0.0f)))
        assertEquals(SafetyGateAction.ALLOW, v.action)
        assertEquals(0.2f, v.safeCommand.linearVelocityMps, 1e-6f)
    }

    @Test
    fun reverse_isAllowedWithPersonAhead() {
        val v = vet(MotionCommand(linearVelocityMps = -0.2f), model(obj(0.4f, 0.0f)))
        assertEquals(SafetyGateAction.ALLOW, v.action)
        assertEquals(-0.2f, v.safeCommand.linearVelocityMps, 1e-6f)
    }

    @Test
    fun turnInPlace_isAllowedWithPersonAhead() {
        val v = vet(MotionCommand(linearVelocityMps = 0f, angularVelocityRadS = 0.8f), model(obj(0.4f, 0.0f)))
        assertEquals(SafetyGateAction.ALLOW, v.action)
        assertEquals(0.8f, v.safeCommand.angularVelocityRadS, 1e-6f)
    }

    @Test
    fun arcTowardsPerson_dropsForwardPart_keepsTurn() {
        val v = vet(MotionCommand(linearVelocityMps = 0.2f, angularVelocityRadS = 0.5f), model(obj(0.4f, 0.0f)))
        assertEquals(SafetyGateAction.STOP, v.action)
        assertEquals(0f, v.safeCommand.linearVelocityMps, 1e-6f)
        assertEquals(0.5f, v.safeCommand.angularVelocityRadS, 1e-6f)
    }

    @Test
    fun emergencyStop_stillWins() {
        val estopSafety = SafetyState(level = SafetyLevel.EMERGENCY_STOP, isEmergencyStop = true, reasons = listOf("HW ESTOP"))
        val v = vet(MotionCommand(linearVelocityMps = -0.2f), model(obj(3.0f, 0.0f)), estopSafety)
        assertEquals(SafetyGateAction.ESTOP, v.action)
        assertTrue(v.safeCommand.emergencyStop)

        val v2 = vet(MotionCommand(emergencyStop = true), model(obj(0.4f, 0.0f)))
        assertEquals(SafetyGateAction.ESTOP, v2.action)
        assertTrue(v2.safeCommand.emergencyStop)
    }

    @Test
    fun staleObject_isIgnored() {
        val stale = obj(0.4f, 0.0f, timestampMs = now - 1_500L)
        val v = vet(MotionCommand(linearVelocityMps = 0.2f), model(stale))
        assertEquals(SafetyGateAction.ALLOW, v.action)
        assertEquals(0.2f, v.safeCommand.linearVelocityMps, 1e-6f)
    }

    @Test
    fun semanticLimit_neverIncreasesSpeed() {
        // v = 0.04 with an obstacle at 0.5 m (slow band): the slow-band floor (0.05) must not raise v.
        val wm = model(obj(0.5f, 0.0f, type = PerceptionObjectType.OBSTACLE))
        val v = vet(MotionCommand(linearVelocityMps = 0.04f), wm)
        assertEquals(0.04f, v.safeCommand.linearVelocityMps, 1e-6f)
    }

    @Test
    fun caution_andSemantic_combine_toTheMoreConservative() {
        val caution = SafetyState(level = SafetyLevel.CAUTION, speedLimitMps = 0.25f, reasons = listOf("caution"))
        val v = vet(MotionCommand(linearVelocityMps = 0.5f), model(obj(0.4f, 0.0f)), caution)
        assertEquals(SafetyGateAction.STOP, v.action)
        assertEquals(0f, v.safeCommand.linearVelocityMps, 1e-6f)
        assertTrue(v.reasons.contains("caution"))
    }

    @Test
    fun unknownDistanceObjectStraightAhead_slowsDown() {
        val unknown = obj(xM = null, yM = null, bearingDeg = 5f)
        val v = vet(MotionCommand(linearVelocityMps = 0.3f), model(unknown))
        assertEquals(SafetyGateAction.SLOW, v.action)
        assertTrue(v.safeCommand.linearVelocityMps <= gate.policy.unknownDistanceSpeedMps + 1e-6f)
    }

    @Test
    fun stopDistance_formula_matchesSpec() {
        val p = gate.policy
        // base 0.30 + v·0.5 + v²/(2·0.5)
        assertEquals(0.30f + 0.15f + 0.09f, p.stopDistanceM(0.3f, isPerson = false), 1e-5f)
        assertEquals(0.30f + 0.30f + 0.10f + 0.04f, p.stopDistanceM(0.2f, isPerson = true), 1e-5f)
        assertEquals(0f, p.maxSpeedForSlowBandMps(0.5f, isPerson = false), 1e-6f)
    }
}
