package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.SafetyLevel
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.nav.arbiter.CommandArbiter
import io.github.invinciblexray.andropi.nav.arbiter.CommandPriority
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.safety.NavigationSafetyGate
import io.github.invinciblexray.andropi.nav.safety.SafetyGateAction
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

/**
 * Deterministic unit tests covering:
 * M. Command arbitration (strict 8-tier hierarchy)
 * N. Safety override (safety gate overrules forward planner intent)
 * O. E-stop priority (highest priority over all inputs)
 * P. Localization lost (autonomous motion halts)
 * Q. Perception uncertain (untrusted geometry halts rover)
 * R. Map stale (stale observations trigger safety stop)
 * S. Link lost (transport disconnect triggers safe stop)
 * X. Manual mode regression (teleoperation commands correctly clamped by safety gate)
 */
class CommandArbitrationAndSafetyTest {

    private lateinit var arbiter: CommandArbiter
    private lateinit var safetyGate: NavigationSafetyGate
    private lateinit var emptyMap: LocalSpatialMap

    @Before
    fun setUp() {
        arbiter = CommandArbiter()
        safetyGate = NavigationSafetyGate()
        emptyMap = LocalSpatialMap()
    }

    private fun createWorldModel(
        pose: LocalPose = LocalPose.ORIGIN.copy(trackingState = TrackingQuality.TRACKING),
        geometryTrust: GeometryTrustLevel = GeometryTrustLevel.TRUSTED,
        timestampMs: Long = System.currentTimeMillis(),
    ): NavigationWorldModel {
        return NavigationWorldModel(
            pose = pose,
            spatialMap = emptyMap,
            geometryTrust = geometryTrust,
            timestampMs = timestampMs,
        )
    }

    // --- M. COMMAND ARBITRATION HIERARCHY TESTS ---
    @Test
    fun testCommandArbiter_EnforcesHierarchy_HardwareEStopOverAutonomousMotion() {
        val autoCmd = MotionCommand(linearVelocityMps = 0.35f, source = "AUTONOMOUS_NAV")
        val arbitrated = arbiter.arbitrate(
            hardwareEStop = true, // Priority 1
            safetyState = SafetyState.NOMINAL,
            isTransportConnected = true,
            localizationQuality = TrackingQuality.TRACKING,
            manualEmergencyStop = false,
            autonomousCommand = autoCmd,
        )

        assertEquals(CommandPriority.PRIORITY_1_HARDWARE_ESTOP, arbitrated.activePriority)
        assertTrue(arbitrated.command.emergencyStop)
        assertEquals(0.0f, arbitrated.command.linearVelocityMps, 0.001f)
    }

    @Test
    fun testCommandArbiter_EnforcesHierarchy_SafetyFaultOverAutonomousMotion() {
        val autoCmd = MotionCommand(linearVelocityMps = 0.35f, source = "AUTONOMOUS_NAV")
        val safetyFault = SafetyState(
            level = SafetyLevel.EMERGENCY_STOP,
            isEmergencyStop = true,
            reasons = listOf("Critical tilt hazard: 28° > 25°"),
        )

        val arbitrated = arbiter.arbitrate(
            hardwareEStop = false,
            safetyState = safetyFault, // Priority 2
            isTransportConnected = true,
            localizationQuality = TrackingQuality.TRACKING,
            manualEmergencyStop = false,
            autonomousCommand = autoCmd,
        )

        assertEquals(CommandPriority.PRIORITY_2_SAFETY_FAULT, arbitrated.activePriority)
        assertTrue(arbitrated.command.emergencyStop)
    }

    // --- O. E-STOP PRIORITY TESTS ---
    @Test
    fun testEStopPriority_OverridesAllSubsystems() {
        val autoCmd = MotionCommand(linearVelocityMps = 0.35f, source = "AUTONOMOUS_NAV")
        val manualCmd = MotionCommand(linearVelocityMps = 0.50f, source = "MANUAL_TELEOP")

        val arbitrated = arbiter.arbitrate(
            hardwareEStop = false,
            safetyState = SafetyState.NOMINAL,
            isTransportConnected = true,
            localizationQuality = TrackingQuality.TRACKING,
            manualEmergencyStop = true, // Priority 4
            manualCommand = manualCmd,
            autonomousCommand = autoCmd,
        )

        assertEquals(CommandPriority.PRIORITY_4_MANUAL_EMERGENCY_OVERRIDE, arbitrated.activePriority)
        assertTrue(arbitrated.command.emergencyStop)
    }

    /** The rover got a plain STOP then, and latched nothing until it knew its place again. */
    @Test
    fun testEStopPriority_AlsoWhenThePlaceIsLost() {
        val arbitrated = arbiter.arbitrate(
            hardwareEStop = false,
            safetyState = SafetyState.NOMINAL,
            isTransportConnected = true,
            localizationQuality = TrackingQuality.LOST,
            manualEmergencyStop = true,
            autonomousCommand = MotionCommand(linearVelocityMps = 0.35f, source = "AUTONOMOUS_NAV"),
        )

        assertEquals(CommandPriority.PRIORITY_4_MANUAL_EMERGENCY_OVERRIDE, arbitrated.activePriority)
        assertTrue(arbitrated.command.emergencyStop)
    }

    // --- P. LOCALIZATION LOST TESTS ---
    @Test
    fun testCommandArbiter_LocalizationLostForcesHalt() {
        val autoCmd = MotionCommand(linearVelocityMps = 0.35f, source = "AUTONOMOUS_NAV")

        val arbitrated = arbiter.arbitrate(
            hardwareEStop = false,
            safetyState = SafetyState.NOMINAL,
            isTransportConnected = true,
            localizationQuality = TrackingQuality.LOST, // Priority 5
            manualEmergencyStop = false,
            autonomousCommand = autoCmd,
        )

        assertEquals(CommandPriority.PRIORITY_5_LOCALIZATION_FAILURE, arbitrated.activePriority)
        assertEquals(0.0f, arbitrated.command.linearVelocityMps, 0.001f)
        assertEquals(0.0f, arbitrated.command.angularVelocityRadS, 0.001f)
    }

    // --- S. LINK LOST TESTS ---
    @Test
    fun testCommandArbiter_LinkLostForcesHalt() {
        val autoCmd = MotionCommand(linearVelocityMps = 0.35f, source = "AUTONOMOUS_NAV")

        val arbitrated = arbiter.arbitrate(
            hardwareEStop = false,
            safetyState = SafetyState.NOMINAL,
            isTransportConnected = false, // Priority 3
            localizationQuality = TrackingQuality.TRACKING,
            manualEmergencyStop = false,
            autonomousCommand = autoCmd,
        )

        assertEquals(CommandPriority.PRIORITY_3_COMMUNICATION_FAILURE, arbitrated.activePriority)
        assertEquals(0.0f, arbitrated.command.linearVelocityMps, 0.001f)
    }

    // --- N. SAFETY OVERRIDE (DETERMINISTIC SAFETY GATE) TESTS ---
    @Test
    fun testSafetyGate_OverridesProposedMotionWhenEStopTriggered() {
        val proposed = MotionCommand(linearVelocityMps = 0.35f, source = "AUTONOMOUS_NAV")
        val worldModel = createWorldModel()
        val safetyState = SafetyState(
            level = SafetyLevel.EMERGENCY_STOP,
            isEmergencyStop = true,
            reasons = listOf("Obstacle collision danger"),
        )

        val verdict = safetyGate.vetCommand(proposed, worldModel, safetyState, isTransportConnected = true)

        assertEquals(SafetyGateAction.ESTOP, verdict.action)
        assertTrue(verdict.safeCommand.emergencyStop)
        assertEquals(0.0f, verdict.safeCommand.linearVelocityMps, 0.001f)
    }

    // --- Q. PERCEPTION UNCERTAIN TESTS ---
    @Test
    fun testSafetyGate_UntrustedPerceptionForcesSafeStop() {
        val proposed = MotionCommand(linearVelocityMps = 0.35f, source = "AUTONOMOUS_NAV")
        val worldModel = createWorldModel(geometryTrust = GeometryTrustLevel.UNTRUSTED)

        val verdict = safetyGate.vetCommand(proposed, worldModel, SafetyState.NOMINAL, isTransportConnected = true)

        assertEquals(SafetyGateAction.STOP, verdict.action)
        assertEquals(0.0f, verdict.safeCommand.linearVelocityMps, 0.001f)
        assertTrue(verdict.reasons.any { it.contains("geometry", ignoreCase = true) })
    }

    @Test
    fun safetyGate_saysWhenThePhoneStandsUpright() {
        val proposed = MotionCommand(linearVelocityMps = 0.35f, source = "AUTONOMOUS_NAV")
        val worldModel = createWorldModel(geometryTrust = GeometryTrustLevel.UNTRUSTED).copy(visionProblem = "The phone is upright.")

        val verdict = safetyGate.vetCommand(proposed, worldModel, SafetyState.NOMINAL, isTransportConnected = true)

        assertEquals(SafetyGateAction.STOP, verdict.action)
        assertEquals(0.0f, verdict.safeCommand.linearVelocityMps, 0.001f)
        assertEquals(listOf("The phone is upright."), verdict.reasons)
    }

    private fun plainWall() = createWorldModel(geometryTrust = GeometryTrustLevel.UNTRUSTED).copy(isNothingToFollow = true)

    private fun vetBlind(v: Float, w: Float, source: String = "LOOK_AROUND", world: NavigationWorldModel = plainWall(), safety: SafetyState = SafetyState.NOMINAL, nowMs: Long = System.currentTimeMillis()) =
        safetyGate.vetCommand(MotionCommand(linearVelocityMps = v, angularVelocityRadS = w, source = source), world, safety, isTransportConnected = true, nowMs = nowMs).safeCommand

    @Test
    fun beforeAPlainWall_onlyTurningOnTheSpotToLookElsewhereIsAllowed() {
        assertEquals("turns to look elsewhere", 0.6f, vetBlind(0f, 0.6f).angularVelocityRadS, 0f)
        for ((v, w, source) in listOf(Triple(0.12f, 0f, "AUTONOMOUS_NAV"), Triple(0.05f, 0.6f, "LOOK_AROUND"), Triple(-0.1f, 0f, "BACKING_OFF"), Triple(0f, 0.6f, "SOMETHING_ELSE"))) {
            val safe = vetBlind(v, w, source)
            assertEquals("$source $v $w", 0f, safe.linearVelocityMps, 0f)
            assertEquals("$source $v $w", 0f, safe.angularVelocityRadS, 0f)
        }
        assertEquals("the phone stands wrong", 0f, vetBlind(0f, 0.6f, world = plainWall().copy(visionProblem = "The phone is upright.")).angularVelocityRadS, 0f)
        assertEquals("no gyro, or it contradicts the picture", 0f, vetBlind(0f, 0.6f, world = plainWall().copy(isNothingToFollow = false)).angularVelocityRadS, 0f)
        assertEquals("held", 0f, vetBlind(0f, 0.6f, safety = SafetyState.NOMINAL.copy(holdStill = true)).angularVelocityRadS, 0f)
        emptyMap.obstaclePoints = listOf(0.10f to 0.12f)
        val small = plainWall().copy(roverSize = io.github.invinciblexray.andropi.core.model.RoverSize(widthM = 0.16f, lengthM = 0.22f))
        assertEquals("a corner would touch it", 0f, vetBlind(0f, 0.6f, world = small).angularVelocityRadS, 0f)
        assertEquals("the other way round there is room", -0.6f, vetBlind(0f, -0.6f, world = small.copy(spatialMap = emptyMap)).angularVelocityRadS, 0f)
        emptyMap.obstaclePoints = emptyList()
        emptyMap.wallFeet = listOf(0.10f to 0.12f)
        assertEquals("the same for the foot of a wall", 0f, vetBlind(0f, 0.6f, world = small).angularVelocityRadS, 0f)
        emptyMap.wallFeet = emptyList()
    }

    @Test
    fun beforeAPlainWall_itDoesNotTurnForEver() {
        var now = System.currentTimeMillis()
        fun turnsFor(ticks: Int) = (1..ticks).count { now += 100; vetBlind(0f, 0.6f, world = plainWall().copy(timestampMs = now), nowMs = now).angularVelocityRadS != 0f }
        assertEquals(50, turnsFor(200))
        assertEquals("not again by itself", 0, turnsFor(50))
        fun sees(ticks: Int) = repeat(ticks) {
            now += 100
            safetyGate.vetCommand(MotionCommand.STOP, createWorldModel().copy(timestampMs = now), SafetyState.NOMINAL, isTransportConnected = true, nowMs = now)
        }
        sees(2)
        assertEquals("somebody walked past", 0, turnsFor(5))
        sees(8)
        assertTrue("after it has seen something again", turnsFor(3) > 0)
    }

    @Test
    fun nothingToFollow_isNotAWrongPhone_noGyroOrAContradiction() {
        val sector = io.github.invinciblexray.andropi.vision.SectorTtc("LEFT", null, null, io.github.invinciblexray.andropi.vision.SectorRisk.SAFE, 0)
        val plain = io.github.invinciblexray.andropi.vision.GeometricVisionResult(
            detectedFeaturesCount = 1, trackedFeaturesCount = 1, validFlowCount = 1, foeX = 0f, foeY = 0f, isDivergent = false, foeConfidence = 0f,
            ttcResult = io.github.invinciblexray.andropi.vision.RegionalTtcResult(left = sector, center = sector, right = sector, minTtcSec = null), processingTimeMs = 1L,
            isTurnMeasured = true,
        )
        assertTrue(plain.isNothingToFollow)
        assertFalse("no gyro", plain.copy(isTurnMeasured = false).isNothingToFollow)
        assertFalse("many points that do not fit: a hand moves there", plain.copy(validFlowCount = 40).isNothingToFollow)
        assertFalse(plain.copy(problem = "The phone is upright.").isNothingToFollow)
        assertFalse(plain.copy(consistency = io.github.invinciblexray.andropi.vision.VisualImuConsistency.CONFLICTING).isNothingToFollow)
        assertFalse(plain.copy(geometryTrust = GeometryTrustLevel.TRUSTED).isNothingToFollow)
    }

    // --- R. MAP STALE TESTS ---
    @Test
    fun testSafetyGate_StaleWorldModelForcesSafeStop() {
        val proposed = MotionCommand(linearVelocityMps = 0.35f, source = "AUTONOMOUS_NAV")
        val now = System.currentTimeMillis()
        // World model is 2500ms old (> 1000ms max age)
        val staleModel = createWorldModel(timestampMs = now - 2500L)

        val verdict = safetyGate.vetCommand(proposed, staleModel, SafetyState.NOMINAL, isTransportConnected = true, nowMs = now)

        assertEquals(SafetyGateAction.STOP, verdict.action)
        assertEquals(0.0f, verdict.safeCommand.linearVelocityMps, 0.001f)
        assertTrue(verdict.reasons.any { it.contains("stale", ignoreCase = true) })
    }

    // --- X. MANUAL MODE REGRESSION TESTS ---
    @Test
    fun testManualTeleop_ClampedBySafetyGateCaution() {
        val proposedManual = MotionCommand(linearVelocityMps = 0.60f, source = "MANUAL_TELEOP")
        val worldModel = createWorldModel()
        // Safety state is CAUTION with speed limit 0.20 m/s
        val cautionSafety = SafetyState(
            level = SafetyLevel.CAUTION,
            speedLimitMps = 0.20f,
            reasons = listOf("Obstacle caution zone"),
        )

        val verdict = safetyGate.vetCommand(proposedManual, worldModel, cautionSafety, isTransportConnected = true)

        assertEquals(SafetyGateAction.SLOW, verdict.action)
        assertEquals(0.20f, verdict.safeCommand.linearVelocityMps, 0.001f)
    }

    // --- REMEMBERED OBSTACLES BESIDE THE ROVER ---
    private fun vetBeside(obstacle: Pair<Float, Float>, v: Float, w: Float, source: String = "AUTONOMOUS_NAV"): MotionCommand {
        emptyMap.obstaclePoints = listOf(obstacle)
        val proposed = MotionCommand(linearVelocityMps = v, angularVelocityRadS = w, source = source)
        return safetyGate.vetCommand(proposed, createWorldModel(), SafetyState.NOMINAL, isTransportConnected = true).safeCommand
    }

    @Test
    fun aCurveTowardsSomethingBeside_isStopped_andDoesNotBecomeATurnIntoIt() {
        val safe = vetBeside(0.10f to 0.23f, v = 0.18f, w = 0.8f)
        assertEquals(0f, safe.linearVelocityMps, 0f)
        assertEquals("a corner would reach it", 0f, safe.angularVelocityRadS, 0f)
    }

    @Test
    fun whatIsHiddenBehindAThing_isNotTouchedEither_whatStoodThereEarlierDoesNotStop() {
        emptyMap.obstaclePoints = listOf(-0.06f to 0.27f) // the front corner, already passed
        val curve = MotionCommand(linearVelocityMps = 0.12f, angularVelocityRadS = 0.5f, source = "AUTONOMOUS_NAV")
        fun speed() = safetyGate.vetCommand(curve, createWorldModel(), SafetyState.NOMINAL, isTransportConnected = true).safeCommand.linearVelocityMps
        assertEquals(0.12f, speed(), 0f)
        emptyMap.earlierPoints = listOf(0.12f to 0.20f)
        assertEquals("only known from an earlier run", 0.12f, speed(), 0f)
        emptyMap.hiddenPoints = listOf(0.12f to 0.20f)
        assertEquals(0f, speed(), 0f)
        emptyMap.hiddenPoints = emptyList()
    }

    @Test
    fun drivingAwayFromSomethingBeside_staysPossible() {
        assertEquals(0.18f, vetBeside(-0.05f to 0.20f, v = 0.18f, w = 0f).linearVelocityMps, 0f)
    }

    @Test
    fun passingWithRoom_staysPossible() {
        assertEquals(0.18f, vetBeside(0.10f to 0.35f, v = 0.18f, w = 0f).linearVelocityMps, 0f)
    }

    @Test
    fun manualDrivingAndReversing_areNotTouchedByTheSideCheck() {
        assertEquals(0.18f, vetBeside(0.10f to 0.20f, v = 0.18f, w = 0.8f, source = "OPERATOR_MANUAL").linearVelocityMps, 0f)
        assertEquals(-0.18f, vetBeside(0.10f to 0.20f, v = -0.18f, w = 0f, source = "OPERATOR_MANUAL").linearVelocityMps, 0f)
        assertEquals("by itself never back into the unknown", 0f, vetBeside(0.10f to 0.20f, v = -0.18f, w = 0f).linearVelocityMps, 0f)
        for (gx in 0 until emptyMap.gridWidth) for (gy in 0 until emptyMap.gridHeight) emptyMap.updateCell(gx, gy, io.github.invinciblexray.andropi.mapping.MapCellState.FREE, 0.9f, 1L)
        assertEquals(-0.18f, vetBeside(0.10f to 0.20f, v = -0.18f, w = 0f).linearVelocityMps, 0f)
    }
}
