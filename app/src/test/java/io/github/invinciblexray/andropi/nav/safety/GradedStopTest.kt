package io.github.invinciblexray.andropi.nav.safety

import io.github.invinciblexray.andropi.control.safety.LinkRhythm
import io.github.invinciblexray.andropi.control.safety.SafetyController
import io.github.invinciblexray.andropi.core.model.Esp32SensorState
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.esp32.transport.MockTransport
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.AutonomousNavigator
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.state.NavigationState
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import kotlinx.coroutines.runBlocking
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

/** Short trouble stops the rover at once but does not end the drive; lasting trouble is an E-stop. The whole chain, 10 ticks a second. */
class GradedStopTest {
    private lateinit var transport: MockTransport
    private lateinit var navigator: AutonomousNavigator
    private lateinit var safety: SafetyController
    private val map = LocalSpatialMap().apply {
        for (gx in 25..55) for (gy in 22..38) updateCell(gx, gy, MapCellState.FREE, 0.9f, 1L)
    }
    private var now = System.currentTimeMillis()
    private var telemetryMs = 0L
    private var x = 0f

    @Before
    fun setUp() = runBlocking {
        transport = MockTransport()
        transport.open()
        safety = SafetyController(transport)
        navigator = AutonomousNavigator(commandSender = RoverCommandSender(transport))
        repeat(40) { tick() }
    }

    private suspend fun tick(
        telemetry: Boolean = true, pitch: Float = 0f, visibility: Float? = 0.5f, tracking: TrackingQuality = TrackingQuality.TRACKING,
        latched: Boolean = false, picture: Boolean = true,
    ) {
        now += 100
        if (telemetry) telemetryMs = now
        if (moves) x += 0.01f
        if (picture) pictureMs = now
        val world = NavigationWorldModel(LocalPose(xM = x, trackingState = tracking), map, geometryTrust = GeometryTrustLevel.TRUSTED, timestampMs = pictureMs)
        val rover = Esp32SensorState(timestampMs = telemetryMs, chassisImuPitchDeg = pitch, chassisImuRollDeg = 0f, firmwareEstopLatched = latched)
        navigator.tick(world, safety.evaluate(rover, null, visibility, true, now), true, now)
    }

    private var pictureMs = 0L
    private val out get() = navigator.lastSafetyVerdict.value!!.safeCommand
    private val moves get() = navigator.lastSafetyVerdict.value?.safeCommand?.let { it.linearVelocityMps > 0f } == true
    private val stands get() = out.linearVelocityMps == 0f && out.angularVelocityRadS == 0f
    private fun sent(command: String) = transport.sentRawLines.count { it.contains("\"$command\"") }

    private suspend fun setOff() {
        val world = NavigationWorldModel(LocalPose(xM = x, trackingState = TrackingQuality.TRACKING), map, geometryTrust = GeometryTrustLevel.TRUSTED, timestampMs = now)
        assertTrue(navigator.setGoal(LocalGoal(2.0f, 0f), world, now).isValid)
        repeat(3) { tick() }
        assertTrue("drives: ${navigator.stateMachine.snapshot.value} ${navigator.lastSafetyVerdict.value}", moves)
    }

    private suspend fun goesOnWithin(ticks: Int) {
        var n = 0
        while (!moves && n++ < ticks) tick()
        assertTrue("goes on by itself: ${navigator.stateMachine.snapshot.value}", moves)
        assertNotNull(navigator.activeGoal.value)
        assertEquals("the rover was never latched", 0, sent("EMERGENCY_STOP"))
    }

    @Test
    fun oneBadPicture_stops_andGoesOn() = runBlocking {
        setOff()
        tick(visibility = 0.03f)
        assertTrue(stands)
        tick()
        assertTrue("not with the first clear picture", stands)
        goesOnWithin(6)
    }

    @Test
    fun gapInTheRoverData_stopsSooner_andGoesOn() = runBlocking {
        setOff()
        repeat(4) { tick(telemetry = false) }
        assertTrue("a quick link: still within what may happen", moves)
        repeat(9) { tick(telemetry = false); assertTrue(stands) }
        goesOnWithin(8)
    }

    @Test
    fun lastingGap_isAnEstop_andTheGoalIsGone() = runBlocking {
        setOff()
        repeat(35) { tick(telemetry = false) }
        assertEquals(NavigationState.ESTOP, navigator.stateMachine.currentState)
        assertNull(navigator.activeGoal.value)
        repeat(30) { tick() }
        assertTrue("never drives on after an E-stop", stands)
    }

    @Test
    fun oneBump_goesOn_butRealTiltIsAnEstop() = runBlocking {
        setOff()
        tick(pitch = 32f)
        assertTrue(stands)
        goesOnWithin(8)
        // Rocking around the limit is not a single bump.
        for (p in listOf(26f, 24f, 26f, 24f, 26f)) tick(pitch = p)
        assertEquals(NavigationState.ESTOP, navigator.stateMachine.currentState)
    }

    @Test
    fun fallingOver_isAnEstopAtOnce() = runBlocking {
        setOff()
        tick(pitch = 45f)
        assertTrue(out.emergencyStop)
        assertEquals(1, sent("EMERGENCY_STOP"))
    }

    @Test
    fun oneTiltedReading_thenSilence_isNotCountedAgainAndAgain() = runBlocking {
        setOff()
        tick(pitch = 26f)
        repeat(4) { tick(pitch = 26f, telemetry = false) }
        assertTrue(stands)
        assertFalse(out.emergencyStop)
    }

    @Test
    fun coveredLens_doesNotGoOnBeforeTheRoverKnowsWhereItIs() = runBlocking {
        setOff()
        repeat(15) { tick(visibility = 0.03f) }
        repeat(20) { tick(tracking = TrackingQuality.LOST); assertTrue(stands) }
        repeat(20) { tick(picture = false); if (now - pictureMs > 100) assertTrue("the same old picture proves nothing", stands) }
        goesOnWithin(10)
    }

    @Test
    fun operatorsStop_duringAHold_isKept() = runBlocking {
        setOff()
        tick(visibility = 0.03f)
        navigator.triggerEmergencyStop()
        repeat(30) { tick(latched = true) }
        assertEquals(NavigationState.ESTOP, navigator.stateMachine.currentState)
        assertNull(navigator.activeGoal.value)
        assertEquals(0, sent("CLEAR_ESTOP"))
    }

    @Test
    fun buttonHeldThroughALongerStop_mustBePressedAgain() = runBlocking {
        suspend fun held(ticks: Int, source: String, visibility: Float = 0.5f) = repeat(ticks) {
            navigator.setManualCommand(MotionCommand(linearVelocityMps = -0.2f, source = source), holdMs = 600L, nowMs = now)
            tick(visibility = visibility)
        }
        for (source in listOf("OPERATOR_MANUAL", AutonomousNavigator.REMOTE_MANUAL)) {
            navigator.setManualCommand(null)
            repeat(110) { tick() } // long enough for the stops before to be forgotten
            held(3, source)
            assertTrue(out.linearVelocityMps < 0f)
            held(4, source, visibility = 0.03f)
            assertTrue(stands)
            held(12, source)
            assertTrue("a blink does not take the button away", out.linearVelocityMps < 0f)
            held(15, source, visibility = 0.03f)
            held(40, source)
            assertTrue("$source must be let go first", stands)
        }
        navigator.setManualCommand(null)
        held(3, "OPERATOR_MANUAL")
        assertTrue("a new press drives", out.linearVelocityMps < 0f)
    }

    @Test
    fun buttonPressedDuringALongerStop_mustBePressedAgain() = runBlocking {
        repeat(12) { tick(visibility = 0.03f) }
        suspend fun press(ticks: Int, visibility: Float) = repeat(ticks) {
            navigator.setManualCommand(MotionCommand(linearVelocityMps = -0.2f, source = "OPERATOR_MANUAL"), holdMs = 600L, nowMs = now)
            tick(visibility = visibility)
            assertTrue(stands)
        }
        press(10, 0.03f)
        press(40, 0.5f)
    }

    @Test
    fun backendsStop_staysThroughAStop() = runBlocking {
        setOff()
        navigator.setManualCommand(MotionCommand.STOP.copy(source = AutonomousNavigator.REMOTE_MANUAL), holdMs = null, nowMs = now)
        repeat(3) { tick(); assertTrue(stands) }
        repeat(15) { tick(visibility = 0.03f) }
        repeat(40) { tick(); assertTrue("the backend said STOP", stands) }
        assertNotNull(navigator.pendingManualCommand)
    }

    @Test
    fun flickeringPicture_takesTheGoalAwayInTheEnd() = runBlocking {
        setOff()
        repeat(150) { tick(visibility = if (it % 3 == 0) 0.5f else 0.05f) }
        assertNull(navigator.activeGoal.value)
        assertTrue("Follow me gives up too", navigator.isHeldTooLong)
        repeat(60) { tick(); assertTrue(stands) }
        assertFalse(navigator.isHeldTooLong)
    }

    @Test
    fun clockSetBack_doesNotKeepTheRoverStandingForever() {
        val clear = SafetyState.NOMINAL
        val hold = HoldStill()
        hold.next(clear.copy(holdStill = true, telemetryTimestampMs = 100_000L), true, 100_000L, 100_000L)
        for (t in listOf(100_100L, 100_200L)) hold.next(clear.copy(telemetryTimestampMs = t), true, t, t)
        var t = 40_000L // a minute back
        var ticks = 0
        while (hold.next(clear.copy(telemetryTimestampMs = t), true, t, t).holdStill && ticks++ < 20) t += 100
        assertTrue("$ticks", ticks in 3..5)
    }

    @Test
    fun tiltFromBeforeAGap_doesNotCount() {
        fun tilt(deg: Float, atMs: Long) = safety.evaluate(Esp32SensorState(timestampMs = atMs, chassisImuPitchDeg = deg, chassisImuRollDeg = 0f), null, 0.5f, true, atMs)
        assertTrue(tilt(26f, now + 100).holdStill)
        val later = tilt(26f, now + 60_000)
        assertTrue(later.holdStill && !later.isEmergencyStop)
    }

    @Test
    fun troubleThatKeepsComing_waitsLongerEachTime() = runBlocking {
        setOff()
        val waits = List(3) {
            tick(visibility = 0.03f)
            var n = 0
            while (!moves && n++ < 60) tick()
            n
        }
        assertTrue("$waits", waits[1] > waits[0] && waits[2] > waits[1])
        assertNotNull(navigator.activeGoal.value)
    }

    @Test
    fun linkThatIsUsuallySlow_isNotCalledLate_andNoLinkGetsMoreThanTheFixedLimit() {
        fun late(gap: (Int) -> Long): Long {
            val r = LinkRhythm()
            var t = 0L
            repeat(80) { t += gap(it); r.note(t) }
            return r.lateAfterMs(1_000L)
        }
        assertEquals(400L, late { 100L })
        assertEquals(1_000L, late { if (it % 5 == 0) 600L else 350L })
        assertEquals(1_000L, late { 5_000L })
        assertEquals("nothing learned yet", 1_000L, LinkRhythm().lateAfterMs(1_000L))
    }
}
