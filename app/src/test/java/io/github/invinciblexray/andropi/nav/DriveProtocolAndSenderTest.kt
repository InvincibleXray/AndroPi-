package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.bridge.BridgeCodec
import io.github.invinciblexray.andropi.bridge.BridgeParse
import io.github.invinciblexray.andropi.core.model.ManualSpeedSetting
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.esp32.transport.MockTransport
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.robot.transport.RobotTransport
import kotlinx.coroutines.runBlocking
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

/**
 * F5 — continuous DRIVE{v, w} protocol (firmware protocol 1.1):
 * codec encoding, sender pacing / failsafes, lastSentMotion bookkeeping, CONFIG,
 * and backward-compatible telemetry parsing.
 */
class DriveProtocolAndSenderTest {

    /** Transport whose writes can be forced to fail (to verify lastSentMotion bookkeeping). */
    private class FlakyTransport(
        val delegate: MockTransport = MockTransport(),
    ) : RobotTransport by delegate {
        var failWrites = false
        override suspend fun sendRaw(line: String): Boolean =
            if (failWrites) false else delegate.sendRaw(line)
    }

    private lateinit var mockTransport: MockTransport
    private lateinit var sender: RoverCommandSender

    @Before
    fun setUp() = runBlocking {
        mockTransport = MockTransport()
        mockTransport.open()
        sender = RoverCommandSender(mockTransport, heartbeatIntervalMs = 1_000L)
    }

    private fun doc(line: String): JsonObject = Json.parseToJsonElement(line).jsonObject
    private fun JsonObject.f(key: String): Float = this[key]?.jsonPrimitive?.content?.toFloat() ?: Float.NaN

    /** What the firmware makes of a DRIVE frame: duty of the left and right wheel. */
    private fun duties(line: String, track: Float = 0.20f): Pair<Int, Int> {
        val v = doc(line).f("v"); val w = doc(line).f("w")
        return Math.round((v - w * track / 2) * 255) to Math.round((v + w * track / 2) * 255)
    }

    @Test
    fun driveMinPwm_liftsSlowAutonomousDrivingOnly() = runBlocking {
        suspend fun wire(v: Float, w: Float, source: String): String {
            assertTrue(sender.sendCommand(MotionCommand(linearVelocityMps = v, angularVelocityRadS = w, source = source), force = true))
            return mockTransport.sentRawLines.last()
        }
        assertEquals("off: as asked", 31 to 31, duties(wire(0.12f, 0f, "NAV")))
        sender.driveMinPwm = 75
        val straight = duties(wire(0.12f, 0f, "NAV"))
        assertEquals(straight.first, straight.second)
        assertTrue("starts, but stays slow: $straight", straight.first in 76..100)
        val arc = duties(wire(0.12f, 0.6f, "NAV"))
        assertTrue("still turns left: $arc", arc.first in 75 until arc.second)
        assertTrue("faster stays faster", duties(wire(0.35f, 0f, "NAV")).first > straight.first)
        // The app goes on reasoning with what it asked for, not with the duty that takes.
        assertEquals(0.35f, sender.lastSentMotion!!.linearMps, 0f)

        assertEquals("manual Slow keeps its duty 64", 64, duties(wire(0.25f, 0f, "OPERATOR_MANUAL")).first)
        val turn = doc(wire(0f, 0.6f, "LOOK_AROUND"))
        assertEquals("turning on the spot has its own minimum", 0.6f, turn.f("w"), 1e-4f)
        assertEquals(0f, turn.f("v"), 0f)
        for (v in listOf(0.05f, 0.35f, 1f)) for (w in listOf(-2f, -1.2f, 1.2f, 2f)) {
            val d = doc(wire(v, w, "NAV"))
            assertTrue("in range and never backwards: $d", d.f("v") in 0f..1f && d.f("w") in -2f..2f)
        }
        // Recorded: told this for 2.5 s, both wheels got less than BO motors need to start, and the drive was given up.
        for (min in listOf(60, 75, 90)) for (w in listOf(-1.08f, 1.08f)) {
            sender.driveMinPwm = min
            val (left, right) = duties(wire(0.08f, w, "NAV"))
            assertTrue("$min: the outer wheel starts: $left $right", (if (w < 0) left else right) >= min + 20)
            assertTrue("turns to the side asked", (left - right) * w < 0)
        }
    }

    // ------------------------------------------------------------------ codec

    @Test
    fun encodeDrive_producesFirmwareCompatibleFixedPointJson() {
        val line = BridgeCodec.encodeDrive(0.25f, -0.4f, ttlMs = 500, seq = 7L, timestampMs = 1000L)
        assertEquals(
            """{"command":"DRIVE","type":"DRIVE","v":0.2500,"w":-0.4000,"ttl_ms":500,"seq":7,"timestamp_ms":1000}""",
            line,
        )
        // Valid JSON for the app side too
        val d = doc(line)
        assertEquals("DRIVE", d["command"]?.jsonPrimitive?.content)
        assertEquals(0.25f, d.f("v"), 1e-6f)
        assertEquals(-0.4f, d.f("w"), 1e-6f)
    }

    @Test
    fun encodeDrive_neverUsesExponentNotation_andNoNegativeZero() {
        // Kotlin would print 4.0E-4 / 4.0E-5; a naive firmware parser would read "4.0".
        val tiny = BridgeCodec.encodeDrive(0.2f, 0.0004f)
        // Look for exponent notation in the numbers only ("DRIVE" itself contains an E).
        assertFalse(tiny, Regex("[0-9][eE][-+]?[0-9]").containsMatchIn(tiny))
        assertEquals(0.0004f, doc(tiny).f("w"), 1e-6f)

        val tinier = BridgeCodec.encodeDrive(-0.00001f, 0.00004f)
        assertTrue(tinier, tinier.contains("\"v\":0.0000") && tinier.contains("\"w\":0.0000"))
        assertFalse(tinier, tinier.contains("-0.0000"))
    }

    @Test
    fun encodeDrive_clampsTtlToFirmwareRange() {
        assertEquals(100, doc(BridgeCodec.encodeDrive(0.1f, 0f, ttlMs = 5)).f("ttl_ms").toInt())
        assertEquals(1000, doc(BridgeCodec.encodeDrive(0.1f, 0f, ttlMs = 60_000)).f("ttl_ms").toInt())
    }

    @Test
    fun encodeConfig_producesFirmwareCompatibleJson() {
        val line = BridgeCodec.encodeConfig(0.2f, 100, seq = 3L, timestampMs = 42L)
        assertEquals(
            """{"command":"CONFIG","type":"CONFIG","track_width":0.2000,"pivot_min_pwm":100,"seq":3,"timestamp_ms":42}""",
            line,
        )
    }

    @Test
    fun legacyEncodeCommand_isUnchanged() {
        assertEquals(
            """{"command":"STOP","type":"STOP","value":0.0,"seq":1,"timestamp_ms":5}""",
            BridgeCodec.encodeCommand("STOP", 0.0f, 1L, 5L),
        )
        assertEquals(
            """{"command":"EMERGENCY_STOP","type":"EMERGENCY_STOP","value":1.0}""",
            BridgeCodec.encodeCommand("EMERGENCY_STOP", 1.0f),
        )
        assertEquals(
            """{"command":"MOVE_FORWARD","type":"MOVE_FORWARD","value":0.15,"seq":2,"timestamp_ms":5}""",
            BridgeCodec.encodeCommand("MOVE_FORWARD", 0.15f, 2L, 5L),
        )
    }

    // ------------------------------------------------------------------ telemetry

    @Test
    fun telemetry_parsesOptionalProtocol11Fields() {
        val line = """{"uptime_ms":10450,"estop":false,"estop_latched":true,"seq":812,"pwm_l":64,"pwm_r":-100,"imu_pitch":0.5,"imu_roll":-0.2,"imu_ax":0.01,"imu_ay":0.02,"imu_az":1.00}"""
        val parsed = BridgeCodec.parse(line, now = 1L)
        assertTrue(parsed is BridgeParse.Ok)
        val t = (parsed as BridgeParse.Ok).telemetry
        assertEquals(false, t.estop) // physical E-stop bit stays separate from the latch
        assertEquals(true, t.estopLatched)
        assertEquals(812L, t.lastAppliedSeq)
        assertEquals(64, t.pwmLeft)
        assertEquals(-100, t.pwmRight)
    }

    @Test
    fun telemetry_legacyLineWithoutNewFieldsStillParses() {
        val line = """{"uptime_ms":10450,"estop":false,"imu_pitch":0.5,"imu_roll":-0.2,"imu_ax":0.01,"imu_ay":0.02,"imu_az":1.00}"""
        val parsed = BridgeCodec.parse(line, now = 1L)
        assertTrue(parsed is BridgeParse.Ok)
        val t = (parsed as BridgeParse.Ok).telemetry
        assertEquals(10450L, t.uptimeMs)
        assertNull(t.estopLatched)
        assertNull(t.lastAppliedSeq)
        assertNull(t.pwmLeft)
        assertNull(t.pwmRight)
    }

    // ------------------------------------------------------------------ sender

    @Test
    fun arcCommand_goesOutAsOneDriveCarryingBothVAndW() = runBlocking {
        assertTrue(sender.sendCommand(MotionCommand(linearVelocityMps = 0.2f, angularVelocityRadS = 0.5f), nowMs = 1_000L))
        assertEquals("Arc must be ONE frame (no SET_SPEED + TURN_* split)", 1, mockTransport.sentRawLines.size)
        val d = doc(mockTransport.sentRawLines[0])
        assertEquals("DRIVE", d["command"]?.jsonPrimitive?.content)
        assertEquals(0.2f, d.f("v"), 1e-4f)
        assertEquals(0.5f, d.f("w"), 1e-4f)
        assertNotNull(d["ttl_ms"])
        assertNotNull(d["seq"])
    }

    @Test
    fun pivotCommand_keepsRequestedAngularRate() = runBlocking {
        // Previously TURN_LEFT dropped the value (firmware pivoted at a fixed 0.8 rad/s).
        assertTrue(sender.sendCommand(MotionCommand(angularVelocityRadS = 0.35f, source = "OPERATOR_MANUAL"), nowMs = 1_000L))
        val d = doc(mockTransport.sentRawLines.single())
        assertEquals("DRIVE", d["command"]?.jsonPrimitive?.content)
        assertEquals(0.0f, d.f("v"), 0.0f)
        assertEquals(0.35f, d.f("w"), 1e-4f)
    }

    @Test
    fun nonZeroMotion_isRefreshedAtLeastEvery200ms_evenIfIdentical() = runBlocking {
        val cmd = MotionCommand(linearVelocityMps = 0.2f, angularVelocityRadS = 0.1f)
        val t0 = 10_000L
        val sendTimes = mutableListOf<Long>()
        // 10 Hz navigation tick for 3 s with an identical command
        for (k in 0..30) {
            val now = t0 + k * 100L
            val before = mockTransport.sentRawLines.size
            assertTrue(sender.sendCommand(cmd, nowMs = now))
            if (mockTransport.sentRawLines.size > before) sendTimes += now
        }
        assertTrue(mockTransport.sentRawLines.all { it.contains("\"DRIVE\"") })
        val maxGap = sendTimes.zipWithNext { a, b -> b - a }.maxOrNull() ?: 0L
        assertTrue("Identical DRIVE must be re-sent within 200 ms (max gap $maxGap ms)", maxGap <= 200L)
        // and well inside the 500 ms firmware ttl carried in each frame
        assertTrue(maxGap < doc(mockTransport.sentRawLines.last()).f("ttl_ms").toLong())
    }

    @Test
    fun identicalStop_staysRateLimitedToHeartbeatInterval() = runBlocking {
        val t0 = 1_000L
        assertTrue(sender.sendCommand(MotionCommand.STOP, nowMs = t0))
        assertTrue(sender.sendCommand(MotionCommand.STOP, nowMs = t0 + 100L))
        assertTrue(sender.sendCommand(MotionCommand.STOP, nowMs = t0 + 500L))
        assertTrue(sender.sendCommand(MotionCommand.STOP, nowMs = t0 + 900L))
        assertEquals("Identical STOP within 1 s must be suppressed", 1, mockTransport.sentRawLines.size)
        assertTrue(sender.sendCommand(MotionCommand.STOP, nowMs = t0 + 1_000L))
        assertEquals(2, mockTransport.sentRawLines.size)
        assertTrue(mockTransport.sentRawLines.all { doc(it)["command"]?.jsonPrimitive?.content == "STOP" })
    }

    @Test
    fun invalidCommand_isRejectedWithStopFailsafe() = runBlocking {
        assertFalse(sender.sendCommand(MotionCommand(linearVelocityMps = 0.2f, angularVelocityRadS = Float.NaN), nowMs = 5L))
        assertFalse(sender.sendCommand(MotionCommand(angularVelocityRadS = 3.0f), nowMs = 6L, force = true))
        assertEquals(2, mockTransport.sentRawLines.size)
        assertTrue(mockTransport.sentRawLines.all { doc(it)["command"]?.jsonPrimitive?.content == "STOP" })
        assertFalse(mockTransport.sentRawLines.any { it.contains("DRIVE") })
        // The failsafe STOP really went out -> recorded as the last commanded motion
        val last = sender.lastSentMotion
        assertNotNull(last)
        assertTrue(last!!.isStopCommand)
        assertEquals(6L, last.sentAtMs)
    }

    @Test
    fun lastSentMotion_updatedOnlyOnSuccessfulWrite() = runBlocking {
        val flaky = FlakyTransport()
        flaky.open()
        val s = RoverCommandSender(flaky)
        assertNull(s.lastSentMotion)

        flaky.failWrites = true
        assertFalse(s.sendCommand(MotionCommand(linearVelocityMps = 0.3f), nowMs = 100L))
        assertNull("Failed write must not be recorded as commanded motion", s.lastSentMotion)

        flaky.failWrites = false
        assertTrue(s.sendCommand(MotionCommand(linearVelocityMps = 0.3f, angularVelocityRadS = -0.2f), nowMs = 200L))
        var last = s.lastSentMotion!!
        assertEquals(0.3f, last.linearMps, 0f)
        assertEquals(-0.2f, last.angularRadS, 0f)
        assertFalse(last.emergencyStop)
        assertEquals(200L, last.sentAtMs)

        // Rate-limited identical skip (not written) keeps the original send time
        assertTrue(s.sendCommand(MotionCommand(linearVelocityMps = 0.3f, angularVelocityRadS = -0.2f), nowMs = 250L))
        assertEquals(200L, s.lastSentMotion!!.sentAtMs)

        // A failed STOP leaves the last successful DRIVE in place (truthful: STOP never left)
        flaky.failWrites = true
        assertFalse(s.sendCommand(MotionCommand.STOP, nowMs = 300L))
        assertEquals(0.3f, s.lastSentMotion!!.linearMps, 0f)

        flaky.failWrites = false
        assertTrue(s.sendCommand(MotionCommand.EMERGENCY_STOP, nowMs = 400L))
        last = s.lastSentMotion!!
        assertTrue(last.emergencyStop)
        assertTrue(last.isStopCommand)
        assertEquals(400L, last.sentAtMs)

        assertTrue(s.sendClearEstop(nowMs = 500L))
        assertTrue(s.lastSentMotion!!.isStopCommand)
        assertFalse(s.lastSentMotion!!.emergencyStop)

        s.reset()
        assertNull("Link reset -> commanded motion unknown", s.lastSentMotion)
    }

    @Test
    fun heartbeat_doesNotChangeLastSentMotion() = runBlocking {
        assertTrue(sender.sendCommand(MotionCommand.STOP, nowMs = 1_000L))
        val before = sender.lastSentMotion
        assertTrue(sender.maybeSendHeartbeat(nowMs = 2_500L))
        assertEquals(before, sender.lastSentMotion)
    }

    @Test
    fun sendConfig_transmitsConfigFrame_andRejectsOutOfRange() = runBlocking {
        assertTrue(sender.sendConfig(trackWidthM = 0.20f, pivotMinPwm = 100, nowMs = 7L))
        val d = doc(mockTransport.sentRawLines.single())
        assertEquals("CONFIG", d["command"]?.jsonPrimitive?.content)
        assertEquals(0.20f, d.f("track_width"), 1e-4f)
        assertEquals(100, d.f("pivot_min_pwm").toInt())
        assertNull("CONFIG is not motion", sender.lastSentMotion)

        mockTransport.sentRawLines.clear()
        assertFalse(sender.sendConfig(trackWidthM = 0.05f, pivotMinPwm = 100))
        assertFalse(sender.sendConfig(trackWidthM = 0.20f, pivotMinPwm = 300))
        assertFalse(sender.sendConfig(trackWidthM = Float.NaN, pivotMinPwm = 100))
        assertTrue(mockTransport.sentRawLines.isEmpty())
    }

    @Test
    fun manualSpeeds_driveVMapsToVerifiedPwm_withFirmwareFormula() = runBlocking {
        // Firmware applyMotion(v, 0): PWM = roundf(|v| / MAX_LINEAR_VELOCITY(1.0) * 255)
        for (setting in ManualSpeedSetting.values()) {
            mockTransport.sentRawLines.clear()
            assertTrue(
                sender.sendCommand(
                    MotionCommand(linearVelocityMps = setting.linearVelocityMps, source = "OPERATOR_MANUAL"),
                    nowMs = 1_000L,
                    force = true,
                ),
            )
            val v = doc(mockTransport.sentRawLines.single()).f("v")
            val firmwarePwm = Math.round(v / 1.0f * 255f)
            assertEquals("${setting.label} must still give PWM ${setting.targetPwm}", setting.targetPwm, firmwarePwm)
        }
    }

    @Test
    fun automaticTurnOnTheSpot_livesShortly_manualTurnAndDrivingAreUnchanged() = runBlocking {
        fun ttl() = doc(mockTransport.sentRawLines.last()).f("ttl_ms").toInt()
        val turn = MotionCommand(linearVelocityMps = 0f, angularVelocityRadS = 0.6f, source = "LOOK_AROUND")
        sender.sendCommand(turn, nowMs = 1_000L)
        assertEquals(150, ttl())
        val sent = mockTransport.sentRawLines.size
        sender.sendCommand(turn, nowMs = 1_100L)
        assertEquals("refreshed on every tick", sent + 1, mockTransport.sentRawLines.size)
        sender.sendCommand(turn.copy(source = "OPERATOR_MANUAL"), nowMs = 2_000L, force = true)
        assertEquals(500, ttl())
        sender.sendCommand(turn.copy(linearVelocityMps = 0.12f), nowMs = 3_000L)
        assertEquals(500, ttl())
    }
}
