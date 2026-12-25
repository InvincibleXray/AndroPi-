package io.github.invinciblexray.andropi.nav.transport

import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.esp32.transport.MockTransport
import kotlin.math.abs
import kotlin.math.sign
import kotlinx.coroutines.runBlocking
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class CurveKeeperTest {
    /** Duties of both wheels, as the firmware gives them. */
    private fun duties(line: String): Pair<Float, Float> {
        fun number(key: String) = Regex("\"$key\":(-?[0-9.]+)").find(line)!!.groupValues[1].toFloat()
        fun duty(wheel: Float) = if (abs(wheel) * 255 < 0.5f) 0f else sign(wheel) * (abs(wheel) * 255).coerceIn(45f, 255f)
        return duty(number("v") - number("w") * 0.1f) to duty(number("v") + number("w") * 0.1f)
    }

    /** Drives [ticks] commands through the sender with motors that make [speed] of a duty, and returns the headings. */
    private fun drive(v: Float, w: Float, min: Int, ticks: Int = 30, leftGain: Float = 1f, speed: (Float) -> Float): List<Float> = runBlocking {
        val transport = MockTransport().also { it.open() }
        val sender = RoverCommandSender(transport).apply { driveMinPwm = min }
        val headings = arrayListOf(0f, 0f)
        var turning = 0f
        for (i in 0 until ticks) {
            // The heading is one command late, and the motors take a while.
            sender.sendCommand(MotionCommand(linearVelocityMps = v, angularVelocityRadS = w, source = "NAV"), nowMs = 1_000L + i * 100L, headingDeg = headings[headings.size - 2])
            val (left, right) = duties(transport.sentRawLines.last())
            assertTrue("forward stays forward: $left $right", left * v > 0 && right * v > 0)
            turning += ((sign(right) * speed(abs(right)) - sign(left) * speed(abs(left)) * leftGain) / 0.2f - turning) * 0.6f
            headings += headings.last() + Math.toDegrees(turning * 0.1).toFloat()
        }
        headings
    }

    private val plain = { duty: Float -> duty / 255f }
    private val gearMotor = { duty: Float -> if (duty < 50) 0f else 0.61f * (duty - 35) / 220 }

    @Test
    fun turnsAsFarAsAsked_withBothKindsOfMotors_aheadAndBack_toBothSides() {
        for (v in listOf(0.12f, -0.12f)) for (w in listOf(-0.35f, -0.15f, 0.15f, 0.35f)) {
            val asked = Math.toDegrees(w * 3.0).toFloat()
            assertEquals("plain $v $w", asked, drive(v, w, 45, speed = plain).last(), 6f)
            assertEquals("gear motors $v $w", asked, drive(v, w, 75, speed = gearMotor).last(), 8f)
        }
    }

    @Test
    fun keepsStraight_withOneWheelFaster_andDoesNotWeave() {
        val headings = drive(0.12f, 0f, 75, ticks = 80, leftGain = 1.1f, speed = gearMotor)
        assertTrue("$headings", headings.all { abs(it) < 7f })
        val last = headings.takeLast(20)
        assertTrue("weaves: $last", last.max() - last.min() < 1f)
    }

    @Test
    fun withoutHeading_afterAPause_theOtherWay_andAfterAJump_nothingIsMadeUpFor() {
        val k = CurveKeeper()
        fun difference(w: Float, heading: Float?, atMs: Long) = k.wheels(0.2f, w, heading, atMs, 0.2f, 0.18f).let { (l, r) -> r - l }
        val asked = 0.06f
        for (i in 0..5) difference(0.3f, 0f, i * 100L)
        assertTrue("is behind", difference(0.3f, 0f, 600L) > asked + 0.02f)
        assertEquals("the other side", -asked, difference(-0.3f, 0f, 700L), 1e-4f)
        difference(-0.3f, 0f, 800L)
        assertEquals("nobody knows", -asked, difference(-0.3f, null, 900L), 1e-4f)
        difference(-0.3f, 0f, 1_000L); difference(-0.3f, 0f, 1_100L)
        assertEquals("a pause", -asked, difference(-0.3f, 0f, 2_000L), 1e-4f)
        difference(-0.3f, 0f, 2_100L)
        assertEquals("the pose was moved", -asked, difference(-0.3f, 90f, 2_200L), 1e-4f)
        difference(-0.3f, 90f, 2_300L)
        assertEquals("straight on", 0f, difference(0f, 90f, 2_400L), 1e-4f)
    }

    @Test
    fun straightAhead_andSharpCurves_areSentAsBefore() = runBlocking {
        val transport = MockTransport().also { it.open() }
        val sender = RoverCommandSender(transport)
        sender.sendCommand(MotionCommand(linearVelocityMps = 0.12f, source = "NAV"), nowMs = 1_000L, headingDeg = 0f)
        assertTrue(transport.sentRawLines.last(), "\"v\":0.1200,\"w\":0.0000" in transport.sentRawLines.last())
        sender.sendCommand(MotionCommand(linearVelocityMps = 0.12f, angularVelocityRadS = 1.2f, source = "NAV"), nowMs = 1_100L, headingDeg = 0f)
        assertTrue(transport.sentRawLines.last(), "\"v\":0.1200,\"w\":1.2000" in transport.sentRawLines.last())
    }
}
