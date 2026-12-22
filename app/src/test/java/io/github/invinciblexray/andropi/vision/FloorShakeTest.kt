package io.github.invinciblexray.andropi.vision

import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class FloorShakeTest {
    private val f = 600f
    private val cx = 320f
    private val cy = 240f
    private val heightM = 0.2f
    private val gyro = TurnFlow(0f, f, cx, cy)

    /** Exact picture motion of a point at [x], [y] that is [depthM] away along the line of sight. */
    private fun seen(x: Float, y: Float, depthM: Double, forward: Double, up: Double, pitch: Double, roll: Double, tilt: Double): FlowVector {
        val u = (x - cx) / f.toDouble(); val v = (y - cy) / f.toDouble()
        val px = u * depthM
        val py = v * depthM + forward * sin(tilt) + up * cos(tilt)
        val pz = depthM - forward * cos(tilt) + up * sin(tilt)
        // The camera then looks further down and leans to the right.
        val y1 = py * cos(pitch) - pz * sin(pitch); val z1 = py * sin(pitch) + pz * cos(pitch)
        val x2 = px * cos(roll) + y1 * sin(roll); val y2 = -px * sin(roll) + y1 * cos(roll)
        return FlowVector(x, y, (cx + f * x2 / z1).toFloat(), (cy + f * y2 / z1).toFloat(), confidence = 0.9f)
    }

    private fun floor(forward: Double, up: Double, pitch: Double, roll: Double, tilt: Double = 0.0): List<FlowVector> =
        (0 until 48).map { i ->
            val x = 40f + (i % 8) * 80f; val y = 300f + (i / 8) * 30f
            val down = (y - cy) / f * cos(tilt) + sin(tilt)
            seen(x, y, heightM / down, forward, up, pitch, roll, tilt)
        }

    @Test
    fun upAndDown_pitchAndRoll_areToldApartFromDriving() {
        for (tilt in listOf(0.0, 0.2)) {
            val s = FloorShake.fit(floor(0.015, 0.002, 0.004, -0.005, tilt), gyro, tilt.toFloat(), heightM, f)!!
            assertEquals(0.002f, s.upM, 0.0005f)
            assertEquals(0.004f, s.pitchRad, 0.001f)
            assertEquals(-0.005f, s.rollRad, 0.001f)
        }
    }

    @Test
    fun aWrongTilt_isFoundBesideTheRocking() {
        for (error in listOf(-0.035, 0.035)) {
            // Rocking up and down in turn, as over many pictures.
            val pairs = listOf(1, -1).map { FloorShake.fit(floor(0.015, 0.001 * it, 0.002 * it, 0.0, tilt = 0.1 + error), gyro, 0.1f, heightM, f)!! }
            for (s in pairs) assertTrue("gain ${s.tiltGain}", s.tiltGain in 0.05f..1f)
            val found = pairs.sumOf { it.forwardM * it.tiltStepM.toDouble() } / pairs.sumOf { it.forwardM * it.forwardM * it.tiltGain.toDouble() }
            assertEquals(error, found, 0.012)
        }
    }

    @Test
    fun aWrongYawOfTheGyro_isNotTakenForRoll() {
        val wrong = TurnFlow(0.003f, f, cx, cy)
        val s = FloorShake.fit(floor(0.015, 0.0, 0.0, 0.0), wrong, 0f, heightM, f)!!
        assertEquals(-0.003f, s.yawRad, 0.001f)
        assertEquals(0f, s.rollRad, 0.0012f)
    }

    @Test
    fun levelledFloor_movesAsIfOnlyDriving() {
        val s = FloorShake.fit(floor(0.015, 0.002, 0.0, 0.0), gyro, 0f, heightM, f)!!
        val shaken = floor(0.015, 0.002, 0.0, 0.0).map(s::level)
        val calm = floor(0.015, 0.0, 0.0, 0.0)
        for ((a, b) in shaken.zip(calm)) {
            assertEquals(b.dx, a.dx, 0.8f)
            assertEquals(b.dy, a.dy, 0.8f)
        }
    }

    @Test
    fun calmFloor_givesNoShake() {
        val s = FloorShake.fit(floor(0.015, 0.0, 0.0, 0.0), gyro, 0f, heightM, f)!!
        assertTrue("up ${s.upM}", abs(s.upM) < 0.0004f)
        assertTrue("pitch ${s.pitchRad}", abs(s.pitchRad) < 0.0007f)
        assertEquals("away from the horizon", cy, s.foe()!!.second, 15f)
    }

    @Test
    fun aBoxOnTheFloor_isNotTakenForShaking() {
        // A quarter of the points stand 0.3 m away instead of lying on the floor behind.
        val points = floor(0.015, 0.001, 0.0, 0.0).mapIndexed { i, v ->
            if (i % 8 in 3..4 && i < 40) seen(v.prevX, v.prevY, 0.3, 0.015, 0.001, 0.0, 0.0, 0.0) else v
        }
        val s = FloorShake.fit(points, gyro, 0f, heightM, f)
        assertNotNull(s)
        assertEquals(0.001f, s!!.upM, 0.0007f)
        assertEquals(0f, s.pitchRad, 0.0015f)
    }

    @Test
    fun fewPoints_orAWall_giveNoAnswer() {
        assertNull(FloorShake.fit(floor(0.015, 0.0, 0.0, 0.0).take(8), gyro, 0f, heightM, f))
        assertNull(FloorShake.fit(floor(0.015, 0.02, 0.0, 0.0), gyro, 0f, heightM, f))
    }
}
