package io.github.invinciblexray.andropi.core

import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.localization.DistanceScaleLearner
import io.github.invinciblexray.andropi.localization.GyroLearner
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TiltLearner
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.nav.control.MotorStartLearner
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test
import kotlin.math.atan
import kotlin.math.tan

class SelfCalibrationTest {
    private val tilt = TiltLearner()
    private val distance = DistanceScaleLearner()
    private val gyro = GyroLearner()
    private val calibration = SelfCalibration(tilt, MotorStartLearner(45, 110), distance, gyro)

    private fun seeFloor(errorDeg: Double) = repeat(TiltLearner.MIN_PICTURES) {
        tilt.add(List(24) { i ->
            val z = 0.3 + 0.9 * i / 23
            fun a(at: Double) = atan(0.2 / at) - Math.toRadians(errorDeg)
            TiltLearner.FloorStep((a(z) + a(z - 0.015)) / 2, 0.2 / tan(a(z)) - 0.2 / tan(a(z - 0.015)))
        })
    }

    private fun pose(x: Float, yaw: Float = 0f) = LocalPose(xM = x, yawDeg = yaw, trackingState = TrackingQuality.TRACKING)

    /** Drives 1.2 m at a wall; every measured metre is [scale] metres in truth. */
    private fun approach(scale: Float) {
        for (i in 0..120) distance.add(pose(i * 0.01f / scale), 1.7f - i * 0.01f)
        distance.add(pose(0f), null)
    }

    @Test
    fun `a wrong tilt gets smaller with every drive and then stays`() {
        var learned = LearnedCorrections.NONE
        repeat(5) {
            seeFloor(3.0 - learned.tiltDeg)
            learned = calibration.onDriveEnd(learned) ?: learned
        }
        assertEquals(3.0f, learned.tiltDeg, 0.5f)
        seeFloor(3.0 - learned.tiltDeg)
        assertNull("nothing more to change", calibration.onDriveEnd(learned))
    }

    @Test
    fun `a rocking phone must show a larger error before anything changes`() {
        fun rock(errorDeg: Double) = repeat(100) { tilt.addRocking(0.015f, (0.015 * Math.toRadians(errorDeg) * 0.5).toFloat(), 0.5f) }
        rock(0.9)
        assertNull(calibration.onDriveEnd(LearnedCorrections.NONE))
        calibration.forgetDrive()
        rock(2.0)
        assertEquals(1.4f, calibration.onDriveEnd(LearnedCorrections.NONE)!!.tiltDeg, 0.1f)
    }

    @Test
    fun `distances are corrected only when the tilt is known to be right`() {
        approach(1.1f)
        assertEquals(1.1f, distance.scale!!, 0.02f)
        assertNull("tilt not known", calibration.onDriveEnd(LearnedCorrections.NONE))
        seeFloor(0.0)
        assertEquals(1.07f, calibration.onDriveEnd(LearnedCorrections.NONE)!!.distanceScale, 0.02f)
        assertNull("starts afresh with the new height", distance.scale)
    }

    @Test
    fun `turning, a jump of the range and no range teach nothing about distances`() {
        for (i in 0..120) distance.add(pose(i * 0.01f, yaw = i * 2f), 1.7f - i * 0.01f)
        assertNull(distance.scale)
        for (i in 0..120) distance.add(pose(i * 0.01f), if (i % 10 < 5) 1.7f - i * 0.01f else 0.4f)
        assertNull(distance.scale)
        for (i in 0..120) distance.add(pose(i * 0.01f), null)
        assertNull(distance.scale)
    }

    @Test
    fun `a gyro that turns too far is known after the drive and only stored again when it changes`() {
        fun rounds(from: Int) = repeat(12) { i ->
            val before = gyro.mark()
            repeat(40) { n -> gyro.turn(Math.toRadians(9.0) * 1.02, (from + i * 40L + n) * 100_000_000, (from + i * 40L + n + 1) * 100_000_000) }
            gyro.known(before, gyro.mark(), 0.0)
        }
        assertNull(calibration.onDriveEnd(LearnedCorrections.NONE))
        rounds(0)
        val learned = calibration.onDriveEnd(LearnedCorrections.NONE)!!
        val c = learned.gyro
        assertEquals("a round", 2 * Math.PI, c.trueTurn(2 * Math.PI * 1.02, 4.0), Math.toRadians(1.0))
        assertNull("the same again", calibration.onDriveEnd(learned))
        calibration.forgetDrive()
        assertNull(calibration.onDriveEnd(LearnedCorrections.NONE))
    }

    @Test
    fun `corrections stay small whatever is learned or was stored`() {
        var learned = LearnedCorrections.NONE
        repeat(20) { seeFloor(6.0); learned = calibration.onDriveEnd(learned) ?: learned }
        assertEquals(LearnedCorrections.MAX_TILT_DEG, learned.tiltDeg, 0f)
        val stored = LearnedCorrections(tiltDeg = Float.NaN, distanceScale = 9f, driveMinPwm = 255).bounded()
        assertEquals(LearnedCorrections(0f, LearnedCorrections.MAX_SCALE, NodeSettings.MAX_DRIVE_MIN_PWM), stored)
        val gyro = LearnedCorrections(gyroScale = 3f, gyroDegPerS = Float.NaN).bounded()
        assertEquals(LearnedCorrections(gyroScale = GyroLearner.MAX_SCALE.toFloat()), gyro)
    }

    @Test
    fun `nothing learned changes nothing`() {
        val g = CameraGeometry(0.2f, 5f, 68f, 52f, isCalibrated = true)
        assertEquals(g, LearnedCorrections.NONE.applyTo(g))
        val with = LearnedCorrections(tiltDeg = -1f, distanceScale = 1.1f).applyTo(g)
        assertEquals(0.22f, with.heightM, 1e-5f)
        assertEquals("what the operator measured stays as it is", 5f, with.mountPitchDeg, 0f)
        assertEquals(-1f, with.tiltTrimDeg, 0f)
        assertNotNull(NodeSettings().learned)
    }
}
