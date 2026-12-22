package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.nio.ByteBuffer
import kotlin.math.floor

/** A phone mounted the other way round must see the same scene, with the floor at the bottom. */
class TurnedPhoneTest {
    private val w = 320
    private val h = 240

    /** Looks along an empty floor with a pattern of 8 cm tiles, after driving [aheadM]. */
    private fun floorPicture(aheadM: Float): ByteArray {
        val out = ByteArray(w * h) { 90 }
        val f = 300f
        for (y in h / 2 + 8 until h) for (x in 0 until w) {
            val z = 0.20f * f / (y - h / 2f)
            val side = (x - w / 2f) / f * z
            val a = floor((z + aheadM) / 0.08f).toInt()
            val b = floor(side / 0.08f).toInt()
            out[y * w + x] = (40 + Math.floorMod(a * 7919 + b * 104729 + a * b * 31, 170)).toByte()
        }
        return out
    }

    private fun drive(rotation: Int, steps: Int = 6): List<GeometricVisionResult> {
        val results = ArrayList<GeometricVisionResult>()
        val pipeline = GeometricVisionPipeline()
        pipeline.cameraGeometryProvider = { CameraGeometry(heightM = 0.20f, mountPitchDeg = 0f, hfovDeg = 56.1f, vfovDeg = 43.6f, isCalibrated = true) }
        pipeline.gyroTurnProvider = { _, _ -> CameraTurn(0.0) }
        pipeline.onGeometricResult = { results.add(it) }
        for (i in 0 until steps) {
            val picture = floorPicture(i * 0.02f)
            if (rotation == 180) picture.reverse()
            pipeline.processFrame(
                CameraFrame(i + 1L, (i + 1) * 100_000_000L, w, h, rotationDegrees = rotation, yBuffer = ByteBuffer.wrap(picture)),
            )
        }
        return results
    }

    @Test
    fun aPhoneMountedTheOtherWayRound_seesTheSameAsBefore() {
        val normal = drive(rotation = 0)
        val turned = drive(rotation = 180)
        assertTrue("the scene must give something to track", normal.last().inlierCount >= 12)
        assertEquals(normal.size, turned.size)
        for ((a, b) in normal.zip(turned)) {
            assertEquals(a.inlierCount, b.inlierCount)
            assertEquals(a.foeX, b.foeX, 1e-3f)
            assertEquals(a.foeY, b.foeY, 1e-3f)
            assertEquals(a.geometryTrust, b.geometryTrust)
            assertEquals(a.recommendedCorridor, b.recommendedCorridor)
        }
    }

    @Test
    fun anUprightPhone_isNeverTrusted_andSaysWhy() {
        for (rotation in listOf(90, 270)) {
            val results = drive(rotation)
            assertEquals("every picture is answered, so the reason stays on the screen", 6, results.size)
            for (r in results) {
                assertEquals(GeometryTrustLevel.UNTRUSTED, r.geometryTrust)
                assertEquals(RecommendedCorridor.NONE_AVAILABLE, r.recommendedCorridor)
                assertEquals("The phone is upright. Mount it sideways (landscape).", r.problem)
            }
        }
    }

    @Test
    fun turnedWhileRunning_startsAfresh_insteadOfFollowingPointsAcross() {
        val results = ArrayList<GeometricVisionResult>()
        val pipeline = GeometricVisionPipeline().apply { onGeometricResult = { results.add(it) } }
        fun show(i: Int, rotation: Int) = pipeline.processFrame(
            CameraFrame(i + 1L, (i + 1) * 100_000_000L, w, h, rotationDegrees = rotation, yBuffer = ByteBuffer.wrap(floorPicture(i * 0.02f).apply { if (rotation == 180) reverse() })),
        )
        for (i in 0..2) show(i, 0)
        assertTrue(results.last().trackedFeaturesCount > 0)
        show(3, 180)
        assertEquals(0, results.last().trackedFeaturesCount)
        show(4, 180)
        assertTrue(results.last().trackedFeaturesCount > 0)
    }

    @Test
    fun uprightPicture_isTurnedWithoutThePaddingOfTheCamera() {
        // 3 x 2 picture in rows of 4 bytes
        val raw = ByteBuffer.wrap(byteArrayOf(1, 2, 3, 99, 4, 5, 6, 99))
        val turned = CameraFrame(1L, 1L, 3, 2, rotationDegrees = 180, yBuffer = raw, yRowStride = 4).upright()!!
        assertEquals(listOf<Byte>(6, 5, 4, 3, 2, 1), turned.luma!!.toList())
        assertEquals(0, turned.rotationDegrees)
        assertEquals(null, CameraFrame(1L, 1L, 3, 2, rotationDegrees = 90, yBuffer = raw, yRowStride = 4).upright())
    }
}
