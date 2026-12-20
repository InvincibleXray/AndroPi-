package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.model.CameraFrame
import java.nio.ByteBuffer
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class EgoFlowTest {

    private val w = 640
    private val h = 480
    private val f = 474f
    private fun yawFlow(yawDeg: Float) = YawFlow(Math.toRadians(yawDeg.toDouble()).toFloat(), f, w / 2f, h / 2f)

    /** Picture motion of points at many distances while driving [forwardM] and turning left [yawDeg]. */
    private fun scene(forwardM: Float, yawDeg: Float): List<FlowVector> {
        val yaw = yawFlow(yawDeg)
        return (0 until 40).map { i ->
            val x = 60f + (i % 8) * 72f
            val y = 60f + (i / 8) * 85f
            val distance = 0.6f + (i % 5) * 0.9f
            val k = forwardM / distance
            FlowVector(x, y, x + (x - w / 2f) * k + yaw.dx(x), y + (y - h / 2f) * k + yaw.dy(x, y), confidence = 0.9f)
        }
    }

    @Test
    fun keepsNearAndFarPoints_whileDrivingAndTurning() {
        val res = EgoFlowFilter.filter(scene(0.02f, 3f), yawFlow(3f), w / 2f, h / 2f)
        assertTrue("kept ${res.inliers.size} of 40", res.inliers.size >= 38)
    }

    @Test
    fun dropsPointsThatMoveOnTheirOwn() {
        val moving = (0 until 8).map { FlowVector(100f + it * 50f, 300f, 100f + it * 50f, 280f, confidence = 0.9f) }
        val res = EgoFlowFilter.filter(scene(0.02f, 0f) + moving, yawFlow(0f), w / 2f, h / 2f)
        assertTrue("dropped ${res.outliersCount}", res.outliersCount >= 7)
    }

    /** Smooth pattern with detail at several sizes, moved by ([dx], [dy]). */
    private fun picture(dx: Float, dy: Float): CameraFrame {
        val buffer = ByteBuffer.allocateDirect(w * h)
        for (y in 0 until h) for (x in 0 until w) {
            val u = x - dx
            val v = y - dy
            val value = 128 + 40 * sin(u / 17f) * cos(v / 13f) + 30 * sin((u + v) / 29f) + 20 * cos((u - 2 * v) / 41f)
            buffer.put(value.toInt().coerceIn(0, 255).toByte())
        }
        buffer.flip()
        return CameraFrame(sequenceNumber = 1, timestampNs = 1, width = w, height = h, yBuffer = buffer)
    }

    @Test
    fun coarseSearchFindsLargeMoves() {
        val a = SmallImage.of(picture(0f, 0f))!!
        val b = SmallImage.of(picture(14f, 6f))!!
        val errors = (0 until 20).map { i ->
            val d = SmallImage.coarse(a, b, 120f + (i % 5) * 90f, 120f + (i / 5) * 70f, 0f, 0f)
            hypot(d[0] - 14f, d[1] - 6f)
        }.sorted()
        assertEquals("typical error in px", 0f, errors[10], 2f)
    }

    private fun agreement(vectors: List<FlowVector>, gyroTurnDeg: Float): VisualImuConsistency {
        val res = EgoFlowFilter.filter(vectors, yawFlow(gyroTurnDeg), w / 2f, h / 2f)
        val rate = Math.toRadians(gyroTurnDeg / 0.06).toFloat()
        val imu = ImuReading(isAvailable = true, gyroZ = rate, yawRateDps = gyroTurnDeg / 0.06f)
        return VisualImuConsistencyChecker().check(res.inliers, res.consensusDx, res.consensusDy, imu, rigidFit = res.inlierRatio).state
    }

    @Test
    fun passingANearThing_isNoConflictWithTheGyro_butAWrongTurnIsNotTrusted() {
        val nearOnTheRight = (0 until 12).map { i -> // sideways flow, driving straight on
            val x = 420f + (i % 4) * 50f; val y = 150f + (i / 4) * 90f
            FlowVector(x, y, x + (x - w / 2f) * 0.04f, y + (y - h / 2f) * 0.04f, confidence = 0.9f)
        }
        assertTrue(agreement(nearOnTheRight, 0f) != VisualImuConsistency.CONFLICTING)
        // Hardly a point fits then, so the scene is not trusted.
        val distrust = setOf(VisualImuConsistency.CONFLICTING, VisualImuConsistency.INSUFFICIENT_DATA)
        for ((seenDeg, gyroDeg) in listOf(1.5f to 0f, 0.5f to 0f, -1.5f to 1.5f)) {
            val state = agreement(scene(0.01f, seenDeg), gyroDeg)
            assertTrue("seen $seenDeg, gyro $gyroDeg: $state", state in distrust)
        }
    }
}
