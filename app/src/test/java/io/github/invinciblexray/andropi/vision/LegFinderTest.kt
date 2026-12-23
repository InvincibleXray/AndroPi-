package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.nio.ByteBuffer
import java.util.Random
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.tan

class LegFinderTest {
    private val w = 640
    private val h = 480
    private val lensHeightM = 0.20f
    private val wallDistM = 4f

    private data class Box3D(
        val xM: Float,
        val yM: Float,
        val widthM: Float,
        val heightM: Float,
        val light: Int,
    )

    private fun picture(
        objects: List<Box3D> = emptyList(),
        pitchDeg: Float = 0f,
        aheadM: Float = 0f,
        wallLight: Int = 200,
        noiseAmp: Int = 3,
        seed: Long = 42L,
        rowStride: Int = w,
        pixelStride: Int = 1,
        floor: (Float, Float) -> Int = { x, y ->
            if ((Math.floor(x * 10.0).toInt() + Math.floor(y * 10.0).toInt()) and 1 == 0) 100 else 150
        },
        wall: (Float, Float) -> Int = { _, _ -> wallLight },
    ): Pair<CameraFrame, CameraGeometry> {
        val g = CameraGeometry(
            heightM = lensHeightM,
            mountPitchDeg = pitchDeg,
            hfovDeg = 68f,
            vfovDeg = 54f,
            isCalibrated = true,
            aheadM = aheadM,
        )
        val p = Math.toRadians(pitchDeg.toDouble()).toFloat()
        val cosP = cos(p)
        val sinP = sin(p)
        val fx = g.focalPxX(w)
        val fy = g.focalPxY(h)
        val rng = Random(seed)
        val nearestObjects = objects.sortedBy { it.xM }
        val data = ByteArray(rowStride * h)

        for (row in 0 until h) {
            val v = (row - h / 2f) / fy
            val ahead = cosP - v * sinP
            val down = sinP + v * cosP
            val floorM = if (down > 0f) lensHeightM / down * ahead else 99f
            for (col in 0 until w) {
                val u = (col - w / 2f) / fx
                var light = -1
                for (obj in nearestObjects) {
                    if (obj.xM <= 0f || ahead <= 0f) continue
                    val yAt = -u * obj.xM / ahead
                    val zAt = lensHeightM - obj.xM / ahead * down
                    if (abs(yAt - obj.yM) <= obj.widthM * 0.5f && zAt in 0f..obj.heightM) {
                        light = obj.light
                        break
                    }
                }
                if (light < 0) {
                    light = if (floorM < wallDistM) {
                        floor(floorM, -u * floorM / ahead)
                    } else {
                        val wallY = -u * wallDistM / ahead
                        val wallZ = lensHeightM - wallDistM / ahead * down
                        wall(wallY, wallZ)
                    }
                }
                val noisy = if (noiseAmp > 0) {
                    (light + rng.nextInt(noiseAmp * 2 + 1) - noiseAmp).coerceIn(0, 255)
                } else {
                    light.coerceIn(0, 255)
                }
                data[row * rowStride + col * pixelStride] = noisy.toByte()
            }
        }
        val buf = ByteBuffer.wrap(data)
        val frame = CameraFrame(
            sequenceNumber = 1,
            timestampNs = 1,
            width = w,
            height = h,
            yBuffer = buf,
            yRowStride = rowStride,
            yPixelStride = pixelStride,
        )
        return frame to g
    }

    private fun noiseOnly(base: Int = 128, noiseAmp: Int = 3, seed: Long = 7L): Pair<CameraFrame, CameraGeometry> {
        val g = CameraGeometry(
            heightM = lensHeightM,
            mountPitchDeg = 0f,
            hfovDeg = 68f,
            vfovDeg = 54f,
            isCalibrated = true,
            aheadM = 0f,
        )
        val rng = Random(seed)
        val buf = ByteBuffer.allocate(w * h)
        for (i in 0 until w * h) {
            val v = (base + rng.nextInt(noiseAmp * 2 + 1) - noiseAmp).coerceIn(0, 255)
            buf.put(v.toByte())
        }
        buf.flip()
        return CameraFrame(
            sequenceNumber = 1,
            timestampNs = 1,
            width = w,
            height = h,
            yBuffer = buf,
            yRowStride = w,
            yPixelStride = 1,
        ) to g
    }

    private fun findLegs(p: Pair<CameraFrame, CameraGeometry>, pitchDeg: Float = 0f, withinM: Float = 1.2f): List<Leg> =
        LegFinder.find(p.first, p.second, pitchDeg, withinM)

    @Test
    fun oneLeg_atSeveralDistances_isFoundAccurately() {
        for (d in listOf(0.4f, 0.6f, 0.8f, 1.0f)) {
            val found = findLegs(picture(listOf(Box3D(d, 0f, 0.04f, 0.5f, 60))))
            assertEquals("expected one leg at $d m", 1, found.size)
            val leg = found[0]
            assertEquals("xM at $d m", d, leg.foot.xM, 0.06f)
            assertEquals("yM at $d m", 0f, leg.foot.yM, 0.02f)
            assertEquals("widthM at $d m", 0.04f, leg.widthM, 0.01f)
        }
    }

    @Test
    fun darkAndLightLegs_areBothFound() {
        val dark = findLegs(picture(listOf(Box3D(0.7f, 0.1f, 0.04f, 0.5f, 50)), wallLight = 200))
        assertEquals(1, dark.size)
        assertEquals(0.7f, dark[0].foot.xM, 0.06f)
        assertEquals(0.1f, dark[0].foot.yM, 0.02f)

        val light = findLegs(picture(listOf(Box3D(0.7f, -0.1f, 0.04f, 0.5f, 235)), wallLight = 110))
        assertEquals(1, light.size)
        assertEquals(0.7f, light[0].foot.xM, 0.06f)
        assertEquals(-0.1f, light[0].foot.yM, 0.02f)
    }

    @Test
    fun fourLegsOfAChair_areAllFound() {
        val chair = listOf(
            Box3D(0.55f, 0.18f, 0.04f, 0.5f, 60),
            Box3D(0.55f, -0.18f, 0.04f, 0.5f, 60),
            Box3D(0.95f, 0.18f, 0.04f, 0.5f, 60),
            Box3D(0.95f, -0.18f, 0.04f, 0.5f, 60),
        )
        val found = findLegs(picture(chair))
        assertEquals("$found", 4, found.size)
        for (expected in chair) {
            val match = found.find {
                abs(it.foot.xM - expected.xM) <= 0.06f && abs(it.foot.yM - expected.yM) <= 0.02f
            }
            assertTrue("missing leg at (${expected.xM}, ${expected.yM}) in $found", match != null)
        }
    }

    @Test
    fun lookingDownTenDegrees_findsCenteredAndOffCenterLegs() {
        val legs = listOf(
            Box3D(0.5f, 0f, 0.04f, 0.5f, 60),
            Box3D(0.7f, 0.22f, 0.04f, 0.5f, 60),
            Box3D(0.9f, -0.25f, 0.04f, 0.5f, 60),
        )
        val found = findLegs(picture(legs, pitchDeg = 10f), pitchDeg = 10f)
        assertEquals(legs.size, found.size)
        for (expected in legs) {
            val match = found.find {
                abs(it.foot.xM - expected.xM) <= 0.06f && abs(it.foot.yM - expected.yM) <= 0.02f
            }
            assertTrue("missing pitched leg at (${expected.xM}, ${expected.yM}) in $found", match != null)
        }
    }

    @Test
    fun legCloserThanVisibleFloor_reportsLastRowAsFoot() {
        val seenFrom = lensHeightM / tan(Math.toRadians(27.0)).toFloat()
        val found = findLegs(picture(listOf(Box3D(0.25f, 0f, 0.04f, 0.5f, 60))))
        assertEquals(1, found.size)
        assertEquals(h - 1, found[0].footRow)
        assertEquals(seenFrom, found[0].foot.xM, 0.02f)
        assertEquals(0f, found[0].foot.yM, 0.02f)
    }

    @Test
    fun aheadMOffset_andWithinMLimit_matchWallFoot() {
        val aheadM = 0.11f
        val p = picture(listOf(Box3D(0.6f, 0f, 0.04f, 0.5f, 60)), aheadM = aheadM)
        val found = findLegs(p, withinM = 1.2f)
        assertEquals(1, found.size)
        assertEquals(0.6f + aheadM, found[0].foot.xM, 0.06f)
        assertTrue(findLegs(p, withinM = 0.65f).isEmpty())
    }

    @Test
    fun stridesAndBufferPosition_areRespected() {
        val p = picture(
            objects = listOf(Box3D(0.7f, 0.05f, 0.04f, 0.5f, 60)),
            rowStride = w * 2 + 37,
            pixelStride = 2,
        )
        val buf = p.first.yBuffer!!
        buf.position(19)
        val found = findLegs(p)
        assertEquals(19, buf.position())
        assertEquals(1, found.size)
        assertEquals(0.7f, found[0].foot.xM, 0.06f)
        assertEquals(0.05f, found[0].foot.yM, 0.02f)
    }

    @Test
    fun legClippedAtImageEdge_isIgnored() {
        // At 0.6 m with 68 deg hfov, the right edge of the frame is at y = -0.6 * tan(34 deg) = -0.405 m.
        val rightEdge = picture(listOf(Box3D(0.6f, -0.405f, 0.04f, 0.5f, 60)))
        assertTrue(findLegs(rightEdge).isEmpty())
        val leftEdge = picture(listOf(Box3D(0.6f, 0.405f, 0.04f, 0.5f, 60)))
        assertTrue(findLegs(leftEdge).isEmpty())
    }

    @Test
    fun tiledFloorOnly_findsNothing() {
        assertTrue(findLegs(picture()).isEmpty())
    }

    @Test
    fun verticalStripeOnFarWall_findsNothing() {
        // 0.16 m wide on a 4 m wall has the same 19 px width as a 4 cm leg at 1 m.
        val wideStripe = picture(wall = { y, _ -> if (abs(y) <= 0.08f) 60 else 200 })
        assertTrue(findLegs(wideStripe).isEmpty())
        val thinStripe = picture(wall = { y, _ -> if (abs(y) <= 0.02f) 60 else 200 })
        assertTrue(findLegs(thinStripe).isEmpty())
    }

    @Test
    fun wideBox_findsNothing() {
        assertTrue(findLegs(picture(listOf(Box3D(0.6f, 0f, 0.25f, 0.5f, 60)))).isEmpty())
        assertTrue(findLegs(picture(listOf(Box3D(0.6f, 0f, 0.12f, 0.5f, 60)))).isEmpty())
    }

    @Test
    fun doorFrameEdge_findsNothing() {
        val singleEdge = picture(wall = { y, _ -> if (y < 0f) 60 else 200 })
        assertTrue(findLegs(singleEdge).isEmpty())
        val jambStep = picture(
            wall = { y, _ ->
                when {
                    y < -0.15f -> 60
                    y < 0f -> 130
                    else -> 200
                }
            },
        )
        assertTrue(findLegs(jambStep).isEmpty())
    }

    @Test
    fun lowFiveCmThingBelowLens_findsNothing() {
        assertTrue(findLegs(picture(listOf(Box3D(0.6f, 0f, 0.04f, 0.05f, 60)))).isEmpty())
        assertTrue(findLegs(picture(listOf(Box3D(0.45f, 0.1f, 0.04f, 0.05f, 60)))).isEmpty())
    }

    @Test
    fun noiseOnly_findsNothing() {
        assertTrue(findLegs(noiseOnly(base = 128, noiseAmp = 3)).isEmpty())
        assertTrue(findLegs(noiseOnly(base = 128, noiseAmp = 60, seed = 99L)).isEmpty())
    }
}
