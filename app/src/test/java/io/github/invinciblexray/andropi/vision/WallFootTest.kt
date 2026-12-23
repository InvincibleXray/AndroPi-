package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.nio.ByteBuffer
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.tan

class WallFootTest {
    private val w = 320
    private val h = 240

    /** A floor, and a plain wall across it [wallM] ahead of the lens and [wallHighM] high; behind it a bright room wall 4 m away. */
    private fun picture(wallM: Float, wallHighM: Float = 0.5f, pitchDeg: Float = 0f, floor: (Float, Float) -> Int = { x, y -> if ((Math.floor(x * 20.0) + Math.floor(y * 20.0)).toInt() % 2 == 0) 120 else 128 }): Pair<CameraFrame, CameraGeometry> {
        val g = CameraGeometry(heightM = 0.2f, mountPitchDeg = pitchDeg, hfovDeg = 68f, vfovDeg = 54f, isCalibrated = true, aheadM = 0f)
        val p = Math.toRadians(pitchDeg.toDouble()).toFloat()
        val buf = ByteBuffer.allocate(w * h)
        for (row in 0 until h) for (col in 0 until w) {
            val v = (row - h / 2f) / g.focalPxY(h)
            val u = (col - w / 2f) / g.focalPxX(w)
            val ahead = cos(p) - v * sin(p)
            val down = sin(p) + v * cos(p)
            fun highAt(m: Float) = 0.2f - m / ahead * down
            val floorM = if (down > 0) 0.2f / down * ahead else 99f
            val light = when {
                highAt(wallM) in 0f..wallHighM -> 70
                floorM < 4f -> floor(floorM, -u * floorM / ahead)
                else -> 200
            }
            buf.put(light.toByte())
        }
        buf.flip()
        return CameraFrame(sequenceNumber = 1, timestampNs = 1, width = w, height = h, yBuffer = buf, yRowStride = w, yPixelStride = 1) to g
    }

    private fun feet(p: Pair<CameraFrame, CameraGeometry>, pitchDeg: Float = 0f) = WallFoot.find(p.first, p.second, pitchDeg, withinM = 0.9f).feet

    @Test
    fun aPlainWall_isFoundWhereItMeetsTheFloor() {
        for (m in listOf(0.45f, 0.6f, 0.8f)) {
            val found = feet(picture(m))
            assertEquals("every column at $m", WallFoot.COLUMNS, found.size)
            for (f in found) assertEquals(m, f.xM, 0.05f)
            assertTrue("from the left to the right", found.first().yM > 0.2f && found.last().yM < -0.2f)
        }
        for (f in feet(picture(0.6f, pitchDeg = 10f), pitchDeg = 10f)) assertEquals("looking down", 0.6f, f.xM, 0.05f)
    }

    @Test
    fun aWallWhoseFootIsBelowThePicture_isAtMostAsFarAsTheNearestFloorSeen() {
        val seenFrom = 0.2f / tan(Math.toRadians(27.0)).toFloat()
        for (f in feet(picture(0.2f))) assertEquals(seenFrom, f.xM, 0.02f)
    }

    @Test
    fun floorOnly_isNoWall_whateverLiesOrIsPaintedOnIt() {
        assertTrue(feet(picture(9f)).isEmpty())
        val (frame, g) = picture(9f, wallHighM = -1f)
        assertEquals("the floor is bare in every column", WallFoot.COLUMNS, WallFoot.find(frame, g, 0f, 0.9f).bare.size)
        assertTrue("a wall near by hides it", picture(0.6f).let { (f, c) -> WallFoot.find(f, c, 0f, 0.9f).bare.isEmpty() })
        assertTrue("a dark rug", feet(picture(9f, floor = { x, _ -> if (x in 0.5f..1.2f) 40 else 125 })).isEmpty())
        assertTrue("a shadow", feet(picture(9f, floor = { x, y -> if (x + y < 0.7f) 80 else 125 })).isEmpty())
        assertTrue("lower than the lens: this says nothing about it", feet(picture(0.6f, wallHighM = 0.1f)).isEmpty())
    }

    @Test
    fun aFloorThatLooksLikeTheWall_isNoWallInFront_whenThereArePointsOnIt() {
        val (frame, g) = picture(9f, wallHighM = -1f, floor = { _, _ -> 200 })
        val onTheFloor = (0 until w step 10).map { it.toFloat() to 200f }
        assertTrue(WallFoot.find(frame, g, 0f, 0.9f, tracked = onTheFloor) == WallFoot.Seen.NOTHING)
        assertEquals("nothing on it at all: it may stand right in front", WallFoot.COLUMNS, WallFoot.find(frame, g, 0f, 0.9f).feet.size)
    }

    @Test
    fun whereSomethingWithAPatternStandsAboveTheFoot_isNoPlainWall() {
        val (frame, g) = picture(0.6f)
        val all = WallFoot.find(frame, g, 0f, 0.9f).feet
        val column = w / WallFoot.COLUMNS
        val found = WallFoot.find(frame, g, 0f, 0.9f, tracked = listOf(column * 5.5f to h / 2f + 20f)).feet
        assertEquals("that column and the ones beside it", all.filterIndexed { i, _ -> i !in 4..6 }, found)
        assertEquals("points on the floor before the wall say nothing", all, WallFoot.find(frame, g, 0f, 0.9f, tracked = listOf(column * 5.5f to h - 5f)).feet)
    }

    /** Recorded: the corner of a plain wall has points on it, so its last 8 cm were unknown, and the rover turned into them. */
    @Test
    fun whereThePatternIsOnTheSameWall_itIsToldApart_butNotLost() {
        val (frame, g) = picture(0.6f)
        val all = WallFoot.find(frame, g, 0f, 0.9f).feet
        val seen = WallFoot.find(frame, g, 0f, 0.9f, tracked = listOf(3f to h / 2f + 20f))
        assertEquals("the outermost columns", all.take(2), seen.joined)
        assertEquals(all.drop(2), seen.feet)
        assertTrue("with nothing plain beside it, it stays out", WallFoot.find(frame, g, 0f, 0.9f, tracked = (0 until w step 10).map { it.toFloat() to h / 2f + 20f }).joined.isEmpty())
    }
}
