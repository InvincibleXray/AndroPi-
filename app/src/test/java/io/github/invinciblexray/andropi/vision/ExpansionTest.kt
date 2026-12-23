package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.mapping.ObstacleMemory
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.nio.ByteBuffer

class ExpansionTest {
    private fun picture(light: (Int, Int) -> Int): CameraFrame {
        val buf = ByteBuffer.allocate(64 * 64)
        for (y in 0 until 64) for (x in 0 until 64) buf.put(light(x, y).toByte())
        buf.flip()
        return CameraFrame(sequenceNumber = 1, timestampNs = 1, width = 64, height = 64, yBuffer = buf)
    }

    /** Distance in metres after a step of [stepM]; [awayX], [awayY] from the point it drives to, in pixels. */
    private fun distance(p: CameraFrame, awayX: Float, awayY: Float, moveX: Float, moveY: Float, stepM: Double = 0.02, x: Float = 32f, y: Float = 32f, radius: Int = 4) =
        Expansion.of(p, x, y, awayX, awayY, moveX, moveY, radius)?.let { stepM / it }

    private val corner = picture { x, y -> if (x >= 32 && y >= 32) 60 else 180 }
    private val post = picture { x, _ -> if (x < 32) 170 else 40 }

    @Test
    fun theTopOfAFarWall_isNotNear_howeverFastItsStepsRunAlongIt() {
        // As recorded: 58 pixels above the horizon, sloping, and 2.5 pixels sideways where 1 was right.
        val edge = picture { x, y -> if (y < 29 + x / 10) 200 else 90 }
        val m = distance(edge, 70f, -58f, 2.5f, 0f, stepM = 0.0105)
        // Taken along its flow it stood at 0.5 m; only what is nearer than this is remembered.
        assertTrue("at $m", m == null || m > ObstacleMemory.MAX_RANGE_M)
    }

    @Test
    fun aDoorPost_standsWhereItIs() {
        // 0.6 m away: it moves 4.33 pixels sideways, and 1.67 down that nobody can see on it.
        assertEquals(0.6, distance(post, 130f, 50f, 4.33f, 0f)!!, 0.01)
        assertEquals(0.6, distance(post, 130f, 50f, 4.33f, 1.67f)!!, 0.01)
    }

    @Test
    fun aCorner_countsWhole() {
        assertEquals(0.5, distance(corner, 100f, 50f, 4f, 2f)!!, 0.01)
        assertEquals(0.5, distance(corner, -30f, 80f, -1.2f, 3.2f)!!, 0.01)
    }

    @Test
    fun anEdgeThatRunsTheWayItMoves_andAPlainPatch_tellNothing() {
        assertNull(distance(post, 0f, 80f, 0f, 4f))
        assertNull(distance(post, 20f, 80f, 1f, 4f))
        assertNull(distance(picture { _, _ -> 120 }, 100f, 0f, 4f, 0f))
    }

    @Test
    fun atTheBorder_andWithAWiderPatch() {
        assertNotNull(distance(picture { x, y -> if (x < 4 && y in 30..32) 0 else 100 }, -100f, 0f, -4f, 0f, x = 0f, y = 31f))
        // The corner that the wide patch was followed by lies 6 pixels from its middle.
        assertNull(distance(corner, 0f, 80f, 0f, 4f, x = 32f, y = 39f))
        assertNotNull(distance(corner, 0f, 80f, 0f, 4f, x = 32f, y = 38f, radius = 7))
    }
}
