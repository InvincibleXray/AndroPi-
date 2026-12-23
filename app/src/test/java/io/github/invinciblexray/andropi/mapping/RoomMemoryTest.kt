package io.github.invinciblexray.andropi.mapping

import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import java.io.File
import java.nio.ByteBuffer
import java.nio.file.Files
import kotlin.math.tan
import kotlin.random.Random
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class RoomMemoryTest {
    private val hfov = 60f
    private val pose = LocalPose(trackingState = TrackingQuality.TRACKING)

    /** A room of random boxes of light and dark; [turnPx] more shows it from a rover turned that much to the left. */
    private fun picture(room: Int, turnPx: Int = 0, brighter: Int = 0, noise: Int = 0): CameraFrame {
        val w = 640; val h = 480
        val r = Random(room)
        val boxes = List(60) { intArrayOf(r.nextInt(-300, 900), r.nextInt(0, 440), r.nextInt(20, 120), r.nextInt(20, 120), r.nextInt(40, 190)) }
        val grain = Random(room * 31 + turnPx)
        val px = ByteArray(w * h) { (110 + brighter).toByte() }
        for ((x, y, bw, bh, c) in boxes) for (j in y until minOf(h, y + bh)) for (i in maxOf(0, x + turnPx) until minOf(w, x + bw + turnPx)) px[j * w + i] = (c + brighter).toByte()
        if (noise > 0) for (i in px.indices) px[i] = ((px[i].toInt() and 0xFF) + grain.nextInt(-noise, noise + 1)).coerceIn(0, 255).toByte()
        return CameraFrame(1, 1L, w, h, yBuffer = ByteBuffer.wrap(px), yRowStride = w)
    }

    private fun RoomMemory.drive(at: CameraFrame, seen: List<Pair<Float, Float>>): List<Pair<Float, Float>>? {
        leave()
        return look(at, pose, hfov).also { save(seen, 1L) }
    }

    @Test
    fun `the same place is recognised in other light, another one is not`() {
        val rooms = RoomMemory(null)
        assertNull(rooms.drive(picture(1), listOf(1f to 0f)))
        assertEquals(listOf(1f to 0f), rooms.drive(picture(1, brighter = 40, noise = 15), listOf(1f to 0.5f)))
        assertEquals("replaced by what was seen last", listOf(1f to 0.5f), rooms.drive(picture(1), listOf(1f to 0.5f)))
        for (other in 2..20) assertNull("room $other", rooms.apply { leave() }.look(picture(other), pose, hfov))
        assertEquals(1, rooms.size)
    }

    @Test
    fun `standing turned a little, things are found where they are`() {
        val rooms = RoomMemory(null)
        rooms.drive(picture(3), listOf(1f to 0f))
        val turnPx = 80
        val (x, y) = rooms.drive(picture(3, turnPx), emptyList())!!.single()
        val turned = Math.toDegrees(kotlin.math.atan(turnPx / (320 / tan(Math.toRadians(30.0)))))
        assertEquals("turned to the left, it is on the right", -turned, Math.toDegrees(kotlin.math.atan2(y, x).toDouble()), 1.0)
    }

    @Test
    fun `a dark picture or one from elsewhere says nothing`() {
        val rooms = RoomMemory(null)
        val dark = CameraFrame(1, 1L, 640, 480, yBuffer = ByteBuffer.wrap(ByteArray(640 * 480) { 9 }), yRowStride = 640)
        assertNull(rooms.drive(dark, listOf(1f to 0f)))
        assertEquals("not kept", 0, rooms.size)
        rooms.drive(picture(1), listOf(1f to 0f))
        rooms.leave()
        assertNull("already driven on", rooms.look(picture(1), pose.copy(xM = 0.5f), hfov))
        assertNull("the start is over", rooms.look(picture(1), pose, hfov))
    }

    @Test
    fun `places outlive the app, a broken file does not hurt`() {
        val file = File(Files.createTempDirectory("rooms").toFile(), "rooms.json")
        RoomMemory(file).drive(picture(1), listOf(1f to 0.25f))
        assertEquals(listOf(1f to 0.25f), RoomMemory(file).look(picture(1), pose, hfov))
        file.writeText("[{")
        val broken = RoomMemory(file)
        assertEquals(0, broken.size)
        for (room in 1..9) broken.drive(picture(room), listOf(1f to 0f))
        assertEquals(RoomMemory.MAX_ROOMS, RoomMemory(file).size)
        assertNotNull("the latest stay", RoomMemory(file).look(picture(9), pose, hfov))
        broken.forgetAll()
        assertEquals(0, RoomMemory(file).size)
        assertTrue(file.delete())
    }

    @Test
    fun `an earlier obstacle leads a way around but never makes a place free or occupied`() {
        val map = LocalSpatialMap()
        val before = map.cells.map { c -> c.map { it.state } }
        map.earlierPoints = listOf(1f to 0f)
        assertEquals(before, map.cells.map { c -> c.map { it.state } })
        val at = Math.round(1f / map.resolutionM) + map.gridWidth / 2
        assertTrue(map.obstacleMask(1, withEarlier = true)[at][map.gridHeight / 2])
        assertTrue(!map.obstacleMask(1)[at][map.gridHeight / 2])
    }

    @Test
    fun `an earlier obstacle goes away when the floor behind it is seen`() {
        val memory = ObstacleMemory()
        memory.loadEarlier(listOf(0.62f to 0f))
        assertEquals(1, memory.earlierPositions().size)
        assertTrue("not a measurement", memory.positions(pose, 0L).isEmpty())
        assertNull("does not stop the rover", memory.nearestAheadM(pose, 0f, 0L))
        repeat(3) { memory.floorSeen(pose, listOf(-0.08f, 0f, 0.08f).map { ObstaclePoint(1.0f, it) }) }
        assertTrue(memory.earlierPositions().isEmpty())
    }
}
