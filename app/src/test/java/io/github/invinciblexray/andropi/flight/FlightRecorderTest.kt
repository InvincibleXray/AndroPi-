package io.github.invinciblexray.andropi.flight

import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.core.model.CommandedMotion
import io.github.invinciblexray.andropi.localization.VisualInertialLocalizer
import io.github.invinciblexray.andropi.mapping.LocalSpatialMapper
import io.github.invinciblexray.andropi.vision.GeometricVisionPipeline
import io.github.invinciblexray.andropi.vision.GeometricVisionResult
import io.github.invinciblexray.andropi.vision.CameraTurn
import java.awt.image.BufferedImage
import java.io.ByteArrayOutputStream
import java.io.File
import java.io.IOException
import java.nio.ByteBuffer
import java.util.concurrent.CountDownLatch
import javax.imageio.ImageIO
import kotlin.math.floor
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder

class FlightRecorderTest {
    @get:Rule val folder = TemporaryFolder()

    private val w = 320
    private val h = 240

    private fun picture(aheadM: Float): ByteArray {
        val out = ByteArray(w * h) { 90 }
        for (y in h / 2 + 8 until h) for (x in 0 until w) {
            val z = 0.20f * 300f / (y - h / 2f)
            val a = floor((z + aheadM) / 0.08f).toInt()
            val b = floor((x - w / 2f) / 300f * z / 0.08f).toInt()
            out[y * w + x] = (40 + Math.floorMod(a * 7919 + b * 104729 + a * b * 31, 170)).toByte()
        }
        return out
    }

    /** Lossless, so that a replay must give exactly the same numbers. */
    private fun png(luma: ByteArray, w: Int, h: Int): ByteArray {
        val image = BufferedImage(w, h, BufferedImage.TYPE_INT_RGB)
        for (i in 0 until w * h) (luma[i].toInt() and 255).let { image.setRGB(i % w, i / w, (it shl 16) or (it shl 8) or it) }
        return ByteArrayOutputStream().also { ImageIO.write(image, "png", it) }.toByteArray()
    }

    private fun recorder(free: () -> Long = { Long.MAX_VALUE }, now: () -> Long = System::currentTimeMillis, encode: (ByteArray, Int, Int) -> ByteArray? = ::png) =
        FlightRecorder(File(folder.root, "flights"), encode, freeBytes = free, nowMs = now)

    private fun someFrame(seq: Long = 1L) = FlightFrame(seq, seq * 100, 4, 2)

    private fun tick(ms: Long) = FlightTick(ms, "IDLE", x = 0f, y = 0f, yawDeg = 0f, askedV = 0f, askedW = 0f, sentV = 0f, sentW = 0f, connected = true, estop = false)

    @Test
    fun aRecordedDrive_givesTheSameNumbersWhenItRunsAgain() {
        for (rotation in listOf(0, 180)) {
            val rec = recorder()
            val tap = FlightTap(rec)
            val localizer = VisualInertialLocalizer()
            val pipeline = GeometricVisionPipeline(localizer = localizer, spatialMapper = LocalSpatialMapper())
            var result: GeometricVisionResult? = null
            val lens = CameraGeometry(0.20f, 0f, 56.1f, 43.6f, isCalibrated = true)
            pipeline.cameraGeometryProvider = { tap.camera(lens) }
            pipeline.gyroTurnProvider = { from, to -> tap.turn(from, to, CameraTurn((to - from) * 1e-9 * 0.02, 0.001, -0.002)) }
            pipeline.commandedMotionProvider = { tap.command(CommandedMotion(0.2f, 0f, false, System.currentTimeMillis() - 40)) }
            pipeline.onGeometricResult = { result = it }
            assertTrue(rec.start("test", "pc", simulated = false))
            for (i in 0 until 12) {
                val t = (i + 1) * 100_000_000L
                val luma = picture(i * 0.02f).apply { if (rotation == 180) reverse() }
                val frame = CameraFrame(i + 1L, t, w, h, rotationDegrees = rotation, yBuffer = ByteBuffer.wrap(luma))
                val imu = ImuReading(gyroX = 0f, gyroY = 0f, gyroZ = 0.02f, yawRateDps = 1.15f, timestampNs = t)
                result = null
                tap.begin()
                pipeline.processFrame(frame, imu)
                tap.end(frame, jpegIsSource = false, imu, result, localizer.localPoseFlow.value, pipeline.lastMeasuredForwardSpeedMps)
                // A busy PC needs its time to pack the picture.
                val until = System.currentTimeMillis() + 5_000
                while (rec.state.value.run { frames + dropped } <= i && System.currentTimeMillis() < until) Thread.sleep(5)
            }
            rec.stop()
            assertTrue(rec.awaitSaved())

            val replay = rec.recordings().first().inputStream().buffered().use { FlightReplay().run(it) }
            assertEquals(0, replay.end!!.dropped)
            assertTrue("drive must be seen: ${replay.rows.size}", replay.rows.size >= 10 && replay.rows.last().phone.x > 0.1f)
            for (r in replay.rows) assertEquals(r.phone.copy(ms = 0), r.pc.copy(ms = 0))
            assertTrue(rec.delete(rec.recordings().first()))
        }
    }

    @Test
    fun whenTheDiskIsSlow_picturesAreLeftOut_andTheCallerNeverWaits() {
        val gate = CountDownLatch(1)
        val rec = recorder(encode = { _, _, _ -> gate.await(); byteArrayOf(1) })
        rec.start("test", "pc", false)
        val before = System.nanoTime()
        for (i in 1..50) rec.frame(someFrame(i.toLong()), null, ByteArray(8))
        assertTrue("must not wait", System.nanoTime() - before < 1_000_000_000L)
        assertTrue(rec.state.value.dropped >= 40)
        gate.countDown()
        rec.stop()
        assertTrue(rec.awaitSaved())
        var pictures = 0
        var end: FlightEntry? = null
        FlightFormat.read(rec.recordings().first().inputStream()) { e, _ -> if (e.type == FlightEntry.FRAME) pictures++ else if (e.type == FlightEntry.END) end = e }
        assertEquals(pictures, end!!.frames)
        assertEquals(50, pictures + end!!.dropped!!)
    }

    @Test
    fun aRecordingCutOffByACrash_isReadUpToItsLastWholeEntry() {
        val out = ByteArrayOutputStream()
        FlightFormat.write(out, FlightEntry(FlightEntry.START, version = 1))
        FlightFormat.write(out, FlightEntry(FlightEntry.FRAME, frame = someFrame(1)), ByteArray(100))
        FlightFormat.write(out, FlightEntry(FlightEntry.FRAME, frame = someFrame(2)), ByteArray(100))
        val whole = out.toByteArray()
        fun count(bytes: ByteArray) = ArrayList<String>().also { l -> FlightFormat.read(bytes.inputStream()) { e, _ -> l.add(e.type) } }.size
        assertEquals(3, count(whole))
        assertEquals(2, count(whole.copyOf(whole.size - 1)))
        assertEquals(2, count(whole.copyOf(whole.size - 130)))
        assertThrows(IOException::class.java) { count("GIF89a nonsense\n".toByteArray()) }
        assertThrows(IOException::class.java) { count("{\"type\":\"tick\"}\n".toByteArray()) }
    }

    @Test
    fun itStopsByItself_whenStorageRunsOutOrAfterTenMinutes() {
        assertFalse(recorder(free = { 1_000L }).start("test", "pc", false))

        var now = 1_000L
        val rec = recorder(now = { now })
        rec.start("test", "pc", false)
        rec.frame(someFrame(), null, ByteArray(8) )
        now += FlightRecorder.MAX_MS + 1
        rec.frame(someFrame(2), null, ByteArray(8))
        assertFalse(rec.isRecording)
        assertNotNull(rec.state.value.problem)
        assertTrue(rec.awaitSaved())
        rec.tick(tick(now)) // after the end: ignored, no crash
    }

    @Test
    fun onlyItsOwnFinishedRecordingsCanBeDeleted() {
        val rec = recorder()
        rec.start("test", "pc", false)
        val running = rec.recordings().single()
        assertFalse("still being written", rec.delete(running))
        rec.stop()
        rec.awaitSaved()
        val other = folder.newFile("other.flight")
        assertFalse(rec.delete(other))
        assertTrue(other.exists())
        assertTrue(rec.delete(running))
        assertEquals(emptyList<File>(), rec.recordings())
    }
}
