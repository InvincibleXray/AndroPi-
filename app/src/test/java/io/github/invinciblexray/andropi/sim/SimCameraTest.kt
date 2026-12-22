package io.github.invinciblexray.andropi.sim

import io.github.invinciblexray.andropi.control.safety.SafetyController
import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.core.model.Esp32SensorState
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.esp32.transport.MockTransport
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.safety.NavigationSafetyGate
import io.github.invinciblexray.andropi.nav.safety.SafetyGateAction
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.perception.DistanceEstimator
import java.io.ByteArrayInputStream
import java.io.IOException
import java.net.InetAddress
import java.net.ServerSocket
import java.util.Collections
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.delay
import kotlinx.coroutines.runBlocking
import kotlinx.coroutines.withTimeout
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

class SimCameraTest {
    private val jpeg = byteArrayOf(1, 2, 10, 4, 5) // holds a newline byte on purpose

    private fun header(tMs: Long, run: Int = 1, sim: String = "true", len: Int = jpeg.size, yaw: Float = 12f) =
        """{"type":"frame","sim":$sim,"run":$run,"seq":$tMs,"t_ms":$tMs,"w":32,"h":24,"len":$len,"hfov_deg":68,"vfov_deg":53.7,""" +
            """"cam_height_m":0.2,"mount_pitch_deg":0,"yaw_rate_dps":$yaw,"pitch_deg":1,"roll_deg":2,"fwd_accel_mps2":0.5,"lat_accel_mps2":0}""" + "\n"

    private fun frame(tMs: Long, run: Int = 1) = header(tMs, run).toByteArray() + jpeg

    @Test
    fun `frames are cut exactly, idle lines are skipped`() {
        val stream = ByteArrayInputStream(frame(100) + "{\"type\":\"idle\",\"sim\":true,\"run\":1}\n".toByteArray() + frame(150))
        val first = SimFrameCodec.read(stream)!!
        assertEquals(100L, first.tMs)
        assertTrue(jpeg.contentEquals(first.jpeg))
        assertEquals(12f, first.yawRateDps)
        assertNull(SimFrameCodec.read(stream))
        assertEquals(150L, SimFrameCodec.read(stream)!!.tMs)
        assertThrows(IOException::class.java) { SimFrameCodec.read(stream) }
    }

    @Test
    fun `a peer that is not a simulator is refused`() {
        for (bad in listOf(
            header(1, sim = "false").toByteArray() + jpeg,
            "{\"uptime_ms\":5}\n".toByteArray(),
            header(1, len = 5_000_000).toByteArray(),
            header(1, len = -1).toByteArray(),
            ByteArray(10_000) { 'x'.code.toByte() },
        )) assertThrows(IOException::class.java) { SimFrameCodec.read(ByteArrayInputStream(bad)) }
    }

    @Test
    fun `pictures reach the pipeline with simulation time and a restart clears what was learned`(): Unit = runBlocking {
        val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
        val seen = Collections.synchronizedList(mutableListOf<Pair<CameraFrame, ImuReading>>())
        val events = Collections.synchronizedList(mutableListOf<String>())
        ServerSocket(0, 5, InetAddress.getLoopbackAddress()).use { server ->
            val camera = SimCamera(
                scope = scope,
                decoder = { _, w, h, out -> repeat(w * h) { out.put((it % 200).toByte()) }; true },
                onFrame = { f, i -> seen.add(f to i); events.add("frame ${f.timestampNs / 1_000_000}") },
                onRestart = { events.add("restart") },
                frameIntervalMs = { 83L },
                port = server.localPort,
            )
            suspend fun until(what: String, check: () -> Boolean) = withTimeout(4_000) { while (!check()) delay(5) }.also { _ -> what }
            try {
                camera.configure("127.0.0.1")
                val phone = server.accept()
                val out = phone.getOutputStream()
                suspend fun push(t: Long, run: Int, expected: Int) {
                    out.write(frame(t, run)); out.flush()
                    until("frame $t") { seen.size == expected }
                }
                push(1_000, 1, 1)
                assertEquals(1_000L, camera.originTMs)
                out.write(frame(1_050)); out.flush() // too soon for an 83 ms interval
                delay(150)
                push(1_100, 1, 2)
                push(1_200, 2, 3) // rover was reset
                assertEquals(listOf("restart", "frame 1000", "frame 1100", "restart", "frame 1200"), events.toList())
                assertEquals(1_200L, camera.originTMs)
                assertEquals(2, camera.run)

                val (picture, imu) = seen.last()
                assertEquals(picture.timestampNs, imu.timestampNs)
                assertEquals(12f, imu.yawRateDps)
                assertEquals(0.5f / 9.80665f, imu.forwardAccelG, 1e-4f)
                assertEquals(32 * 24, picture.yBuffer!!.remaining())
                assertEquals(0.2f, camera.geometry!!.heightM)
                until("state") { camera.state.value.framesProcessed == 3L }
                assertTrue(camera.state.value.isStreaming())
                assertFalse("silence must not count as streaming", camera.state.value.isStreaming(System.currentTimeMillis() + 2_000))

                assertNull("an older simulator sends no gyro heading", camera.turnBetween(1_200_000_000L, 1_200_000_000L))
                suspend fun pushTurned(t: Long, deg: Double, expected: Int) {
                    val line = header(t, 2).replace("\"yaw_rate_dps\"", "\"gyro_yaw_deg\":$deg,\"yaw_rate_dps\"")
                    out.write(line.toByteArray() + jpeg); out.flush()
                    until("frame $t") { seen.size == expected }
                }
                pushTurned(1_300, 350.0, 4)
                pushTurned(1_400, 372.5, 5)
                assertEquals(22.5, Math.toDegrees(camera.turnBetween(1_300_000_000L, 1_400_000_000L)!!), 1e-9)
                assertNull(camera.turnBetween(1_200_000_000L, 1_400_000_000L))

                // Mounted 10 degrees down, rocking 1 degree: the camera looks 11 degrees down.
                out.write(header(1_500, 2).replace("\"mount_pitch_deg\":0", "\"mount_pitch_deg\":10").toByteArray() + jpeg); out.flush()
                until("tilted frame") { seen.size == 6 }
                assertEquals(11f, DistanceEstimator.effectiveCameraPitchDeg(camera.geometry!!.mountPitchDeg, seen.last().second), 1e-4f)

                camera.sendBelief("{\"type\":\"belief\"}")
                assertEquals("{\"type\":\"belief\"}", phone.getInputStream().bufferedReader().readLine())

                camera.configure(null)
                until("disconnect") { !camera.state.value.connected }
                assertFalse(camera.state.value.isStreaming())
            } finally {
                camera.configure(null)
                scope.cancel()
            }
        }
    }

    @Test
    fun `a picture per second is not enough to drive by`() {
        val now = 1_000_000L
        val good = SimCameraState(connected = true, lastFrameAtMs = now - 60, fps = 15f)
        assertEquals(now - 60, good.evidenceTimeMs(now - 60, now))
        assertEquals(null, good.problem(now))

        for (bad in listOf(good.copy(fps = 1f), good.copy(lastFrameAtMs = now - 600), good.copy(connected = false))) {
            val world = NavigationWorldModel(
                pose = LocalPose.ORIGIN.copy(trackingState = TrackingQuality.TRACKING),
                spatialMap = LocalSpatialMap(),
                geometryTrust = GeometryTrustLevel.TRUSTED,
                timestampMs = bad.evidenceTimeMs(bad.lastFrameAtMs, now),
            )
            val rover = Esp32SensorState(timestampMs = now)
            val safety = SafetyController(MockTransport()).evaluate(rover, bad.phoneState(now), 0.9f, true, now)
            val verdict = NavigationSafetyGate().vetCommand(MotionCommand(linearVelocityMps = 0.2f), world, safety, true, now)
            assertEquals(SafetyGateAction.STOP, verdict.action)
            assertEquals(0f, verdict.safeCommand.linearVelocityMps)
            assertNotNull(bad.problem(now))
        }
    }

    @Test
    fun `belief is valid JSON in map metres`() {
        val map = LocalSpatialMap(gridWidth = 24, gridHeight = 24, resolutionM = 0.25f).apply {
            updateCell(16, 12, MapCellState.OCCUPIED, 0.9f, 1L)
            updateCell(13, 11, MapCellState.FREE, 0.9f, 1L)
        }
        val json = Json.parseToJsonElement(
            SimBelief.encode(
                run = 3, originTMs = 500, pose = LocalPose(timestampNs = 2_000_000_000L, xM = 1.5f, yM = -0.25f, yawDeg = 30f),
                map = map, goal = LocalGoal(1f, 0f), path = null, navState = "STOPPING", navReason = "say \"hi\"\n",
            ),
        ).jsonObject
        assertEquals("2000", json["t_ms"]!!.jsonPrimitive.content)
        assertEquals("500", json["origin_t_ms"]!!.jsonPrimitive.content)
        assertEquals("say \"hi\"\n", json["reason"]!!.jsonPrimitive.content)
        assertEquals("[[1.000,0.000]]", json["occ"].toString())
        assertEquals("[[0.250,-0.250]]", json["free"].toString())
        assertEquals(2, json["goal"]!!.jsonArray.size)
        assertEquals(0, json["path"]!!.jsonArray.size)
    }

    @Test
    fun `gyro lines between pictures are handed on and never taken for a picture`() {
        val seen = mutableListOf<Pair<Long, Double>>()
        fun gyro(t: Long, yaw: String, sim: String = "true") =
            "{\"type\":\"gyro\",\"sim\":$sim,\"run\":1,\"t_ms\":$t,\"gyro_yaw_deg\":$yaw}\n".toByteArray()
        val stream = ByteArrayInputStream(gyro(90, "1.5") + frame(100) + gyro(110, "2.5") + gyro(130, "-3") + frame(150))
        val first = SimFrameCodec.read(stream) { seen += it.tMs to it.yawDeg }!!
        assertEquals(100L, first.tMs)
        assertEquals(150L, SimFrameCodec.read(stream) { seen += it.tMs to it.yawDeg }!!.tMs)
        assertEquals(listOf(90L to 1.5, 110L to 2.5, 130L to -3.0), seen)
        for (bad in listOf(gyro(1, "1", sim = "false"), gyro(1, "\"x\""))) {
            assertThrows(IOException::class.java) { SimFrameCodec.read(ByteArrayInputStream(bad + frame(5))) }
        }
    }
}
