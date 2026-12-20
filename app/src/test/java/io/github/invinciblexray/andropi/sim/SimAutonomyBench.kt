package io.github.invinciblexray.andropi.sim

import io.github.invinciblexray.andropi.control.safety.SafetyController
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.esp32.transport.WifiTransport
import io.github.invinciblexray.andropi.localization.VisualInertialLocalizer
import io.github.invinciblexray.andropi.mapping.LocalSpatialMapper
import io.github.invinciblexray.andropi.nav.AutonomousNavigator
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.safety.RoverSafetyInputs
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.robot.transport.RoverTransportManager
import io.github.invinciblexray.andropi.robot.transport.TransportType
import io.github.invinciblexray.andropi.transport.FakeMediumTransport
import io.github.invinciblexray.andropi.vision.GeometricVisionPipeline
import io.github.invinciblexray.andropi.vision.GeometricVisionResult
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.MotionState
import io.github.invinciblexray.andropi.vision.RecommendedCorridor
import java.io.ByteArrayInputStream
import java.io.File
import java.net.HttpURLConnection
import java.net.URL
import java.util.Locale
import javax.imageio.ImageIO
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.delay
import kotlinx.coroutines.runBlocking
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.double
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test

/** JPEG to brightness on a desktop JVM; same formula as the phone's decoder. */
internal val desktopLuma = JpegLumaDecoder { jpeg, width, height, out ->
    val image = ImageIO.read(ByteArrayInputStream(jpeg))
    if (image == null || image.width != width || image.height != height) {
        false
    } else {
        for (argb in image.getRGB(0, 0, width, height, null, 0, width)) out.put(luma(argb))
        true
    }
}

/**
 * The app's whole autonomous chain (simulated camera, vision, position, map, planner, safety, motor
 * commands) on this PC, against the running simulator, measured against the simulator's truth.
 * Same steps as AndroPiController's navigation loop.
 */
internal class SimRig(private val host: String, private val scope: CoroutineScope) {
    private val wifi = WifiTransport(scope = scope)
    val manager = RoverTransportManager(FakeMediumTransport("ESP32 USB", TransportType.USB), wifi, scope = scope)
    val sender = RoverCommandSender(manager)
    val navigator = AutonomousNavigator(commandSender = sender)
    private val safety = SafetyController(manager)
    val localizer = VisualInertialLocalizer()
    val mapper = LocalSpatialMapper()
    val pipeline = GeometricVisionPipeline(localizer = localizer, spatialMapper = mapper)
    @Volatile var geo: GeometricVisionResult? = null
    @Volatile private var geoAtMs = 0L
    val camera: SimCamera = SimCamera(
        scope = scope,
        decoder = desktopLuma,
        onFrame = { f, i -> pipeline.processFrame(f, i) },
        onRestart = {
            navigator.clearGoal(); pipeline.reset(); localizer.resetOrigin(); mapper.clear(); geo = null; geoAtMs = 0L
        },
        onLog = { println("SIM $it") },
    )

    init {
        pipeline.cameraGeometryProvider = { camera.geometry }
        pipeline.commandedMotionProvider = { sender.lastSentMotion }
        pipeline.onGeometricResult = { geo = it; geoAtMs = System.currentTimeMillis() }
    }

    class Truth(val x: Double, val y: Double, val theta: Double, val collided: Boolean, val json: JsonObject)

    fun truth(): Truth {
        val c = URL("http://127.0.0.1:8090/events").openConnection() as HttpURLConnection
        val line = c.inputStream.bufferedReader().use { r -> r.readLine() }.also { c.disconnect() }
        val j = Json.parseToJsonElement(line.removePrefix("data: ")).jsonObject
        val p = j["pose"]!!.jsonObject
        fun d(k: String) = p[k]!!.jsonPrimitive.double
        return Truth(d("x"), d("y"), d("theta"), j["collided"]!!.jsonPrimitive.content == "true", j)
    }

    fun action(body: String) {
        val c = URL("http://127.0.0.1:8090/action").openConnection() as HttpURLConnection
        c.requestMethod = "POST"; c.doOutput = true; c.setRequestProperty("Content-Type", "application/json")
        c.outputStream.use { it.write(body.toByteArray()) }
        check(c.responseCode == 204) { "action $body -> ${c.responseCode}" }
    }

    suspend fun connect() {
        manager.setSimulatorMode(true) { wifi.configureSimulator(true, host) }
        assertTrue("rover link", manager.open())
        camera.configure(host)
        waitFor("camera pictures (is the simulator page open?)") { camera.state.value.isStreaming() }
    }

    suspend fun waitFor(what: String, limitMs: Long = 8_000, check: () -> Boolean) {
        val end = System.currentTimeMillis() + limitMs
        while (!check()) { assertTrue("timeout: $what", System.currentTimeMillis() < end); delay(20) }
    }

    fun world(now: Long = System.currentTimeMillis()): NavigationWorldModel {
        val g = geo
        return NavigationWorldModel(
            pose = localizer.localPoseFlow.value,
            spatialMap = mapper.spatialMap.snapshot(),
            mapSummary = mapper.mapStateFlow.value,
            geometryTrust = g?.geometryTrust ?: GeometryTrustLevel.UNTRUSTED,
            motionState = g?.motionState ?: MotionState.UNKNOWN,
            recommendedCorridor = g?.recommendedCorridor ?: RecommendedCorridor.CENTER,
            ttcResult = g?.ttcResult,
            visualConfidence = g?.motionConfidence ?: 0f,
            timestampMs = if (g != null) camera.state.value.evidenceTimeMs(geoAtMs, now) else 0L,
        )
    }

    private var ticks = 0

    suspend fun tick() {
        val now = System.currentTimeMillis()
        val up = manager.status.value.isConnected
        val rover = if (up) manager.latestTelemetry else null
        val sim = camera.state.value
        val world = world(now)
        val inputs = RoverSafetyInputs.select(
            simulatorMode = manager.simulatorMode, hasGoal = navigator.activeGoal.value != null, worldModel = world,
            phone = sim.phoneState(now), visibilityScore = sim.visibility?.score, rover = rover,
        )
        navigator.tick(inputs.worldModel, safety.evaluate(rover, inputs.phone, inputs.visibilityScore, up, now), up, now)
        val nav = navigator.stateMachine.snapshot.value
        val run = camera.run
        if (++ticks % 2 == 0 && run != null) camera.sendBelief(
            SimBelief.encode(
                run, camera.originTMs, world.pose, world.spatialMap,
                navigator.activeGoal.value, navigator.activePath.value, nav.state.name, nav.reason,
            ),
        )
        delay(100)
    }

    suspend fun reset() {
        val old = camera.run
        navigator.setManualCommand(null)
        action("""{"action":"reset"}""")
        waitFor("new run") { camera.run != old && camera.run != null }
        navigator.clearEmergencyStop()
        sender.sendClearEstop() // the fake ESP32 keeps its own latch, like the real one
        repeat(15) { tick() }
    }
}

/** Run with ANDROPI_SIM_BENCH=<output file>, the simulator and its page open. Measures, judges nothing. */
class SimAutonomyBench {
    private val out = StringBuilder()
    private fun say(s: String) { out.appendLine(s); println(s) }
    private fun f(v: Number) = String.format(Locale.US, "%.2f", v.toDouble())

    @Test
    fun measure(): Unit = runBlocking {
        val file = System.getenv("ANDROPI_SIM_BENCH").orEmpty()
        assumeTrue("ANDROPI_SIM_BENCH not set", file.isNotEmpty())
        val scenarios = System.getenv("ANDROPI_SIM_SCENARIOS").orEmpty().ifEmpty { "still,forward,turn,goal,box" }.split(",")
        val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
        val rig = SimRig("127.0.0.1", scope)
        try {
            rig.connect()
            for (name in scenarios) {
                rig.reset()
                say("=== $name")
                when (name) {
                    "still" -> drive(rig, 40, 0f, 0f)
                    "forward" -> drive(rig, 35, 0.25f, 0f)
                    "turn" -> drive(rig, 40, 0f, 0.6f)
                    "arc" -> drive(rig, 40, 0.2f, 0.4f)
                    "goal" -> goal(rig, 1.5f, 0f)
                    "goalnear" -> goal(rig, 0.5f, 0f)
                    "goalside" -> goal(rig, 1.2f, 0.8f)
                    "box" -> { rig.action("""{"action":"dropBox"}"""); repeat(10) { rig.tick() }; goal(rig, 2.0f, 0f) }
                    "estop" -> stopTest(rig) { rig.navigator.triggerEmergencyStop() }
                    "nocamera" -> stopTest(rig) { rig.camera.configure(null) }
                    "nowifi" -> stopTest(rig) { rig.action("""{"action":"linkBlocked","value":true}""") }
                    else -> error("unknown scenario $name")
                }
            }
        } finally {
            File(file).writeText(out.toString())
            rig.camera.configure(null)
            rig.manager.close()
            scope.cancel()
        }
    }

    private fun line(rig: SimRig, start: SimRig.Truth, t: Int): String {
        val now = rig.truth()
        val dx = now.x - start.x
        val dy = now.y - start.y
        val c = cos(start.theta); val s = sin(start.theta)
        val p = rig.localizer.localPoseFlow.value
        val g = rig.geo
        val nav = rig.navigator.stateMachine.snapshot.value
        val cmd = rig.navigator.lastSafetyVerdict.value
        return "t=${f(t / 10.0)} true=(${f(dx * c + dy * s)},${f(-dx * s + dy * c)},${f(Math.toDegrees(now.theta - start.theta))}°) " +
            "app=(${f(p.xM)},${f(p.yM)},${f(p.yawDeg)}°) ${p.trackingState} conf=${f(p.confidence)} trust=${g?.geometryTrust} motion=${g?.motionState} " +
            "in=${g?.inlierCount} v=${rig.pipeline.lastMeasuredForwardSpeedMps?.let { f(it) }} ttc=${g?.ttcResult?.minTtcSec?.let { f(it) }} " +
            "cells=${rig.mapper.mapStateFlow.value.freeCellsCount}f/${rig.mapper.mapStateFlow.value.occupiedCellsCount}o " +
            "cmd=(${cmd?.safeCommand?.linearVelocityMps?.let { f(it) }},${cmd?.safeCommand?.angularVelocityRadS?.let { f(it) }}) " +
            "nav=${nav.state}:${nav.reason.take(90)}${if (now.collided) " COLLIDED" else ""}"
    }

    private suspend fun drive(rig: SimRig, ticks: Int, v: Float, w: Float) {
        val start = rig.truth()
        val origin = rig.localizer.localPoseFlow.value
        for (i in 1..ticks) {
            rig.navigator.setManualCommand(MotionCommand(linearVelocityMps = v, angularVelocityRadS = w, source = "OPERATOR_MANUAL"))
            rig.tick()
            if (i % 10 == 0) say(line(rig, start, i))
        }
        rig.navigator.setManualCommand(MotionCommand.STOP.copy(source = "OPERATOR_MANUAL"))
        repeat(12) { rig.tick() }
        say("end ${line(rig, start, ticks + 12)}")
        summary(rig, start, origin.xM, origin.yM, origin.yawDeg)
    }

    private suspend fun goal(rig: SimRig, x: Float, y: Float) {
        val start = rig.truth()
        val origin = rig.localizer.localPoseFlow.value
        val result = rig.navigator.setGoal(LocalGoal(origin.xM + x, origin.yM + y), rig.world())
        say("goal ($x, $y): accepted=${result.isValid} ${result.reason.orEmpty()}")
        if (!result.isValid) return
        var i = 0
        while (rig.navigator.activeGoal.value != null && i < 260) {
            rig.tick(); i++
            if (i % 10 == 0) say(line(rig, start, i))
        }
        repeat(8) { rig.tick() }
        say("end ${line(rig, start, i + 8)}")
        summary(rig, start, origin.xM, origin.yM, origin.yawDeg)
    }

    /** Starts a goal, waits until the rover really moves, then breaks something and measures the stop. */
    private suspend fun stopTest(rig: SimRig, breakIt: suspend () -> Unit) {
        val start = rig.truth()
        val origin = rig.localizer.localPoseFlow.value
        val result = rig.navigator.setGoal(LocalGoal(origin.xM + 0.45f, origin.yM), rig.world())
        say("goal accepted=${result.isValid} ${result.reason.orEmpty()}")
        fun moved(a: SimRig.Truth, b: SimRig.Truth) = hypot(b.x - a.x, b.y - a.y)
        var i = 0
        while (moved(start, rig.truth()) < 0.05 && i++ < 60) rig.tick()
        val at = rig.truth()
        breakIt()
        val t0 = System.currentTimeMillis()
        var last = at
        var stoppedAt = -1L
        repeat(25) {
            rig.tick()
            val now = rig.truth()
            if (moved(last, now) > 0.002) stoppedAt = -1L else if (stoppedAt < 0) stoppedAt = System.currentTimeMillis() - t0
            last = now
        }
        val nav = rig.navigator.stateMachine.snapshot.value
        say("SUMMARY moving before=${f(moved(start, at))} m, after break ${f(moved(at, last))} m, still after ${stoppedAt} ms, nav=${nav.state}:${nav.reason}")
        rig.action("""{"action":"linkBlocked","value":false}""")
        if (rig.camera.run == null || !rig.camera.state.value.isStreaming()) { rig.camera.configure(null); rig.camera.configure("127.0.0.1") }
        rig.waitFor("camera back") { rig.camera.state.value.isStreaming() }
        if (!rig.manager.status.value.isConnected) rig.manager.open()
        rig.waitFor("rover link back", 15_000) { rig.manager.status.value.isConnected }
    }

    private fun summary(rig: SimRig, start: SimRig.Truth, x0: Float, y0: Float, yaw0: Float) {
        val end = rig.truth()
        val p = rig.localizer.localPoseFlow.value
        val dist = hypot(end.x - start.x, end.y - start.y)
        val appDist = hypot((p.xM - x0).toDouble(), (p.yM - y0).toDouble())
        val yaw = Math.toDegrees(end.theta - start.theta)
        say("SUMMARY true ${f(dist)} m ${f(yaw)}° | app ${f(appDist)} m ${f(p.yawDeg - yaw0)}° | distance error ${f(abs(appDist - dist))} m | fps ${f(rig.camera.state.value.fps)}")
    }
}
