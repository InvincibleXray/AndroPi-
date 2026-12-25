package io.github.invinciblexray.andropi.sim

import io.github.invinciblexray.andropi.control.safety.SafetyController
import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.LearnedCorrections
import io.github.invinciblexray.andropi.core.NodeSettings
import io.github.invinciblexray.andropi.core.SelfCalibration
import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.esp32.transport.WifiTransport
import io.github.invinciblexray.andropi.flight.FlightFormat
import io.github.invinciblexray.andropi.flight.FlightRecorder
import io.github.invinciblexray.andropi.flight.FlightReplay
import io.github.invinciblexray.andropi.flight.FlightTap
import io.github.invinciblexray.andropi.flight.FlightTick
import io.github.invinciblexray.andropi.localization.KnownPlaces
import io.github.invinciblexray.andropi.localization.VisualInertialLocalizer
import io.github.invinciblexray.andropi.mapping.LocalSpatialMapper
import io.github.invinciblexray.andropi.mapping.PlaceView
import io.github.invinciblexray.andropi.mapping.RoomMemory
import io.github.invinciblexray.andropi.nav.AutonomousNavigator
import io.github.invinciblexray.andropi.nav.control.MotorStartLearner
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.safety.LosingSight
import io.github.invinciblexray.andropi.nav.safety.NavigationSafetyGate
import io.github.invinciblexray.andropi.nav.safety.RoverSafetyInputs
import io.github.invinciblexray.andropi.nav.state.NavigationState
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.robot.transport.RoverTransportManager
import io.github.invinciblexray.andropi.robot.transport.TransportType
import io.github.invinciblexray.andropi.rust.NativePlaces
import io.github.invinciblexray.andropi.transport.FakeMediumTransport
import io.github.invinciblexray.andropi.vision.CameraTurn
import io.github.invinciblexray.andropi.vision.GeometricVisionPipeline
import io.github.invinciblexray.andropi.vision.GeometricVisionResult
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.MotionState
import io.github.invinciblexray.andropi.vision.RecommendedCorridor
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.delay
import kotlinx.coroutines.runBlocking
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.double
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.io.ByteArrayInputStream
import java.io.File
import java.net.HttpURLConnection
import java.net.URL
import java.util.Locale
import java.util.concurrent.Executors
import javax.imageio.ImageIO
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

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
internal class SimRig(val host: String, private val scope: CoroutineScope) {
    /** A second simulator on this PC: ANDROPI_SIM_HOST=127.0.0.2 with ANDROPI_SIM_HTTP=<its page port>. */
    private val httpPort = System.getenv("ANDROPI_SIM_HTTP") ?: "8090"
    private val wifi = WifiTransport(scope = scope)
    val manager = RoverTransportManager(FakeMediumTransport("ESP32 USB", TransportType.USB), wifi, scope = scope)
    val sender = RoverCommandSender(manager)
    val motorStart = MotorStartLearner(RoverCommandSender.NO_DRIVE_MIN_PWM, NodeSettings.MAX_DRIVE_MIN_PWM)
    val navigator = AutonomousNavigator(commandSender = sender, motorStart = motorStart)
    private val safety = SafetyController(manager)
    val localizer = VisualInertialLocalizer()
    val mapper = LocalSpatialMapper.forHouse()
    /** ANDROPI_SIM_PLACES=0: does not know floor again that it drove over before. */
    val places = if (System.getenv("ANDROPI_SIM_PLACES") == "0") null else KnownPlaces(NativePlaces, Executors.newSingleThreadExecutor { r -> Thread(r).apply { isDaemon = true } })
    val gyroLearner = io.github.invinciblexray.andropi.localization.GyroLearner().also {
        places?.gyroLearner = it
        // "0.006,0.028": what was learned on earlier drives.
        System.getenv("ANDROPI_SIM_LEARNED_GYRO")?.split(",")?.map { v -> v.toDouble() }?.let { (scale, degPerS) -> it.use(io.github.invinciblexray.andropi.localization.GyroLearner.Correction(scale, degPerS)) }
    }
    val pipeline = GeometricVisionPipeline(localizer = localizer, spatialMapper = mapper, places = places, gyroLearner = gyroLearner)
    val calibration = SelfCalibration(localizer.motionEstimator.tiltLearner, motorStart)
    /** What the app is told wrongly about the camera, and what it has learned about it so far. */
    @Volatile var wrong: (CameraGeometry) -> CameraGeometry = { it }
    @Volatile var learned = LearnedCorrections.NONE
    @Volatile var geo: GeometricVisionResult? = null
    @Volatile private var geoAtMs = 0L
    /** ANDROPI_SIM_GYRO="0.01,0.02": the gyro reads 1 % too much and drifts 0.02 degrees a second, as a real one does. */
    private val gyroWrong = (System.getenv("ANDROPI_SIM_GYRO") ?: "0,0").split(",").map { it.toDouble() }
    private val gyroScale get() = gyroWrong[0]
    private val gyroDegPerS get() = gyroWrong[1]
    /** A real phone does not know exactly when a picture was taken: the gyro is read this much too late. */
    @Volatile var gyroLateMs = 0.0
    private val rates = object : LinkedHashMap<Long, ImuReading>() {
        override fun removeEldestEntry(eldest: Map.Entry<Long, ImuReading>) = size > 8
    }

    /** ANDROPI_SIM_RECORD=<folder>: every drive as a recording, its ticks holding the true position. */
    val recorder = FlightRecorder(File(System.getenv("ANDROPI_SIM_RECORD") ?: "unused"), { _, _, _ -> null })
    private val tap = FlightTap(recorder)
    private var pictureResult: GeometricVisionResult? = null

    private fun gyroTurn(fromNs: Long, toNs: Long): CameraTurn? {
        val turn = camera.cameraTurnBetween(fromNs, toNs) ?: return null
        val a = rates[fromNs] ?: return turn
        val b = rates[toNs] ?: return turn
        fun late(rate: (ImuReading) -> Float?) = ((rate(b) ?: 0f) - (rate(a) ?: 0f)) * gyroLateMs / 1000
        return CameraTurn(turn.yawRad * (1 + gyroScale) + Math.toRadians(gyroDegPerS) * (toNs - fromNs) / 1e9 + late { it.gyroZ }, turn.pitchRad + late { it.gyroX }, turn.rollRad + late { it.gyroY })
    }

    /** ANDROPI_SIM_ROOMS=1: every drive knows what the ones before it saw. */
    val rememberRooms = System.getenv("ANDROPI_SIM_ROOMS") == "1"
    val rooms = RoomMemory(null)

    val camera: SimCamera = SimCamera(
        scope = scope,
        decoder = desktopLuma,
        onFrame = { f, i ->
            rates[f.timestampNs] = i
            tap.begin()
            pictureResult = null
            mapper.obstacles.roverSize = camera.roverSize
            pipeline.processFrame(f, i)
            if (rememberRooms) rooms.look(f, localizer.localPoseFlow.value, camera.geometry?.hfovDeg)?.let { mapper.obstacles.loadEarlier(it); println("ROOM recognised, ${it.size} spots") }
            tap.end(f, true, i, pictureResult, localizer.localPoseFlow.value, pipeline.lastMeasuredForwardSpeedMps)
        },
        onRestart = {
            rooms.leave(); places?.clear(); navigator.clearGoal(); navigator.losingSight.reset(); pipeline.reset(); localizer.resetOrigin(); mapper.clear(); geo = null; geoAtMs = 0L
        },
        onLog = { println("SIM $it") },
    )

    init {
        navigator.places = places
        pipeline.cameraGeometryProvider = { tap.camera(camera.geometry?.let { learned.applyTo(wrong(it)) }) }
        pipeline.commandedMotionProvider = { tap.command(sender.lastSentMotion) }
        pipeline.gyroTurnProvider = { from, to -> tap.turn(from, to, gyroTurn(from, to)) }
        pipeline.onGeometricResult = { geo = it; pictureResult = it; geoAtMs = System.currentTimeMillis() }
    }

    class Truth(val x: Double, val y: Double, val theta: Double, val collided: Boolean, val json: JsonObject)

    fun truth(): Truth {
        val c = URL("http://127.0.0.1:$httpPort/events").openConnection() as HttpURLConnection
        val line = c.inputStream.bufferedReader().use { r -> r.readLine() }.also { c.disconnect() }
        val j = Json.parseToJsonElement(line.removePrefix("data: ")).jsonObject
        val p = j["pose"]!!.jsonObject
        fun d(k: String) = p[k]!!.jsonPrimitive.double
        return Truth(d("x"), d("y"), d("theta"), j["collided"]!!.jsonPrimitive.content == "true", j)
    }

    fun action(body: String) {
        val c = URL("http://127.0.0.1:$httpPort/action").openConnection() as HttpURLConnection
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
            // Where it points now, as the app does.
            pose = localizer.localPoseFlow.value.let { it.turnedBy(camera.turnSince(it.timestampNs)) },
            spatialMap = mapper.spatialMap.snapshot(),
            mapSummary = mapper.mapStateFlow.value,
            geometryTrust = g?.geometryTrust ?: GeometryTrustLevel.UNTRUSTED,
            motionState = g?.motionState ?: MotionState.UNKNOWN,
            recommendedCorridor = g?.recommendedCorridor ?: RecommendedCorridor.CENTER,
            isKnownThingAhead = g?.isKnownThingAhead == true, isWayAheadUnmeasured = g?.isWayAheadUnmeasured == true, isStandingAllowance = g?.isStandingAllowance == true,
            isNothingToFollow = g?.isNothingToFollow == true && camera.state.value.visibility?.isDark == false,
            wallFeet = g?.wallFeet,
            wallFeetPose = g?.localPose,
            ttcResult = g?.ttcResult,
            visualConfidence = g?.motionConfidence ?: 0f,
            roverSize = camera.roverSize,
            timestampMs = if (g != null) camera.state.value.evidenceTimeMs(geoAtMs, now) else 0L,
        )
    }

    private var ticks = 0
    /** What the navigator saw last, with what it added to the map. */
    var lastWorld: NavigationWorldModel? = null
    /** How long the decisions of this drive took, in ms. */
    val tickMs = ArrayList<Float>()

    /** Short troubles of a real robot, made up here, that end by themselves: every so many seconds, so long. */
    enum class Trouble(val everyMs: Long, val lastsMs: Long) {
        /** No news from the rover. */
        lateNews(6_000, 1_300),
        /** One reading of the tilt sensor far off, as from a bump. */
        bump(5_000, 100),
        /** Something passes close to the lens: no picture to see by. */
        covered(7_000, 1_500),
    }

    @Volatile var troubles: Set<Trouble> = emptySet()
    var troubledSinceMs = 0L

    private fun has(t: Trouble, now: Long): Long? =
        if (t in troubles) ((now - troubledSinceMs) % t.everyMs - (t.everyMs - t.lastsMs)).takeIf { it >= 0 } else null

    suspend fun tick() {
        val now = System.currentTimeMillis()
        val up = manager.status.value.isConnected
        val rover = (if (up) manager.latestTelemetry else null)?.let { r -> has(Trouble.lateNews, now)?.let { r.copy(timestampMs = now - it - 100) } ?: r }
            ?.let { r -> if (has(Trouble.bump, now) != null) r.copy(chassisImuPitchDeg = 32f, chassisImuRollDeg = 0f) else r }
        val sim = camera.state.value
        navigator.losingSight.look(sim.visibility?.score, sim.visibility?.timestamp ?: 0L)
        val world = world(now).let { w ->
            if (navigator.activeGoal.value == null) w
            else navigator.losingSight.applyTo(w, sender.lastSentMotion?.let { LosingSight.isDrivingForward(it.linearMps, it.angularRadS) } == true, now)
        }
        calibration.distance.add(world.pose, rover?.ultrasonicFrontM)
        val inputs = RoverSafetyInputs.select(
            simulatorMode = manager.simulatorMode, hasGoal = navigator.activeGoal.value != null, worldModel = world,
            phone = sim.phoneState(now)?.let { p -> if (has(Trouble.bump, now) != null) p.copy(imu = p.imu?.copy(pitchDeg = 32f)) else p },
            visibilityScore = if (has(Trouble.covered, now) != null) 0.04f else sim.visibility?.score, rover = rover,
        )
        lastWorld = inputs.worldModel
        val beganNs = System.nanoTime()
        navigator.tick(inputs.worldModel, safety.evaluate(rover, inputs.phone, inputs.visibilityScore, up, now), up, now)
        tickMs += (System.nanoTime() - beganNs) / 1e6f
        val nav = navigator.stateMachine.snapshot.value
        if (recorder.isRecording) truth().let {
            recorder.tick(FlightTick(now, nav.state.name, x = it.x.toFloat(), y = it.y.toFloat(), yawDeg = Math.toDegrees(it.theta).toFloat(), askedV = 0f, askedW = 0f, sentV = 0f, sentW = 0f, connected = up, estop = false))
        }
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

/**
 * Run with ANDROPI_SIM_BENCH=<output file>, the simulator and its page open. Measures, judges nothing.
 * A scenario can name hard conditions of the simulator first: "blur+shake/box", also where the phone
 * sits: "h12+t15/goal" is 12 cm high and tilted 15 degrees down, "a11" 11 cm ahead of the wheels; "p75" sets the app's min PWM, "s50" half the shaking, "g10" a gyro 10 ms late,
 * "lateNews", "bump" and "covered" the troubles of [SimRig.Trouble]. ANDROPI_SIM_CAMERA_ONLY=1
 * breaks the ultrasonic sensor for the whole run. "room-door" drives to the goal of that room of the simulator,
 * "r2/room-house" twice round the whole house.
 */
class SimAutonomyBench {
    private companion object {
        val CONDITIONS = listOf("blur", "shake", "plainFloor", "dark", "person", "boMotors")
    }

    private val out = StringBuilder()
    private fun say(s: String) { out.appendLine(s); println(s) }
    private fun f(v: Number) = String.format(Locale.US, "%.2f", v.toDouble())

    @Test
    fun measure(): Unit = runBlocking {
        // Rust, where there is a library, from the first picture on.
        io.github.invinciblexray.andropi.vision.NativeVision.awaitComparison()
        io.github.invinciblexray.andropi.rust.NativeBrain.awaitComparison()
        io.github.invinciblexray.andropi.rust.NativeSplit.awaitComparison()
        io.github.invinciblexray.andropi.rust.NativeMemory.awaitComparison()
        io.github.invinciblexray.andropi.rust.NativeDecide.awaitComparison()
        io.github.invinciblexray.andropi.rust.NativeGate.awaitComparison()
        val file = System.getenv("ANDROPI_SIM_BENCH").orEmpty()
        assumeTrue("ANDROPI_SIM_BENCH not set", file.isNotEmpty())
        val scenarios = System.getenv("ANDROPI_SIM_SCENARIOS").orEmpty().ifEmpty { "still,forward,turn,goal,box" }.split(",")
        val cameraOnly = System.getenv("ANDROPI_SIM_CAMERA_ONLY") == "1"
        val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
        val rig = SimRig(System.getenv("ANDROPI_SIM_HOST") ?: "127.0.0.1", scope)
        try {
            rig.connect()
            rig.action("""{"action":"fault","id":"us_front","value":$cameraOnly}""")
            for (scenario in scenarios) {
                val wanted = scenario.substringBefore('/', "").split("+")
                for (id in CONDITIONS) rig.action("""{"action":"condition","id":"$id","value":false}""")
                fun number(key: Char) = wanted.firstNotNullOfOrNull { Regex("$key(-?\\d+)").matchEntire(it)?.groupValues?.get(1)?.toDouble() }
                rig.motorStart.setByHand = number('p')?.toInt() ?: RoverCommandSender.NO_DRIVE_MIN_PWM
                // "e2": told a tilt 2 degrees too small, "u10" told a height 10 % too great.
                rig.wrong = { it.copy(tiltTrimDeg = -(number('e') ?: 0.0).toFloat(), heightM = it.heightM * (1f + (number('u') ?: 0.0).toFloat() / 100)) }
                rig.action("""{"action":"mount","heightM":${(number('h') ?: 20.0) / 100},"pitchDeg":${number('t') ?: 0.0},"aheadM":${(number('a') ?: 2.0) / 100}}""")
                rig.action("""{"action":"shakeStrength","value":${(number('s') ?: 100.0) / 100}}""")
                rig.gyroLateMs = number('g') ?: 0.0
                rig.troubles = SimRig.Trouble.entries.filter { it.name in wanted }.toSet()
                val room = scenario.substringAfter('/').substringAfter("room-", "living")
                rig.action("""{"action":"room","id":"$room"}""")
                rig.reset()
                for (id in CONDITIONS) if (id in wanted) rig.action("""{"action":"condition","id":"$id","value":true}""")
                rig.troubledSinceMs = System.currentTimeMillis()
                repeat(5) { rig.tick() }
                say("=== $scenario")
                if (System.getenv("ANDROPI_SIM_RECORD") != null) rig.recorder.start("bench", scenario, simulated = true)
                val name = scenario.substringAfter('/')
                when (name) {
                    "still" -> drive(rig, 40, 0f, 0f)
                    "forward" -> drive(rig, 35, 0.25f, 0f)
                    "back" -> drive(rig, 35, -0.12f, 0f)
                    "turn" -> drive(rig, 40, 0f, 0.6f)
                    "arc" -> drive(rig, 40, 0.2f, 0.4f)
                    "goal" -> goal(rig, 1.5f, 0f)
                    "goalnear" -> goal(rig, 0.5f, 0f)
                    "goalside" -> goal(rig, 1.2f, 0.8f)
                    "box" -> { rig.action("""{"action":"dropBox"}"""); repeat(10) { rig.tick() }; goal(rig, 2.0f, 0f) }
                    "boxnear" -> goal(rig, 1.5f, 0f, dropBoxAfterM = 0.3) // the goal is right behind the box
                    "boxlate" -> goal(rig, 2.0f, 0f, dropBoxAfterM = 0.3)
                    "estop" -> stopTest(rig) { rig.navigator.triggerEmergencyStop() }
                    "nocamera" -> stopTest(rig) { rig.camera.configure(null) }
                    "nowifi" -> stopTest(rig) { rig.action("""{"action":"linkBlocked","value":true}""") }
                    "room-house" -> tour(rig, (number('r') ?: 1.0).toInt(), homeAfter = number('b')?.toInt())
                    "room-$room" -> {
                        val t = rig.truth()
                        val goal = t.json["world"]!!.jsonObject["goal"]!!.jsonObject
                        val dx = goal["x"]!!.jsonPrimitive.double - t.x
                        val dy = goal["y"]!!.jsonPrimitive.double - t.y
                        goal(rig, (dx * cos(t.theta) + dy * sin(t.theta)).toFloat(), (-dx * sin(t.theta) + dy * cos(t.theta)).toFloat(), limit = if (scenario.endsWith("pocket")) 1_200 else 600) // out of a closed room it has to look all the way round first
                    }
                    else -> error("unknown scenario $name")
                }
                if (rig.recorder.isRecording) File("${rig.recorder.state.value.file}.world.json").writeText(rig.truth().json["world"].toString())
                rig.recorder.stop()
                rig.recorder.awaitSaved()
                say("measured: tilt ${rig.localizer.motionEstimator.tiltLearner.tiltErrorDeg} degrees off, distance x${rig.calibration.distance.scale}, motors start at ${rig.motorStart.learned}")
                rig.rooms.save(rig.mapper.obstacles.lastingPositions(), 0L)
                say("RUST gate: ${io.github.invinciblexray.andropi.rust.NativeGate.problem ?: "in use"}, ${io.github.invinciblexray.andropi.rust.NativeGate.differences} differences, ${io.github.invinciblexray.andropi.rust.NativeGate.late} late; memory in Rust: ${rig.mapper.obstacles.isInRust}; refused: ${io.github.invinciblexray.andropi.rust.NativeBrain.refused} ways, ${io.github.invinciblexray.andropi.rust.NativeMemory.refused} memory, ${io.github.invinciblexray.andropi.rust.NativeDecide.refused} decisions")
                rig.calibration.onDriveEnd(rig.learned)?.let { rig.learned = it; say("LEARNED $it") }
            }
            for (id in CONDITIONS) rig.action("""{"action":"condition","id":"$id","value":false}""")
            rig.action("""{"action":"room","id":"living"}""")
            rig.action("""{"action":"mount","heightM":0.2,"pitchDeg":0,"aheadM":0.02}""")
            rig.action("""{"action":"shakeStrength","value":1}""")
            rig.action("""{"action":"fault","id":"us_front","value":false}""")
        } finally {
            File(file).writeText(out.toString())
            rig.camera.configure(null)
            rig.manager.close()
            scope.cancel()
        }
    }

    /**
     * ANDROPI_SIM_REPLAY=<folder>: runs the recorded drives again with this code. Compares the position
     * with the truth whenever the rover had been standing for half a second. The same pictures for every
     * version, whatever else the PC does meanwhile.
     */
    @Test
    fun replay() {
        val folder = System.getenv("ANDROPI_SIM_REPLAY").orEmpty()
        assumeTrue("ANDROPI_SIM_REPLAY not set", folder.isNotEmpty())
        for (file in File(folder).listFiles().orEmpty().filter { it.name.endsWith(".flight") }.sortedBy { it.name }) {
            val r = FlightReplay()
            // What if the app had been told another lens position or tilt? "_AHEAD" in metres, "_TILT" degrees too much.
            fun env(name: String) = System.getenv("ANDROPI_SIM_REPLAY_$name")?.toFloat()
            r.geometry = { it.copy(aheadM = env("AHEAD") ?: it.aheadM, tiltTrimDeg = env("TILT") ?: 0f) }
            // How much nearer the dropped box really is than the nearest remembered place of it.
            val world = File("$file.world.json").takeIf { it.exists() }?.let { Json.parseToJsonElement(it.readText()).jsonObject["obstacles"]!!.jsonArray.last().jsonObject }
            val tooFar = ArrayList<Double>()
            // ANDROPI_SIM_REPLAY_NEAR="25,28": what it remembered beside the rover in these seconds (ahead,left in cm), and what really stood there.
            val look = io.github.invinciblexray.andropi.nav.control.LookAround()
            val near = System.getenv("ANDROPI_SIM_REPLAY_NEAR")?.split(",")?.map { it.toDouble() }
            val things = if (near == null) emptyList() else Json.parseToJsonElement(File("$file.world.json").readText()).jsonObject["obstacles"]!!.jsonArray.map { it.jsonObject }
            r.onTick = { t, localizer, mapper ->
                val sec = (t.ms - r.ticks[0].ms) / 1000.0
                // ANDROPI_SIM_REPLAY_BODY=1: how often the outline of the rover stands over a cell never seen free.
                if (System.getenv("ANDROPI_SIM_REPLAY_BODY") == "1") {
                    val p = localizer.localPoseFlow.value
                    val a = Math.toRadians(p.yawDeg.toDouble())
                    val map = mapper.spatialMap
                    val over = listOf("front left" to Pair(0.11, 0.115), "front right" to Pair(0.11, -0.115), "front" to Pair(0.11, 0.0), "left" to Pair(0.0, 0.115), "right" to Pair(0.0, -0.115)).filter { (_, c) ->
                        val gx = Math.round((p.xM + c.first * cos(a) - c.second * sin(a)) / map.resolutionM).toInt() + map.gridWidth / 2
                        val gy = Math.round((p.yM + c.first * sin(a) + c.second * cos(a)) / map.resolutionM).toInt() + map.gridHeight / 2
                        map.cells[gx][gy].state != io.github.invinciblexray.andropi.mapping.MapCellState.FREE
                    }
                    println("  BODY %.1f %s".format(Locale.US, sec, over.joinToString(",") { it.first }))
                }
                // With a place of the simulator behind it ("0,60,1.6,1.4"): what it remembers within 25 cm of there.
                if (near != null && near.size > 3 && sec >= near[0] && sec <= near[1]) {
                    val first = r.ticks[0]
                    val a = Math.toRadians(first.yawDeg.toDouble())
                    fun there(all: List<Pair<Float, Float>>) = all.map { (x, y) -> Pair(first.x + x * cos(a) - y * sin(a), first.y + x * sin(a) + y * cos(a)) }
                        .filter { hypot(it.first - near[2], it.second - near[3]) < 0.25 }.joinToString(" ") { "%.2f,%.2f".format(Locale.US, it.first, it.second) }
                    val map = mapper.spatialMap.snapshot()
                    look.applyTo(NavigationWorldModel(localizer.localPoseFlow.value, map, wallFeet = r.lastSeen?.wallFeet, wallFeetPose = r.lastSeen?.localPose))
                    println("  THERE %.1f rover %.2f %.2f %.0f knows [%s] hidden [%s] feet [%s] ends [%s]".format(Locale.US, sec, t.x, t.y, t.yawDeg, there(map.obstaclePoints), there(map.hiddenPoints), there(map.wallFeet), there(map.wallEnds)))
                } else if (near != null && sec >= near[0] && sec <= near[1]) {
                    val p = localizer.localPoseFlow.value
                    fun body(x: Double, y: Double, px: Double, py: Double, yawDeg: Float): Pair<Double, Double> {
                        val a = Math.toRadians(yawDeg.toDouble())
                        return Pair((x - px) * cos(a) + (y - py) * sin(a), -(x - px) * sin(a) + (y - py) * cos(a))
                    }
                    fun cm(all: List<Pair<Double, Double>>) = all.filter { hypot(it.first, it.second) < 0.32 }.joinToString(" ") { "%.0f,%.0f".format(Locale.US, it.first * 100, it.second * 100) }
                    fun remembered(all: List<Pair<Float, Float>>) = cm(all.map { (x, y) -> body(x.toDouble(), y.toDouble(), p.xM.toDouble(), p.yM.toDouble(), p.yawDeg) })
                    val now = System.currentTimeMillis()
                    val real = things.flatMap { o ->
                        fun n(k: String) = o[k]?.jsonPrimitive?.double ?: 0.0
                        val a = if ("r" in o) n("r") else n("w") / 2; val b = if ("r" in o) n("r") else n("d") / 2
                        (0..20).flatMap { i -> val u = -1 + i / 10.0; listOf(Pair(u * a, b), Pair(u * a, -b), Pair(a, u * b), Pair(-a, u * b)) }.map { body(n("x") + it.first, n("y") + it.second, t.x.toDouble(), t.y.toDouble(), t.yawDeg) }
                    }.distinctBy { Pair(Math.round(it.first * 25), Math.round(it.second * 25)) }
                    println("  NEAR %.1f knows [%s] hidden [%s] real [%s]".format(Locale.US, sec, remembered(mapper.spatialMap.obstaclePoints), remembered(mapper.spatialMap.hiddenPoints), cm(real)))
                }
                fun d(k: String) = world!![k]!!.jsonPrimitive.double
                if (world != null && "w" in world) {
                    val dx = d("x") - t.x; val dy = d("y") - t.y
                    val real = hypot(maxOf(abs(dx) - d("w") / 2, 0.0), maxOf(abs(dy) - d("d") / 2, 0.0))
                    if (real < 0.35) {
                        // The box as the app must see it: same place seen from the rover, in the app's own map.
                        val p = localizer.localPoseFlow.value
                        val turn = Math.toRadians((p.yawDeg - t.yawDeg).toDouble())
                        val cx = p.xM + dx * cos(turn) - dy * sin(turn); val cy = p.yM + dx * sin(turn) + dy * cos(turn)
                        val near = mapper.obstacles.positions(p, System.currentTimeMillis()).filter { (x, y) -> hypot(x - cx, y - cy) < 0.32 }
                        near.minOfOrNull { (x, y) -> hypot(x - p.xM, y - p.yM) }?.let { tooFar.add(it - real) } ?: tooFar.add(0.5)
                    }
                }
            }
            // ANDROPI_SIM_REPLAY_TRUE=1: of the places near the rover it keeps clear of, how many centimetres each is from anything real.
            val off = ArrayList<Double>()
            if (System.getenv("ANDROPI_SIM_REPLAY_TRUE") == "1") {
                val all = Json.parseToJsonElement(File("$file.world.json").readText()).jsonObject["obstacles"]!!.jsonArray.map { it.jsonObject }
                r.onTick = { t, localizer, mapper ->
                    val p = localizer.localPoseFlow.value
                    val turn = Math.toRadians((t.yawDeg - p.yawDeg).toDouble())
                    for ((x, y) in mapper.spatialMap.hiddenPoints) {
                        val dx = (x - p.xM).toDouble(); val dy = (y - p.yM).toDouble()
                        if (hypot(dx, dy) > 0.30) continue
                        val wx = t.x + dx * cos(turn) - dy * sin(turn); val wy = t.y + dx * sin(turn) + dy * cos(turn)
                        off.add(all.minOf { o ->
                            fun n(k: String) = o[k]?.jsonPrimitive?.double ?: 0.0
                            if ("r" in o) hypot(wx - n("x"), wy - n("y")) - n("r")
                            else { val ax = abs(wx - n("x")) - n("w") / 2; val ay = abs(wy - n("y")) - n("d") / 2; hypot(maxOf(ax, 0.0), maxOf(ay, 0.0)) }
                        })
                    }
                }
            }
            file.inputStream().buffered().use { r.run(it) }
            if (off.isNotEmpty()) println("  HIDDEN near ${off.size}: within 3 cm of something real ${off.count { it <= 0.03 }}, 3-10 cm ${off.count { it > 0.03 && it <= 0.10 }}, further off ${off.count { it > 0.10 }}")
            // Every number of every picture, to compare two versions exactly.
            System.getenv("ANDROPI_SIM_REPLAY_DUMP")?.let { dump -> File("$dump.${file.name}.txt").writeText(r.rows.joinToString("\n") { it.pc.toString() }) }
            val first = r.ticks.firstOrNull() ?: continue
            val a = Math.toRadians(first.yawDeg.toDouble())
            val errors = ArrayList<Double>()
            for (i in 6 until r.ticks.size) {
                val t = r.ticks[i]
                val before = r.ticks[i - 6]
                if (r.rowsBefore[i] == 0 || hypot(t.x - before.x, t.y - before.y) > 0.002f) continue
                val app = r.since(r.rows[0].pc, r.rows[r.rowsBefore[i] - 1].pc)
                val dx = (t.x - first.x).toDouble(); val dy = (t.y - first.y).toDouble()
                errors.add(hypot(dx * cos(a) + dy * sin(a) - app.first, -dx * sin(a) + dy * cos(a) - app.second))
            }
            val last = r.ticks.last()
            // Between two standing moments: how much of the way was missed, and what vision said meanwhile.
            if (System.getenv("ANDROPI_SIM_REPLAY_DETAILS") != null) {
                var from = -1
                for (i in 6 until r.ticks.size) {
                    if (r.rowsBefore[i] == 0 || hypot(r.ticks[i].x - r.ticks[i - 6].x, r.ticks[i].y - r.ticks[i - 6].y) > 0.002f) continue
                    if (from >= 0) {
                        val p0 = r.ticks[from]; val p1 = r.ticks[i]
                        val rows = r.rows.subList(r.rowsBefore[from] - 1, r.rowsBefore[i])
                        val q0 = rows.first().pc; val q1 = rows.last().pc
                        val drove = hypot(p1.x - p0.x, p1.y - p0.y); val app = hypot(q1.x - q0.x, q1.y - q0.y)
                        if (abs(drove - app) > 0.008f) println("  drove ${f(drove)} app ${f(app)} m, turned ${f(p1.yawDeg - p0.yawDeg)}: " + rows.drop(1).joinToString(" ") { x -> "${x.pc.motion.take(4)}${x.pc.trust.take(1)}${x.pc.inliers}:${x.pc.speedMps?.let { v -> f(v) } ?: "-"}" })
                    }
                    from = i
                }
            }
            if (tooFar.isNotEmpty()) println("  BOX seems further off by: median ${f(tooFar.sorted()[tooFar.size / 2])} m, worst tenth ${f(tooFar.sorted()[tooFar.size * 9 / 10])} m (${tooFar.size} moments within 0.35 m)")
            println("  TILT the camera looks ${r.tiltErrorDeg?.let { f(it.toDouble()) } ?: "?"} degrees further down than told")
            println("REPLAY ${r.start?.phone} drove ${f(hypot(last.x - first.x, last.y - first.y))} m: error at the end ${f(errors.lastOrNull() ?: -1.0)} m, largest ${f(errors.maxOrNull() ?: -1.0)} m (${errors.size} moments standing, ${r.rows.size} pictures)")
        }
    }

    /**
     * ANDROPI_SIM_PLACES=<folder>: how alike the first picture of a drive and later ones are, by how far
     * off they were taken. Tells whether the start of a drive is mixed up with another place.
     */
    @Test
    fun places() {
        val folder = System.getenv("ANDROPI_SIM_PLACES").orEmpty()
        assumeTrue("ANDROPI_SIM_PLACES not set", folder.isNotEmpty())
        val starts = ArrayList<PlaceView>()
        val found = java.util.TreeMap<String, ArrayList<PlaceView.Match>>()
        for (file in File(folder).listFiles().orEmpty().filter { it.name.endsWith(".flight") }.sortedBy { it.name }) {
            var n = 0
            file.inputStream().buffered().use { input ->
                FlightFormat.read(input) { entry, jpeg ->
                    val f = entry.frame ?: return@read
                    val pose = f.result ?: return@read
                    if (n++ % 4 != 0) return@read
                    val y = java.nio.ByteBuffer.allocateDirect(f.w * f.h)
                    check(desktopLuma.decode(jpeg!!, f.w, f.h, y)); y.rewind()
                    val view = PlaceView.of(CameraFrame(f.seq, f.tNs, f.w, f.h, yBuffer = y), f.camera?.hfovDeg ?: 60f)!!
                    if (n == 1) starts.add(view)
                    val off = hypot(pose.x, pose.y)
                    val turned = abs(Math.IEEEremainder(pose.yawDeg.toDouble(), 360.0))
                    val key = (if (off < 0.05) "0-5 cm" else if (off < 0.15) "05-15 cm" else if (off < 0.4) "15-40 cm" else "40+ cm") + ", turned " +
                        (if (turned < 5) "0-5" else if (turned < 20) "05-20" else "20+")
                    for (start in starts) view.compare(start)?.let { found.getOrPut(key) { ArrayList() }.add(it) }
                }
            }
        }
        for ((key, m) in found) {
            val s = m.map { it.similarity }.sorted()
            println("PLACE $key: alike ${f(s.first())} .. ${f(s[s.size / 2])} .. ${f(s.last())}, taken for the start ${m.count { it.similarity >= RoomMemory.MIN_SIMILARITY }} of ${m.size}")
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
            "gate=${cmd?.action}:${cmd?.reasons?.firstOrNull()?.take(40)} nav=${nav.state}:${nav.reason.take(90)}${if (now.collided) " COLLIDED" else ""}"
    }

    /** Corners of the dropped box as seen from the rover (truth), ahead/left. */
    private fun boxAt(rig: SimRig, now: SimRig.Truth): String {
        val box = now.json["world"]!!.jsonObject["obstacles"]!!.jsonArray.last().jsonObject
        fun d(k: String) = box[k]!!.jsonPrimitive.double
        if ("w" !in box) return ""
        return "box=" + listOf(-1, 1).flatMap { a -> listOf(-1, 1).map { b -> a to b } }.joinToString(" ") { (a, b) ->
            val dx = d("x") + a * d("w") / 2 - now.x; val dy = d("y") + b * d("d") / 2 - now.y
            "${f(dx * cos(now.theta) + dy * sin(now.theta))}/${f(-dx * sin(now.theta) + dy * cos(now.theta))}"
        }
    }

    private fun remembered(rig: SimRig): String {
        val p = rig.localizer.localPoseFlow.value
        val a = Math.toRadians(p.yawDeg.toDouble())
        return rig.mapper.obstacles.positions(p, System.currentTimeMillis()).joinToString(" ") { (x, y) ->
            val dx = x - p.xM; val dy = y - p.yM
            "${f(dx * cos(a) + dy * sin(a))}/${f(-dx * sin(a) + dy * cos(a))}"
        }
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

    /** What the app believes stands around it (ahead/left of the rover, metres), and where it wants to go. */
    /** What keeps it from turning, from going back and from going on. */
    private fun noRoom(rig: SimRig): String {
        val w = rig.lastWorld ?: return "no room: no world"
        val room = io.github.invinciblexray.andropi.nav.safety.BodyRoom
        val m = w.spatialMap
        val near = listOf("thing" to m.obstaclePoints, "guess" to m.hiddenPoints, "wall" to m.wallFeet, "end" to m.wallEnds).flatMap { (n, all) ->
            all.map { Triple(n, it, room.gap(it.first, it.second, w.pose.xM, w.pose.yM, Math.toRadians(w.pose.yawDeg.toDouble()).toFloat(), w.roverSize)) }
        }.filter { it.third < 0.12f }.sortedBy { it.third }.take(5)
        return "no room: size ${w.roverSize.widthM} x ${w.roverSize.lengthM}, left ${if (room.turnTouches(0.6f, w)) "touches" else "free"}, right ${if (room.turnTouches(-0.6f, w)) "touches" else "free"}, " +
            "back ${room.isBackFree(w)}, ahead ${room.isAheadFree(w)}, corridor ${w.recommendedCorridor}, stood ${m.stood.size}, near ${near.joinToString { "${it.first} (${f(it.second.first)},${f(it.second.second)}) ${f(it.third)}" }}, looking ${rig.navigator.lastArbitratedCommand.value?.command?.source}"
    }

    private fun why(rig: SimRig): String {
        val world = rig.world()
        val p = world.pose
        val a = Math.toRadians(p.yawDeg.toDouble())
        fun body(x: Float, y: Float): Pair<Double, Double> {
            val dx = x - p.xM; val dy = y - p.yM
            return dx * cos(a) + dy * sin(a) to -dx * sin(a) + dy * cos(a)
        }
        fun show(points: List<Pair<Double, Double>>) = points.joinToString(" ") { "(${f(it.first)},${f(it.second)})" }
        val near = world.spatialMap.solidPoints.map { body(it.first, it.second) }.filter { hypot(it.first, it.second) < 1.0 }
        val path = rig.navigator.activePath.value
        val free = rig.geo?.freeSpace
        return "corridor=${world.recommendedCorridor} center=${free?.center} | remembered ${show(near)} | " +
            "path partial=${path?.isPartial} ${show(path?.waypoints.orEmpty().map { body(it.xM, it.yM) })}"
    }

    /** Round the whole house, from stop to stop. Every stop is told as seen from the start, so what the position has drifted shows as a miss. */
    private suspend fun tour(rig: SimRig, rounds: Int, homeAfter: Int?) {
        val start = rig.truth()
        val all = start.json["world"]!!.jsonObject["tour"]!!.jsonArray.map { it.jsonObject }.map { s ->
            val dx = s["x"]!!.jsonPrimitive.double - start.x
            val dy = s["y"]!!.jsonPrimitive.double - start.y
            Pair(dx * cos(start.theta) + dy * sin(start.theta), -dx * sin(start.theta) + dy * cos(start.theta))
        }
        // "b5/room-house": the first five stops, and then straight back to the start.
        val stops = homeAfter?.let { all.take(it) + Pair(0.0, 0.0) } ?: all
        /** The true place as seen from the start. */
        fun seen(t: SimRig.Truth): Triple<Double, Double, Double> {
            val dx = t.x - start.x
            val dy = t.y - start.y
            return Triple(dx * cos(start.theta) + dy * sin(start.theta), -dx * sin(start.theta) + dy * cos(start.theta), t.theta - start.theta)
        }
        val began = System.currentTimeMillis()
        var driven = 0.0
        var ticks = 0
        var standing = 0
        var slow = 0
        var stood = 0
        var hits = 0
        var nearest = Double.MAX_VALUE
        var arrived = 0
        var before = start
        var known = 0
        var last = 0.0
        for (leg in 0 until rounds * stops.size) {
            val (x, y) = stops[leg % stops.size]
            val (gx, gy) = rig.places?.where(x.toFloat(), y.toFloat(), 0) ?: Pair(x.toFloat(), y.toFloat())
            val result = rig.navigator.setGoal(LocalGoal(gx, gy), rig.world())
            if (!result.isValid) {
                say("LEG $leg not accepted: ${result.reason}")
                continue
            }
            var i = 0
            var moving = false
            while (rig.navigator.activeGoal.value != null && i < 900) {
                rig.tick(); i++; ticks++
                val now = rig.truth()
                driven += hypot(now.x - before.x, now.y - before.y)
                before = now
                if (now.collided) hits++
                nearest = minOf(nearest, gap(now))
                val moves = abs(now.json["v"]!!.jsonPrimitive.double) > 0.02 || abs(now.json["w"]!!.jsonPrimitive.double) > 0.1
                if (moving && !moves) stood++
                moving = moves
                if (!moves) standing++ else if (abs(now.json["v"]!!.jsonPrimitive.double) < 0.15) slow++
                rig.places?.timesKnown?.let { if (it != known) { known = it; say("KNOWN again, $it times, after ${f(driven)} m") } }
                if (i % 50 == 0) say(line(rig, start, i))
            }
            val nav = rig.navigator.stateMachine.snapshot.value
            val isThere = nav.state == NavigationState.GOAL_REACHED
            if (isThere) arrived++ else say("why: ${why(rig)}")
            rig.navigator.clearGoal()
            repeat(5) { rig.tick() }
            val app = rig.localizer.localPoseFlow.value
            val (tx, ty, turned) = seen(rig.truth())
            val yawError = Math.IEEEremainder(app.yawDeg - Math.toDegrees(turned), 360.0)
            last = hypot(tx - x, ty - y)
            say(
                "LEG $leg ${if (isThere) "arrived" else "NOT arrived (${nav.state}: ${nav.reason.take(80)})"} after ${f(driven)} m in ${i / 10} s: ${f(last)} m from the stop, " +
                    "position off ${f(hypot(app.xM - tx, app.yM - ty))} m ${f(yawError)} degrees, start believed at ${rig.places?.where(0f, 0f, 0)?.let { "(${f(it.first)}, ${f(it.second)})" }}, known $known",
            )
        }
        rig.tickMs.sorted().let { t -> if (t.isNotEmpty()) say("a decision took ${f(t[t.size / 2])} ms, one in 20 over ${f(t[t.size * 19 / 20])} ms, longest ${f(t.last())} ms") }
        say(
            "RESULT ${if (arrived == rounds * stops.size) "arrived" else "NOT arrived ($arrived of ${rounds * stops.size} stops)"} in ${f((System.currentTimeMillis() - began) / 1000.0)} s, ${f(last)} m from the goal, " +
                "nearest thing ${f(nearest)} m, ${if (hits == 0) "no hit" else "HIT for $hits ticks"}, $stood stops, stood ${standing * 100 / ticks.coerceAtLeast(1)} %, slow ${slow * 100 / ticks.coerceAtLeast(1)} %, ${f(driven)} m driven",
        )
    }

    /** Free space in metres between the outline of the rover and the nearest thing. */
    private fun gap(t: SimRig.Truth): Double = t.json["nearestM"]!!.jsonPrimitive.double

    private suspend fun goal(rig: SimRig, x: Float, y: Float, dropBoxAfterM: Double? = null, limit: Int = 450) {
        val start = rig.truth()
        val origin = rig.localizer.localPoseFlow.value
        val result = rig.navigator.setGoal(LocalGoal(origin.xM + x, origin.yM + y), rig.world())
        say("goal ($x, $y): accepted=${result.isValid} ${result.reason.orEmpty()}")
        if (!result.isValid) return
        var i = 0
        var hits = 0
        var stops = 0
        var standing = 0
        var slow = 0
        var moving = false
        var nearest = Double.MAX_VALUE
        var dropped = dropBoxAfterM == null
        val t0 = System.currentTimeMillis()
        // Distance driven but not counted by the app, by what the app thought it saw.
        val lost = HashMap<String, Double>()
        var besideStops = 0
        var backTicks = 0
        var noRoomTicks = 0
        var before = start
        var appBefore = origin
        while (rig.navigator.activeGoal.value != null && i < limit) {
            rig.tick(); i++
            val now = rig.truth()
            val app = rig.localizer.localPoseFlow.value
            val short = hypot(now.x - before.x, now.y - before.y) - hypot((app.xM - appBefore.xM).toDouble(), (app.yM - appBefore.yM).toDouble())
            lost.merge("${rig.geo?.motionState}/${if (rig.pipeline.lastMeasuredForwardSpeedMps == null) "unmeasured" else "measured"}", short, Double::plus)
            before = now; appBefore = app
            if (rig.navigator.lastSafetyVerdict.value?.reasons?.contains(NavigationSafetyGate.TOO_CLOSE_BESIDE) == true) besideStops++
            rig.navigator.stateMachine.snapshot.value.reason.let {
                if (it == AutonomousNavigator.BACKING_OFF) backTicks++ else if (it == NavigationSafetyGate.NO_ROOM_TO_TURN && noRoomTicks++ % 20 == 0) say(noRoom(rig))
            }
            if (now.collided) hits++
            nearest = minOf(nearest, gap(now))
            val moves = abs(now.json["v"]!!.jsonPrimitive.double) > 0.02 || abs(now.json["w"]!!.jsonPrimitive.double) > 0.1
            if (moving && !moves) stops++
            moving = moves
            if (!moves) standing++ else if (abs(now.json["v"]!!.jsonPrimitive.double) < 0.15) slow++
            if (!dropped && hypot(now.x - start.x, now.y - start.y) > dropBoxAfterM!!) {
                dropped = true
                rig.action("""{"action":"dropBox"}""")
            }
            if (i % 10 == 0) say(line(rig, start, i))
            if (dropped && dropBoxAfterM != null && gap(now) < 0.2) say("close ${f(gap(now))} m: ${boxAt(rig, now)} ${line(rig, start, i)} remembered (ahead/left)=${remembered(rig)}")
        }
        val seconds = (System.currentTimeMillis() - t0) / 1000.0
        // A goal also ends without arriving: E-stop, lost link, no measured progress.
        val nav = rig.navigator.stateMachine.snapshot.value
        val ended = if (nav.state == NavigationState.GOAL_REACHED) "arrived" else "NOT arrived (${nav.state}: ${nav.reason.take(90)})"
        if (nav.state != NavigationState.GOAL_REACHED) say("why: ${why(rig)}")
        rig.navigator.clearGoal()
        say("plain walls remembered: ${rig.lastWorld?.spatialMap?.wallFeet.orEmpty().joinToString(" ") { "(${f(it.first)},${f(it.second)})" }}")
        rig.tickMs.sorted().let { t -> if (t.isNotEmpty()) say("a decision took ${f(t[t.size / 2])} ms, one in 20 over ${f(t[t.size * 19 / 20])} ms, longest ${f(t.last())} ms") }
        repeat(8) { rig.tick() }
        say("end ${line(rig, start, i + 8)}")
        summary(rig, start, origin.xM, origin.yM, origin.yawDeg)
        say("lost distance: ${lost.entries.sortedByDescending { it.value }.joinToString { "${it.key} ${f(it.value)}" }}; ticks held beside something: $besideStops, going back: $backTicks, no room to turn: $noRoomTicks")
        val end = rig.truth()
        val c = cos(start.theta); val s = sin(start.theta)
        val miss = hypot(end.x - (start.x + x * c - y * s), end.y - (start.y + x * s + y * c))
        say(
            "RESULT $ended in ${f(seconds)} s, ${f(miss)} m from the goal, " +
                "nearest thing ${f(nearest)} m, ${if (hits > 0) "HIT ($hits ticks)" else "no hit"}, $stops stops, stood ${standing * 100 / maxOf(i, 1)} %, slow ${slow * 100 / maxOf(i, 1)} %",
        )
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
        if (rig.camera.run == null || !rig.camera.state.value.isStreaming()) { rig.camera.configure(null); rig.camera.configure(rig.host) }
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
