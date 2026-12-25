package io.github.invinciblexray.andropi.nav

import io.github.invinciblexray.andropi.bridge.BridgeTelemetry
import io.github.invinciblexray.andropi.bridge.LinkStatus
import io.github.invinciblexray.andropi.bridge.UsbSerialLink
import io.github.invinciblexray.andropi.control.safety.SafetyController
import io.github.invinciblexray.andropi.core.Availability
import io.github.invinciblexray.andropi.core.BridgeState
import io.github.invinciblexray.andropi.core.CameraRunState
import io.github.invinciblexray.andropi.core.CameraState
import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.ImuState
import io.github.invinciblexray.andropi.core.NodeStatus
import io.github.invinciblexray.andropi.core.AndroPiController
import io.github.invinciblexray.andropi.core.TrackedObject
import io.github.invinciblexray.andropi.esp32.transport.MockTransport
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.localization.VisualInertialLocalizer
import io.github.invinciblexray.andropi.mapping.LocalSpatialMapper
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.arbiter.CommandPriority
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.model.WorldObject
import io.github.invinciblexray.andropi.nav.safety.SafetyGateAction
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.sensors.VisibilityResult
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.GeometricVisionResult
import io.github.invinciblexray.andropi.vision.RegionalTtcResult
import io.github.invinciblexray.andropi.vision.SectorRisk
import io.github.invinciblexray.andropi.vision.SectorTtc
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.runBlocking
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import sun.misc.Unsafe

class AutonomousNavigationSafetyTest {

    companion object {
        private val unsafe: Unsafe by lazy {
            val f = Unsafe::class.java.getDeclaredField("theUnsafe")
            f.isAccessible = true
            f.get(null) as Unsafe
        }

        private fun setField(target: Any, name: String, value: Any?) {
            var clazz: Class<*>? = target.javaClass
            while (clazz != null) {
                try {
                    val field = clazz.getDeclaredField(name)
                    field.isAccessible = true
                    field.set(target, value)
                    return
                } catch (e: NoSuchFieldException) {
                    clazz = clazz.superclass
                }
            }
            throw NoSuchFieldException("Field $name not found on ${target.javaClass}")
        }

        private fun getField(target: Any, name: String): Any? {
            var clazz: Class<*>? = target.javaClass
            while (clazz != null) {
                try {
                    val field = clazz.getDeclaredField(name)
                    field.isAccessible = true
                    return field.get(target)
                } catch (e: NoSuchFieldException) {
                    clazz = clazz.superclass
                }
            }
            return null
        }
    }

    private lateinit var controller: AndroPiController
    private lateinit var testScope: CoroutineScope
    private lateinit var mockTransport: MockTransport
    private lateinit var statusFlow: MutableStateFlow<NodeStatus>
    private lateinit var bridgeStatusFlow: MutableStateFlow<LinkStatus>

    @Before
    fun setUp() = runBlocking {
        testScope = CoroutineScope(SupervisorJob() + Dispatchers.Default)
        mockTransport = MockTransport()
        mockTransport.open()

        controller = unsafe.allocateInstance(AndroPiController::class.java) as AndroPiController
        val bridge = unsafe.allocateInstance(UsbSerialLink::class.java) as UsbSerialLink
        bridgeStatusFlow = MutableStateFlow(LinkStatus.Connected("ESP32"))
        setField(bridge, "_status", bridgeStatusFlow)
        setField(bridge, "status", bridgeStatusFlow.asStateFlow())
        val linesFlow = MutableSharedFlow<String>()
        setField(bridge, "_lines", linesFlow)
        setField(bridge, "lines", linesFlow.asSharedFlow())

        statusFlow = MutableStateFlow(NodeStatus())
        val localizer = VisualInertialLocalizer()
        val spatialMapper = LocalSpatialMapper()
        val safetyController = SafetyController(mockTransport)
        val commandSender = RoverCommandSender(mockTransport, minCommandIntervalMs = 0L)
        val navigator = AutonomousNavigator(commandSender = commandSender)

        setField(controller, "scope", testScope)
        setField(controller, "_status", statusFlow)
        setField(controller, "_trackedObjects", MutableStateFlow<List<TrackedObject>>(emptyList()))
        setField(controller, "_worldModel", MutableStateFlow<NavigationWorldModel?>(null))
        setField(controller, "_semanticObjects", MutableStateFlow<List<WorldObject>>(emptyList()))
        setField(controller, "bridge", bridge)
        setField(controller, "localizer", localizer)
        setField(controller, "spatialMapper", spatialMapper)
        setField(controller, "safetyController", safetyController)
        setField(controller, "commandSender", commandSender)
        setField(controller, "navigator", navigator)
        // Fields an Unsafe-allocated controller does not initialise on its own:
        setField(controller, "sensorRegistry", io.github.invinciblexray.andropi.robot.sensors.SensorRegistry())
    }

    @After
    fun tearDown() {
        (getField(controller, "navJob") as? Job)?.cancel()
        testScope.cancel()
    }

    private fun createVisibility(score: Float): VisibilityResult {
        return VisibilityResult(
            score = score,
            contrast = 0.5f,
            sharpness = 0.5f,
            dynamicRange = 0.5f,
            brightness = 0.5f,
            width = 640,
            height = 360,
            timestamp = System.currentTimeMillis(),
        )
    }

    private fun setTrustedVisionAndGoal() {
        // C1: the world model is stamped with the vision result's own time (fresh here).
        setField(controller, "latestGeoResultAtMs", System.currentTimeMillis())
        setField(
            controller,
            "latestGeoResult",
            GeometricVisionResult(
                detectedFeaturesCount = 100,
                trackedFeaturesCount = 90,
                validFlowCount = 85,
                foeX = 320f,
                foeY = 180f,
                isDivergent = true,
                foeConfidence = 0.9f,
                ttcResult = RegionalTtcResult(
                    left = SectorTtc("LEFT", 5.0f, 5.0f, SectorRisk.SAFE, 20),
                    center = SectorTtc("CENTER", 5.0f, 5.0f, SectorRisk.SAFE, 45),
                    right = SectorTtc("RIGHT", 5.0f, 5.0f, SectorRisk.SAFE, 20),
                ),
                processingTimeMs = 15L,
                geometryTrust = GeometryTrustLevel.TRUSTED,
                recommendedCorridor = io.github.invinciblexray.andropi.vision.RecommendedCorridor.CENTER,
            )
        )

        val map = controller.spatialMapper.spatialMap
        for (gx in 10..22) {
            for (gy in 10..14) {
                map.cells[gx][gy].state = MapCellState.FREE
                map.cells[gx][gy].confidence = 0.95f
            }
        }

        val worldModel = NavigationWorldModel(
            pose = LocalPose(xM = 0.0f, yM = 0.0f, yawDeg = 0.0f, trackingState = TrackingQuality.TRACKING),
            spatialMap = map,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            timestampMs = System.currentTimeMillis(),
        )
        val goalRes = controller.navigator.setGoal(LocalGoal(targetX = 1.0f, targetY = 0.0f), worldModel)
        assertTrue("Goal setup must be valid", goalRes.isValid)
    }

    /** The first decision can take longer than usual on a busy PC; what it must be stays the same. */
    private suspend fun awaitVerdict() {
        kotlinx.coroutines.withTimeoutOrNull(5_000L) { while (controller.navigator.lastSafetyVerdict.value == null) delay(10L) }
        delay(250L)
    }

    private fun triggerNavigationLoop() {
        val method = AndroPiController::class.java.getDeclaredMethod("startNavigationLoop")
        method.isAccessible = true
        method.invoke(controller)
    }

    @Test
    fun excessiveTilt_duringAutonomousNavigation_forcesStopCommand() = runBlocking {
        setTrustedVisionAndGoal()

        // Falling over: 45° pitch. A smaller tilt must last for some readings first, see GradedStopTest.
        statusFlow.value = NodeStatus(
            running = true,
            imu = ImuState(
                availability = Availability.AVAILABLE,
                reading = ImuReading(pitchDeg = 45.0f, rollDeg = 4.0f, isAvailable = true),
            ),
            bridge = BridgeState(status = LinkStatus.Connected("ESP32")),
            camera = CameraState(
                availability = Availability.AVAILABLE,
                runState = CameraRunState.ACTIVE,
                visibility = createVisibility(0.85f),
            ),
        )

        triggerNavigationLoop()
        awaitVerdict()

        val verdict = controller.navigator.lastSafetyVerdict.value
        val arbitrated = controller.navigator.lastArbitratedCommand.value
        assertNotNull("Navigation safety verdict must be produced", verdict)
        assertNotNull("Arbitrated command must be produced", arbitrated)

        // Behavioral invariant: Excessive tilt must block autonomous motion and force EMERGENCY_STOP (0.0 m/s)
        assertEquals(CommandPriority.PRIORITY_2_SAFETY_FAULT, arbitrated!!.activePriority)
        assertEquals(SafetyGateAction.ESTOP, verdict!!.action)
        assertTrue("Final command must be emergency stop", verdict.safeCommand.emergencyStop)
        assertEquals(0.0f, verdict.safeCommand.linearVelocityMps, 0.001f)
        kotlinx.coroutines.withTimeoutOrNull(5_000L) { while (mockTransport.sentRawLines.toList().none { it.contains("EMERGENCY_STOP") }) delay(10L) }
        assertTrue(
            "Wire command transmitted to ESP32 must be EMERGENCY_STOP, but was: ${mockTransport.sentRawLines}",
            mockTransport.sentRawLines.any { it.contains("EMERGENCY_STOP") }
        )
    }

    @Test
    fun criticalObstacleProximity_duringAutonomousNavigation_forcesStopCommand() = runBlocking {
        setTrustedVisionAndGoal()

        // Critical obstacle on ESP32 ultrasonic: 0.25m (< 0.50m eStopDistanceM threshold)
        statusFlow.value = NodeStatus(
            running = true,
            imu = ImuState(
                availability = Availability.AVAILABLE,
                reading = ImuReading(pitchDeg = 2.0f, rollDeg = 1.0f, isAvailable = true),
            ),
            bridge = BridgeState(
                status = LinkStatus.Connected("ESP32"),
                telemetry = BridgeTelemetry(ultrasonicFront = 0.25f, timestamp = System.currentTimeMillis()),
            ),
            camera = CameraState(
                availability = Availability.AVAILABLE,
                runState = CameraRunState.ACTIVE,
                visibility = createVisibility(0.85f),
            ),
        )

        triggerNavigationLoop()
        awaitVerdict()

        val verdict = controller.navigator.lastSafetyVerdict.value
        val arbitrated = controller.navigator.lastArbitratedCommand.value
        assertNotNull("Navigation safety verdict must be produced", verdict)
        assertNotNull("Arbitrated command must be produced", arbitrated)

        // C6: a close front obstacle blocks FORWARD motion (gate STOP, v = 0) instead of latching
        // an E-stop, so reversing / turning away stays possible.
        assertTrue(arbitrated!!.activePriority != CommandPriority.PRIORITY_2_SAFETY_FAULT)
        assertEquals(SafetyGateAction.STOP, verdict!!.action)
        assertFalse("Must not be an emergency stop latch", verdict.safeCommand.emergencyStop)
        assertTrue(verdict.safeCommand.linearVelocityMps <= 0.0f)
        assertFalse(
            "No EMERGENCY_STOP may be sent for a proximity block, but was: ${mockTransport.sentRawLines}",
            mockTransport.sentRawLines.any { it.contains("EMERGENCY_STOP") }
        )
    }

    @Test
    fun zeroVisibility_duringAutonomousNavigation_forcesStopCommand() = runBlocking {
        setTrustedVisionAndGoal()

        // Atmospheric visibility blinded: 0.03 (< 0.10 minVisibilityScore threshold)
        statusFlow.value = NodeStatus(
            running = true,
            imu = ImuState(
                availability = Availability.AVAILABLE,
                reading = ImuReading(pitchDeg = 2.0f, rollDeg = 1.0f, isAvailable = true),
            ),
            bridge = BridgeState(status = LinkStatus.Connected("ESP32")),
            camera = CameraState(
                availability = Availability.AVAILABLE,
                runState = CameraRunState.ACTIVE,
                visibility = createVisibility(0.03f),
            ),
        )

        triggerNavigationLoop()
        awaitVerdict()
        // At once: no motion at all, but one unclear picture is not an emergency yet.
        val first = controller.navigator.lastSafetyVerdict.value!!
        assertEquals(SafetyGateAction.STOP, first.action)
        assertEquals(0.0f, first.safeCommand.linearVelocityMps, 0.0f)
        assertEquals(0.0f, first.safeCommand.angularVelocityRadS, 0.0f)
        assertNotNull("the goal stays for now", controller.navigator.activeGoal.value)
        delay(3_100L)
        kotlinx.coroutines.withTimeoutOrNull(3_000L) { while (mockTransport.sentRawLines.toList().none { it.contains("EMERGENCY_STOP") }) delay(20L) }

        val verdict = controller.navigator.lastSafetyVerdict.value
        val arbitrated = controller.navigator.lastArbitratedCommand.value
        assertNotNull("Navigation safety verdict must be produced", verdict)
        assertNotNull("Arbitrated command must be produced", arbitrated)

        assertEquals(CommandPriority.PRIORITY_2_SAFETY_FAULT, arbitrated!!.activePriority)
        assertEquals(SafetyGateAction.ESTOP, verdict!!.action)
        assertTrue("Final command must be emergency stop", verdict.safeCommand.emergencyStop)
        assertEquals(0.0f, verdict.safeCommand.linearVelocityMps, 0.001f)
        assertTrue(
            "Wire command transmitted to ESP32 must be EMERGENCY_STOP, but was: ${mockTransport.sentRawLines}",
            mockTransport.sentRawLines.any { it.contains("EMERGENCY_STOP") }
        )
    }

    @Test
    fun transportDisconnect_clearsManualCommand_andTransitionsToLinkLost(): Unit = runBlocking {
        val navigator = controller.navigator
        navigator.setManualCommand(io.github.invinciblexray.andropi.core.model.MotionCommand(linearVelocityMps = 0.5f))
        navigator.onTransportDisconnected()

        assertEquals(io.github.invinciblexray.andropi.nav.state.NavigationState.LINK_LOST, navigator.stateMachine.currentState)

        // Simulate tick while disconnected
        val now = System.currentTimeMillis()
        val dummyModel = NavigationWorldModel(
            pose = LocalPose.ORIGIN,
            spatialMap = io.github.invinciblexray.andropi.mapping.LocalSpatialMap(),
            geometryTrust = GeometryTrustLevel.TRUSTED,
            timestampMs = now,
        )
        navigator.tick(dummyModel, safetyState = io.github.invinciblexray.andropi.core.model.SafetyState.NOMINAL, isTransportConnected = false, nowMs = now)
        assertEquals(io.github.invinciblexray.andropi.nav.state.NavigationState.LINK_LOST, navigator.stateMachine.currentState)

        // When link reconnects, state must transition to safe stationary state (READY/IDLE, not resuming 0.5 m/s motion)
        val arbitrated = navigator.tick(dummyModel, safetyState = io.github.invinciblexray.andropi.core.model.SafetyState.NOMINAL, isTransportConnected = true, nowMs = now + 100L)
        assertTrue(
            navigator.stateMachine.currentState == io.github.invinciblexray.andropi.nav.state.NavigationState.READY ||
            navigator.stateMachine.currentState == io.github.invinciblexray.andropi.nav.state.NavigationState.IDLE
        )
        assertEquals(0.0f, arbitrated.command.linearVelocityMps, 0.001f)
    }
}

