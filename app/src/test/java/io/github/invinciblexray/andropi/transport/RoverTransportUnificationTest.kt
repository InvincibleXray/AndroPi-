package io.github.invinciblexray.andropi.transport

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
import io.github.invinciblexray.andropi.core.model.Esp32SensorState
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.SafetyLevel
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.localization.VisualInertialLocalizer
import io.github.invinciblexray.andropi.mapping.LocalSpatialMapper
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.AutonomousNavigator
import io.github.invinciblexray.andropi.nav.arbiter.CommandPriority
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.model.WorldObject
import io.github.invinciblexray.andropi.nav.safety.SafetyGateAction
import io.github.invinciblexray.andropi.nav.transport.RoverCommandSender
import io.github.invinciblexray.andropi.robot.transport.ActiveTransportState
import io.github.invinciblexray.andropi.robot.transport.RobotTransport
import io.github.invinciblexray.andropi.robot.transport.RoverTransportManager
import io.github.invinciblexray.andropi.robot.transport.TransportStatus
import io.github.invinciblexray.andropi.robot.transport.TransportType
import io.github.invinciblexray.andropi.sensors.VisibilityResult
import io.github.invinciblexray.andropi.vision.GeometricVisionResult
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.RecommendedCorridor
import io.github.invinciblexray.andropi.vision.RegionalTtcResult
import io.github.invinciblexray.andropi.vision.SectorRisk
import io.github.invinciblexray.andropi.vision.SectorTtc
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.first
import kotlinx.coroutines.runBlocking
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import sun.misc.Unsafe

class FakeMediumTransport(
    override val name: String,
    override val type: TransportType,
) : RobotTransport {
    private val _status = MutableStateFlow<TransportStatus>(TransportStatus.Disconnected)
    override val status: StateFlow<TransportStatus> = _status.asStateFlow()

    private val _rawLines = MutableSharedFlow<String>(extraBufferCapacity = 64)
    override val rawLines: Flow<String> = _rawLines.asSharedFlow()

    private val _telemetry = MutableSharedFlow<Esp32SensorState>(replay = 1, extraBufferCapacity = 64)
    override val telemetry: Flow<Esp32SensorState> = _telemetry.asSharedFlow()

    val sentCommands = mutableListOf<MotionCommand>()
    val sentRawLines = mutableListOf<String>()
    var openResult = true

    override suspend fun open(): Boolean {
        if (openResult) {
            _status.value = TransportStatus.Connected(name)
            return true
        }
        _status.value = TransportStatus.Disconnected
        return false
    }

    fun setConnected(endpoint: String = name) {
        _status.value = TransportStatus.Connected(endpoint)
    }

    fun setDisconnected() {
        _status.value = TransportStatus.Disconnected
    }

    override suspend fun sendCommand(command: MotionCommand): Boolean {
        if (!_status.value.isConnected) return false
        sentCommands.add(command)
        return true
    }

    override suspend fun sendRaw(line: String): Boolean {
        if (!_status.value.isConnected) return false
        sentRawLines.add(line)
        return true
    }

    suspend fun emitRawLine(line: String) {
        _rawLines.emit(line)
    }

    suspend fun emitTelemetry(state: Esp32SensorState) {
        _telemetry.emit(state)
    }

    override fun close() {
        _status.value = TransportStatus.Disconnected
    }
}

class RoverTransportUnificationTest {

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

    private lateinit var testScope: CoroutineScope
    private lateinit var usbFake: FakeMediumTransport
    private lateinit var wifiFake: FakeMediumTransport
    private lateinit var manager: RoverTransportManager

    @Before
    fun setUp() {
        testScope = CoroutineScope(SupervisorJob() + Dispatchers.Default)
        usbFake = FakeMediumTransport("ESP32 USB-OTG", TransportType.USB)
        wifiFake = FakeMediumTransport("ESP32 Wi-Fi Fallback", TransportType.WIFI)
        manager = RoverTransportManager(usbTransport = usbFake, wifiTransport = wifiFake, scope = testScope)
    }

    @After
    fun tearDown() {
        testScope.cancel()
    }

    @Test
    fun usbConnected_prefersUsbOverWifi_andRoutesCommandsExclusivelyToUsb(): Unit = runBlocking {
        usbFake.setConnected("USB-Serial-0")
        wifiFake.setConnected("192.168.4.1:8080")
        manager.reconcileActiveTransport()

        assertEquals(ActiveTransportState.USB_ACTIVE, manager.activeState.value)
        assertEquals(TransportType.USB, manager.type)
        assertTrue(manager.status.value.isConnected)

        val sender = RoverCommandSender(manager, minCommandIntervalMs = 0L)
        val sent = sender.sendCommand(MotionCommand(linearVelocityMps = 0.3f), force = true)
        assertTrue(sent)

        assertTrue("Commands must be delivered to USB when USB is connected", usbFake.sentRawLines.isNotEmpty())
        assertTrue("Wi-Fi must NOT receive duplicate commands while USB is active", wifiFake.sentRawLines.isEmpty())
    }

    @Test
    fun usbDisconnected_failsOverToWifi_andNeitherAvailableEntersSafeDisconnectedState(): Unit = runBlocking {
        usbFake.setDisconnected()
        wifiFake.setConnected("192.168.4.1:8080")
        manager.reconcileActiveTransport()

        assertEquals(ActiveTransportState.WIFI_ACTIVE, manager.activeState.value)
        assertEquals(TransportType.WIFI, manager.type)
        assertTrue(manager.status.value.isConnected)

        val sender = RoverCommandSender(manager, minCommandIntervalMs = 0L)
        assertTrue(sender.sendCommand(MotionCommand(linearVelocityMps = 0.25f), force = true))
        assertTrue("Commands must route to Wi-Fi fallback when USB is unavailable", wifiFake.sentRawLines.isNotEmpty())
        assertTrue("Disconnected USB must not receive commands", usbFake.sentRawLines.isEmpty())

        // Now disconnect Wi-Fi as well -> neither transport available
        wifiFake.setDisconnected()
        manager.reconcileActiveTransport()

        assertEquals(ActiveTransportState.DISCONNECTED, manager.activeState.value)
        assertFalse(manager.status.value.isConnected)
        assertFalse("Disconnected transport manager must reject motion commands", sender.sendCommand(MotionCommand(linearVelocityMps = 0.25f), force = true))

        val safetyController = SafetyController(manager)
        val verdict = safetyController.evaluate(
            esp32 = null,
            phone = null,
            visibilityScore = 0.9f,
            isTransportConnected = manager.status.value.isConnected,
        )
        assertEquals(SafetyLevel.EMERGENCY_STOP, verdict.level)
        assertTrue(verdict.isEmergencyStop)
    }

    @Test
    fun usbReconnects_switchesFromWifiBackToPreferredUsb_andSendsSafeStop(): Unit = runBlocking {
        usbFake.setDisconnected()
        wifiFake.setConnected("192.168.4.1:8080")
        manager.reconcileActiveTransport()
        assertEquals(ActiveTransportState.WIFI_ACTIVE, manager.activeState.value)

        // USB plugs back in -> must preempt Wi-Fi and become active
        usbFake.setConnected("USB-Serial-0")
        manager.reconcileActiveTransport()
        delay(50L)

        assertEquals(ActiveTransportState.USB_ACTIVE, manager.activeState.value)
        assertEquals(TransportType.USB, manager.type)
        assertTrue(
            "Transitioning transport must send safe STOP to prevent stale motion carry-over",
            wifiFake.sentRawLines.any { it.contains("\"STOP\"") } || usbFake.sentRawLines.any { it.contains("\"STOP\"") }
        )
    }

    @Test
    fun controller_whenUsbSerialLinkIsNoDevice_usesActiveWifiTransportForNavigationAndSafety(): Unit = runBlocking {
        val controller = unsafe.allocateInstance(AndroPiController::class.java) as AndroPiController
        val bridge = unsafe.allocateInstance(UsbSerialLink::class.java) as UsbSerialLink

        // Physical USB cable is NOT attached (NoDevice), while Wi-Fi fallback transport IS connected
        val bridgeStatusFlow = MutableStateFlow<LinkStatus>(LinkStatus.NoDevice)
        setField(bridge, "_status", bridgeStatusFlow)
        setField(bridge, "status", bridgeStatusFlow.asStateFlow())
        val bridgeLinesFlow = MutableSharedFlow<String>()
        setField(bridge, "_lines", bridgeLinesFlow)
        setField(bridge, "lines", bridgeLinesFlow.asSharedFlow())

        usbFake.setDisconnected()
        wifiFake.setConnected("192.168.4.1:8080")
        manager.reconcileActiveTransport()

        val statusFlow = MutableStateFlow(
            NodeStatus(
                running = true,
                imu = ImuState(
                    availability = Availability.AVAILABLE,
                    reading = ImuReading(pitchDeg = 1.0f, rollDeg = 1.0f, isAvailable = true),
                ),
                bridge = BridgeState(status = LinkStatus.NoDevice),
                camera = CameraState(
                    availability = Availability.AVAILABLE,
                    runState = CameraRunState.ACTIVE,
                    visibility = VisibilityResult(0.85f, 0.5f, 0.5f, 0.5f, 0.5f, 640, 360, System.currentTimeMillis()),
                ),
            )
        )

        val localizer = VisualInertialLocalizer()
        val poseFlow = MutableStateFlow(LocalPose(xM = 0.0f, yM = 0.0f, yawDeg = 0.0f, trackingState = TrackingQuality.TRACKING))
        setField(localizer, "_localPoseFlow", poseFlow)
        setField(localizer, "localPoseFlow", poseFlow.asStateFlow())
        val spatialMapper = LocalSpatialMapper()
        val safetyController = SafetyController(manager)
        val commandSender = RoverCommandSender(manager, minCommandIntervalMs = 0L)
        val navigator = AutonomousNavigator(commandSender = commandSender)

        setField(controller, "scope", testScope)
        setField(controller, "_status", statusFlow)
        setField(controller, "_trackedObjects", MutableStateFlow<List<TrackedObject>>(emptyList()))
        setField(controller, "_worldModel", MutableStateFlow<NavigationWorldModel?>(null))
        setField(controller, "_semanticObjects", MutableStateFlow<List<WorldObject>>(emptyList()))
        setField(controller, "bridge", bridge)
        runCatching { setField(controller, "transport", manager) }
        setField(controller, "localizer", localizer)
        setField(controller, "spatialMapper", spatialMapper)
        setField(controller, "safetyController", safetyController)
        setField(controller, "commandSender", commandSender)
        setField(controller, "navigator", navigator)
        setField(controller, "sensorRegistry", io.github.invinciblexray.andropi.robot.sensors.SensorRegistry())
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
                recommendedCorridor = RecommendedCorridor.CENTER,
            )
        )

        val map = spatialMapper.spatialMap
        for (column in map.cells) {
            for (cell in column.filter { it.mapXM in -0.5f..2.5f && it.mapYM in -0.5f..0.5f }) {
                cell.state = MapCellState.FREE
                cell.confidence = 0.95f
            }
        }
        val worldModel = NavigationWorldModel(
            pose = LocalPose(xM = 0.0f, yM = 0.0f, yawDeg = 0.0f, trackingState = TrackingQuality.TRACKING),
            spatialMap = map,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            timestampMs = System.currentTimeMillis(),
        )
        assertTrue(navigator.setGoal(LocalGoal(targetX = 1.0f, targetY = 0.0f), worldModel).isValid)

        val method = AndroPiController::class.java.getDeclaredMethod("startNavigationLoop")
        method.isAccessible = true
        method.invoke(controller)
        kotlinx.coroutines.withTimeoutOrNull(5_000L) { while (wifiFake.sentRawLines.toList().none { it.contains("\"DRIVE\"") }) delay(10L) }

        val arbitrated = navigator.lastArbitratedCommand.value
        assertNotNull(arbitrated)
        // Because Wi-Fi transport is connected via RoverTransportManager, AndroPiController MUST NOT
        // treat the rover as PRIORITY_1_TRANSPORT_DISCONNECTED just because UsbSerialLink is NoDevice!
        assertEquals(CommandPriority.PRIORITY_7_AUTONOMOUS_MOTION, arbitrated!!.activePriority)
        assertTrue(
            "Autonomous motion commands must be delivered over the active Wi-Fi fallback transport",
            // F5: RoverCommandSender sends motion as a continuous DRIVE frame (legacy names kept for old paths).
            wifiFake.sentRawLines.any { it.contains("\"DRIVE\"") || it.contains("MOVE_FORWARD") || it.contains("SET_SPEED") }
        )

        // Now emit critical obstacle telemetry on the active Wi-Fi transport (0.20m < 0.50m critical range)
        wifiFake.emitTelemetry(
            Esp32SensorState(
                ultrasonicFrontM = 0.20f,
                timestampMs = System.currentTimeMillis(),
            )
        )
        kotlinx.coroutines.withTimeoutOrNull(5_000L) { while (navigator.lastSafetyVerdict.value?.action != SafetyGateAction.STOP) delay(10L) }
        delay(250L)

        // C6: the close front obstacle (from the Wi-Fi transport) must stop FORWARD motion. It is
        // no longer an E-stop latch (that blocked reversing away = deadlock).
        val blockedVerdict = navigator.lastSafetyVerdict.value
        assertNotNull(blockedVerdict)
        assertEquals(SafetyGateAction.STOP, blockedVerdict!!.action)
        assertTrue(blockedVerdict.safeCommand.linearVelocityMps <= 0.0f)
        assertFalse(blockedVerdict.safeCommand.emergencyStop)
        val lastMotion = wifiFake.sentRawLines.lastOrNull { it.contains("\"DRIVE\"") || it.contains("\"STOP\"") }
        assertNotNull(lastMotion)
        assertFalse(
            "Last motion frame must not drive forward: $lastMotion",
            Regex("\"v\":0\\.[0-9]*[1-9]").containsMatchIn(lastMotion!!),
        )

        (getField(controller, "navJob") as? Job)?.cancel()
    }

    @Test
    fun transportDisconnect_duringAutonomousAndManualModes_enforcesPriority1DisconnectedStop(): Unit = runBlocking {
        usbFake.setConnected("USB-Serial-0")
        wifiFake.setDisconnected()
        manager.reconcileActiveTransport()

        val sender = RoverCommandSender(manager, minCommandIntervalMs = 0L)
        val navigator = AutonomousNavigator(commandSender = sender)
        val map = io.github.invinciblexray.andropi.mapping.LocalSpatialMap()
        for (column in map.cells) {
            for (cell in column.filter { it.mapXM in -0.5f..2.5f && it.mapYM in -0.5f..0.5f }) {
                cell.state = MapCellState.FREE
                cell.confidence = 0.95f
            }
        }
        val worldModel = NavigationWorldModel(
            pose = LocalPose(xM = 0.0f, yM = 0.0f, yawDeg = 0.0f, trackingState = TrackingQuality.TRACKING),
            spatialMap = map,
            geometryTrust = GeometryTrustLevel.TRUSTED,
            timestampMs = System.currentTimeMillis(),
        )
        navigator.setGoal(LocalGoal(targetX = 1.0f, targetY = 0.0f), worldModel)

        // 1. Active USB during autonomous mode -> moves forward
        val moving = navigator.tick(
            worldModel = worldModel,
            safetyState = io.github.invinciblexray.andropi.core.model.SafetyState.NOMINAL,
            isTransportConnected = manager.status.value.isConnected,
        )
        assertEquals(CommandPriority.PRIORITY_7_AUTONOMOUS_MOTION, moving.activePriority)

        // 2. USB disconnects during autonomous mode (no Wi-Fi available) -> PRIORITY_3_COMMUNICATION_FAILURE
        usbFake.setDisconnected()
        manager.reconcileActiveTransport()
        val autoDisconnected = navigator.tick(
            worldModel = worldModel,
            safetyState = io.github.invinciblexray.andropi.core.model.SafetyState.NOMINAL,
            isTransportConnected = manager.status.value.isConnected,
        )
        assertEquals(CommandPriority.PRIORITY_3_COMMUNICATION_FAILURE, autoDisconnected.activePriority)
        assertEquals(0.0f, autoDisconnected.command.linearVelocityMps, 0.001f)

        // 3. Manual mode command while transport disconnected -> blocked by PRIORITY_3_COMMUNICATION_FAILURE
        navigator.setManualCommand(MotionCommand(linearVelocityMps = 0.4f, source = "OPERATOR_MANUAL"))
        val manualDisconnected = navigator.tick(
            worldModel = worldModel,
            safetyState = io.github.invinciblexray.andropi.core.model.SafetyState.NOMINAL,
            isTransportConnected = manager.status.value.isConnected,
        )
        assertEquals(CommandPriority.PRIORITY_3_COMMUNICATION_FAILURE, manualDisconnected.activePriority)
        assertEquals(0.0f, manualDisconnected.command.linearVelocityMps, 0.001f)
    }

    @Test
    fun staleTelemetryPurged_onTransportSwitchOrDisconnect_andEmergencyStopRetainsHighestPriority(): Unit = runBlocking {
        usbFake.setConnected("USB-Serial-0")
        wifiFake.setConnected("192.168.4.1:8080")
        manager.reconcileActiveTransport()

        // Emit telemetry on active USB transport
        usbFake.emitTelemetry(Esp32SensorState(ultrasonicFrontM = 1.8f, timestampMs = 1000L))
        kotlinx.coroutines.withTimeoutOrNull(5_000L) { while (manager.latestTelemetry == null) delay(10L) }
        assertNotNull("Active USB telemetry must be recorded", manager.latestTelemetry)
        assertEquals(1.8f, manager.latestTelemetry!!.ultrasonicFrontM!!, 0.01f)

        // Emit telemetry on inactive Wi-Fi transport -> must be ignored while USB is active
        wifiFake.emitTelemetry(Esp32SensorState(ultrasonicFrontM = 0.15f, timestampMs = 1050L))
        delay(50L)
        assertEquals("Inactive Wi-Fi telemetry must not overwrite active USB telemetry", 1.8f, manager.latestTelemetry!!.ultrasonicFrontM!!, 0.01f)

        // USB disconnects -> fails over to Wi-Fi; stale USB telemetry must be purged immediately
        usbFake.setDisconnected()
        manager.reconcileActiveTransport()
        assertEquals(ActiveTransportState.WIFI_ACTIVE, manager.activeState.value)
        assertEquals("Stale USB telemetry must be purged upon transport switch", null, manager.latestTelemetry)

        // Emergency stop over active Wi-Fi fallback must succeed with highest priority
        val safetyController = SafetyController(manager)
        assertTrue(safetyController.emergencyStop())
        assertTrue(wifiFake.sentCommands.any { it.emergencyStop })
    }
}

