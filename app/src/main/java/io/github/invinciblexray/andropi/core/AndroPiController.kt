package io.github.invinciblexray.andropi.core

import android.content.Context
import android.util.Log
import androidx.lifecycle.LifecycleOwner
import io.github.invinciblexray.andropi.bridge.BridgeCodec
import io.github.invinciblexray.andropi.bridge.BridgeParse
import io.github.invinciblexray.andropi.bridge.LinkStatus
import io.github.invinciblexray.andropi.bridge.UsbSerialLink
import io.github.invinciblexray.andropi.bridge.toSensorState
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.net.BackendClient
import io.github.invinciblexray.andropi.net.BackendRadarClient
import io.github.invinciblexray.andropi.net.CommandFrame
import io.github.invinciblexray.andropi.net.IngestSocket
import io.github.invinciblexray.andropi.net.VideoTransport
import io.github.invinciblexray.andropi.perception.ByteTracker
import io.github.invinciblexray.andropi.perception.DistanceEstimator
import io.github.invinciblexray.andropi.perception.ObjectDetector
import io.github.invinciblexray.andropi.perception.SsdMobileNetDetector
import io.github.invinciblexray.andropi.perception.benchmark.BenchmarkMetrics
import io.github.invinciblexray.andropi.perception.benchmark.DeviceBenchmarkReport
import io.github.invinciblexray.andropi.perception.benchmark.DeviceBenchmarkSession
import io.github.invinciblexray.andropi.perception.model.DetectorCreationResult
import io.github.invinciblexray.andropi.perception.model.DetectorFactory
import io.github.invinciblexray.andropi.perception.model.DetectorModelId
import io.github.invinciblexray.andropi.perception.model.ModelReadinessStatus
import io.github.invinciblexray.andropi.perception.model.ModelRegistry
import io.github.invinciblexray.andropi.sensors.BatteryMonitor
import io.github.invinciblexray.andropi.sensors.CameraController
import io.github.invinciblexray.andropi.sensors.DeviceHealth
import io.github.invinciblexray.andropi.sensors.ImuSensor
import io.github.invinciblexray.andropi.sensors.LocationSource
import io.github.invinciblexray.andropi.sensors.NetworkMonitor
import java.util.concurrent.atomic.AtomicBoolean
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.first
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import kotlinx.coroutines.withContext
import kotlinx.coroutines.withTimeoutOrNull

/**
 * The unified orchestrator for the AndroPi Android Node.
 *
 * Combines:
 * 1. Landscape video capture & low-latency streaming to FastAPI backend
 * 2. Mobile sensor telemetry (IMU, Battery, Location, Health) + ESP32 USB-OTG bridge
 * 3. Device-aware on-device AI perception (YOLO26n / SSD MobileNet + ByteTracker)
 * 4. Vision-radar packet uplink to backend
 */
class AndroPiController(private val appContext: Context) {

  val logbook = Logbook()
  private val scope = CoroutineScope(SupervisorJob() + Dispatchers.Default)

  val settingsStore = SettingsStore(appContext)

  private val _settings = MutableStateFlow(NodeSettings())
  val settings: StateFlow<NodeSettings> = _settings.asStateFlow()

  private val _status = MutableStateFlow(NodeStatus())
  val status: StateFlow<NodeStatus> = _status.asStateFlow()

  private val _trackedObjects = MutableStateFlow<List<TrackedObject>>(emptyList())
  val trackedObjects: StateFlow<List<TrackedObject>> = _trackedObjects.asStateFlow()

  private val _worldModel = MutableStateFlow<io.github.invinciblexray.andropi.nav.model.NavigationWorldModel?>(null)
  val worldModel: StateFlow<io.github.invinciblexray.andropi.nav.model.NavigationWorldModel?> = _worldModel.asStateFlow()

  private val _semanticObjects = MutableStateFlow<List<io.github.invinciblexray.andropi.nav.model.WorldObject>>(emptyList())
  val semanticObjects: StateFlow<List<io.github.invinciblexray.andropi.nav.model.WorldObject>> = _semanticObjects.asStateFlow()

  private val followMe = io.github.invinciblexray.andropi.nav.FollowMe()
  /** What following a person does right now, or null when it is off. */
  private val _followStatus = MutableStateFlow<String?>(null)
  val followStatus: StateFlow<String?> = _followStatus.asStateFlow()

  private val _roverMode = MutableStateFlow(io.github.invinciblexray.andropi.robot.mode.RobotMode.MANUAL)
  val roverMode: StateFlow<io.github.invinciblexray.andropi.robot.mode.RobotMode> = _roverMode.asStateFlow()

  private val remoteKeyStore = io.github.invinciblexray.andropi.remote.RemoteKeyStore(appContext)
  private val remoteLock = Any()
  @Volatile private var remoteServer: io.github.invinciblexray.andropi.remote.RemoteServer? = null
  private var remoteGate: io.github.invinciblexray.andropi.remote.RemoteGate? = null
  private var activeRemotePolicy: io.github.invinciblexray.andropi.link.LinkLossPolicy? = null
  private val _remoteHasKey = MutableStateFlow(false)
  val remoteHasKey: StateFlow<Boolean> = _remoteHasKey.asStateFlow()
  private val _remoteServerRunning = MutableStateFlow(false)
  val remoteServerRunning: StateFlow<Boolean> = _remoteServerRunning.asStateFlow()

  /** Recognised things, remembered where they were seen. */
  private val thingMemory = io.github.invinciblexray.andropi.mapping.ThingMemory()
  private val _things = MutableStateFlow<List<io.github.invinciblexray.andropi.mapping.ThingMemory.Thing>>(emptyList())
  val things: StateFlow<List<io.github.invinciblexray.andropi.mapping.ThingMemory.Thing>> = _things.asStateFlow()

  // Subsystems
  private val imu = ImuSensor(appContext)
  private val location = LocationSource(appContext)
  private val battery = BatteryMonitor(appContext)
  private val network = NetworkMonitor(appContext)
  val health = DeviceHealth(appContext)
  val camera = CameraController(appContext, logbook)

  /** The phone's camera through ARCore, in place of [camera]: only one of them can have it. */
  private val arCamera = io.github.invinciblexray.andropi.sensors.ArCoreCamera(
    context = appContext,
    onFrame = { frame, pose -> onArPicture(frame, pose) },
    onState = { onArState(it) },
    heldDegrees = { imu.phoneTurnDegrees },
  )
  private val poseComparison = io.github.invinciblexray.andropi.localization.PoseComparison()
  private val _arCoreLine = MutableStateFlow("Off")
  /** What ARCore does, and how far its position is from the rover's own. */
  val arCoreLine: StateFlow<String> = _arCoreLine.asStateFlow()
  @Volatile private var isArRunning = false
  private var arLoggedMs = 0L
  private val backend = BackendClient(logbook)
  private val socket = IngestSocket(backend.http, scope, logbook)
  val videoTransport = VideoTransport(scope, backend.http, logbook)
  val bridge = UsbSerialLink(appContext, scope, logbook)
  val backendRadarClient = BackendRadarClient()

  /** Records a drive (pictures, sensors, decisions) into a file on the phone. Off until the operator starts it. */
  val flightRecorder = io.github.invinciblexray.andropi.flight.FlightRecorder(
    dir = java.io.File(appContext.getExternalFilesDir(null) ?: appContext.filesDir, "flights"),
    encodeLuma = { luma, w, h -> io.github.invinciblexray.andropi.sensors.YuvJpeg.encodeLuma(luma, w, h, quality = 92) },
    onLog = { logbook.info("FLIGHT", it) },
  )
  /** Obstacles of earlier drives from places the camera recognises; those of the simulator only until the app closes. */
  private val savedRooms = io.github.invinciblexray.andropi.mapping.RoomMemory(java.io.File(appContext.filesDir, "rooms.json"))
  private val simRooms = io.github.invinciblexray.andropi.mapping.RoomMemory(null)
  private val _rememberedPlaces = MutableStateFlow(savedRooms.size)
  /** Start places of the real rover whose surroundings are remembered. */
  val rememberedPlaces: StateFlow<Int> = _rememberedPlaces.asStateFlow()

  /** After a drive: keeps what stood around, unless the rover did not know where it was. */
  private fun saveRoom(simulated: Boolean) {
    val pose = localizer.localPoseFlow.value
    if (pose.trackingState != io.github.invinciblexray.andropi.localization.TrackingQuality.TRACKING) return
    val rooms = if (simulated) simRooms else savedRooms
    val obstacles = spatialMapper.obstacles.lastingPositions()
    // Writing must not hold up the loop that also carries every stop.
    scope.launch(Dispatchers.IO) {
      rooms.save(obstacles, System.currentTimeMillis())
      _rememberedPlaces.value = savedRooms.size
    }
  }

  fun forgetPlaces() {
    scope.launch(Dispatchers.IO) {
      savedRooms.forgetAll()
      simRooms.forgetAll()
      _rememberedPlaces.value = 0
    }
  }

  private val flightTap = io.github.invinciblexray.andropi.flight.FlightTap(flightRecorder)

  fun startRecording(): Boolean {
    val simulated = visionSimulated
    return flightRecorder.start(
      app = io.github.invinciblexray.andropi.BuildConfig.VERSION_NAME,
      phone = "${android.os.Build.MANUFACTURER} ${android.os.Build.MODEL}",
      simulated = simulated,
    ).also { if (it) logbook.info("FLIGHT", "Recording started") }
  }

  // Localization & Spatial Mapping
  val localizer = io.github.invinciblexray.andropi.localization.VisualInertialLocalizer()
  val spatialMapper = io.github.invinciblexray.andropi.mapping.LocalSpatialMapper.forHouse()

  private val gyroLearner = io.github.invinciblexray.andropi.localization.GyroLearner()

  /** Floor driven over before, and how far the position has drifted since. */
  val knownPlaces = io.github.invinciblexray.andropi.localization.KnownPlaces(
    io.github.invinciblexray.andropi.rust.NativePlaces,
    java.util.concurrent.Executors.newSingleThreadExecutor { r -> Thread(r, "AndroPiPlaces").apply { isDaemon = true; priority = Thread.MIN_PRIORITY } },
  ).also { it.gyroLearner = gyroLearner }

  // Autonomous Navigation, Safety & Motor Transport
  val usbTransport = io.github.invinciblexray.andropi.esp32.transport.UsbTransport(bridge, scope)
  val wifiTransport = io.github.invinciblexray.andropi.esp32.transport.WifiTransport(
    scope = scope,
    enableSubnetDiscovery = true,
    onLog = { msg ->
      logbook.info("WIFI", msg)
      Log.i("WIFI", msg)
    },
  )
  private val transportManager = io.github.invinciblexray.andropi.robot.transport.RoverTransportManager(
    usbTransport = usbTransport,
    wifiTransport = wifiTransport,
    scope = scope,
  )
  val transport: io.github.invinciblexray.andropi.robot.transport.RobotTransport = transportManager
  /** Completed once the saved real-rover / simulator choice is applied; nothing connects before. */
  private val linkModeReady = kotlinx.coroutines.CompletableDeferred<Unit>()
  private var appliedLinkMode: Pair<Boolean, String>? = null
  val safetyController = io.github.invinciblexray.andropi.control.safety.SafetyController(transport)
  val commandSender = io.github.invinciblexray.andropi.nav.transport.RoverCommandSender(
    transport = transport,
    onDiagnostic = { message ->
      logbook.info("MOTION", message)
      Log.i("MOTION", message)
    },
  )
  private val motorStart = io.github.invinciblexray.andropi.nav.control.MotorStartLearner(
    NodeSettings.MIN_DRIVE_PWM, NodeSettings.MAX_DRIVE_MIN_PWM,
  )
  val navigator = io.github.invinciblexray.andropi.nav.AutonomousNavigator(commandSender = commandSender, motorStart = motorStart).also { it.places = knownPlaces }

  /** Optional rover sensors (firmware auto-detect, protocol 1.2) + phone IMU, for the SENSORS card. */
  val sensorRegistry = io.github.invinciblexray.andropi.robot.sensors.SensorRegistry()

  // Perception & Tracking
  val geometricVisionPipeline = io.github.invinciblexray.andropi.vision.GeometricVisionPipeline(
    localizer = localizer,
    spatialMapper = spatialMapper,
    places = knownPlaces,
    gyroLearner = gyroLearner,
  )
  @Volatile private var latestGeoResult: io.github.invinciblexray.andropi.vision.GeometricVisionResult? = null
  /** Wall-clock time the latest geometric result was produced (0 = never). Used as the world-model age. */
  @Volatile private var latestGeoResultAtMs: Long = 0L
  /** Camera and motion sensor of the simulated rover; runs only in Simulator mode while the app is started. */
  val simCamera = io.github.invinciblexray.andropi.sim.SimCamera(
    scope = scope,
    decoder = io.github.invinciblexray.andropi.sim.AndroidJpegLumaDecoder(),
    onFrame = { frame, imu -> feedVision(simulated = true, frame, imu) },
    onRestart = { resetVision("simulated rover was reset") },
    frameIntervalMs = { _settings.value.cameraIntervalMs },
    onLog = { logbook.info("SIM", it) },
  )
  private val visionLock = Any()
  /** The one switch that says whose pictures build the map. Guarded by [visionLock]. */
  private var visionSimulated = false
  private var detector: ObjectDetector? = null
  private val tracker = ByteTracker()
  val benchmarkMetrics = BenchmarkMetrics()
  val deviceBenchmarkSession = DeviceBenchmarkSession()
  @Volatile private var activeDetectorModelId: DetectorModelId? = null
  @Volatile private var lastInitDurationMs: Long = 0L

  @Volatile private var token: String? = null
  private var uplinkJob: Job? = null
  private var healthJob: Job? = null
  private var navJob: Job? = null
  private var transportSupervisorJob: Job? = null
  private var lastMotionDecisionDiagnostic: String? = null
  private var loggedGateProblem: String? = null
  private val txWindow = ArrayDeque<Long>()
  private var cameraOwner: LifecycleOwner? = null

  /** HFOV of the main back camera from Camera2 characteristics (null until/unless discovered). */
  @Volatile private var autoHfovDeg: Float? = null
  @Volatile private var lastLoggedGeometry: CameraGeometry? = null
  /** (trackWidthM, pivotMinPwm) last pushed to the firmware via CONFIG; null = must (re)send. */
  @Volatile private var lastRoverConfigSent: Pair<Float, Int>? = null
  @Volatile private var wasTransportConnected: Boolean = false
  @Volatile private var lastFirmwareEstopLatched: Boolean = false

  /**
   * Camera geometry resolved from the operator settings (height / mount pitch / FOV overrides)
   * plus the auto-detected HFOV. Replaces the old hardcoded 0.95 m / 68° / 52°.
   */
  fun currentCameraGeometry(): CameraGeometry {
    val s = _settings.value
    return (if (s.selfCalibration) s.learned else LearnedCorrections.NONE).applyTo(s.cameraGeometry(arCamera.imageFovDeg?.first?.takeIf { isArRunning } ?: autoHfovDeg))
  }

  /** Learned from the simulated rover: only for this run of the app, never for the real one. */
  @Volatile private var simLearned = LearnedCorrections.NONE
  private val selfCalibration by lazy { SelfCalibration(localizer.motionEstimator.tiltLearner, motorStart, gyro = gyroLearner) }
  private var hadGoal = false // navigation loop only

  private fun applyMotorStart(s: NodeSettings) {
    motorStart.setByHand = s.driveMinPwm
    val learned = if (s.simulatorMode) simLearned else s.learned
    motorStart.remember(learned.driveMinPwm.takeIf { s.selfCalibration && it > 0 })
    motorStart.enabled = s.selfCalibration
    gyroLearner.use(if (s.selfCalibration) learned.gyro else LearnedCorrections.NONE.gyro)
  }

  /** After a drive: small errors of the camera position and the motors are taken into account from now on. */
  private fun learnFromDrive(simulated: Boolean) {
    val s = _settings.value
    if (!s.selfCalibration || s.simulatorMode != simulated) return
    val next = selfCalibration.onDriveEnd(if (simulated) simLearned else s.learned) ?: return
    logbook.info(
      TAG,
      "Learned from the drive${if (simulated) " (simulator, not saved)" else ""}: camera tilt ${"%+.1f".format(next.tiltDeg)}°, " +
        "distances x${"%.2f".format(next.distanceScale)}, motors start at ${if (next.driveMinPwm > 0) next.driveMinPwm else s.driveMinPwm} PWM, " +
        "gyro ${"%+.1f".format(next.gyroScale * 100)} % and ${"%+.3f".format(next.gyroDegPerS)}°/s",
    )
    gyroLearner.use(next.gyro)
    if (simulated) simLearned = next else scope.launch { settingsStore.update { it.copy(learned = next) } }
  }

  /** Forgets everything learned about the real and the simulated rover. */
  fun forgetLearned() {
    simLearned = LearnedCorrections.NONE
    gyroLearner.use(LearnedCorrections.NONE.gyro)
    selfCalibration.forgetDrive()
    scope.launch { settingsStore.update { it.copy(learned = LearnedCorrections.NONE) } }
  }

  init {
    scope.launch {
      settingsStore.settings.collect {
        applyLinkMode(it)
        applySettings(it)
      }
    }
    scope.launch { imu.state.collect { s -> _status.update { it.copy(imu = s) } } }
    scope.launch { location.state.collect { s -> _status.update { it.copy(location = s) } } }
    scope.launch { battery.state.collect { s -> _status.update { it.copy(battery = s) } } }
    scope.launch { network.state.collect { s -> _status.update { it.copy(network = s) } } }
    scope.launch { health.state.collect { s -> _status.update { it.copy(health = s) } } }
    scope.launch { camera.state.collect { s -> _status.update { if (it.simulatorMode) it else it.copy(camera = s) } } }
    scope.launch { simCamera.state.collect { s -> _status.update { if (it.simulatorMode) it.copy(camera = s.toCameraState()) else it } } }
    scope.launch { socket.state.collect { s -> _status.update { it.copy(backend = it.backend.copy(socket = s)) } } }

    // Automatically open and maintain RoverTransport (USB preferred, Wi-Fi fallback) with bounded exponential backoff
    transportSupervisorJob = scope.launch(Dispatchers.IO) {
      var backoffMs = 1_000L
      val minBackoffMs = 1_000L
      val maxBackoffMs = 8_000L
      linkModeReady.await()
      while (isActive) {
        if (!transport.status.value.isConnected) {
          runCatching { transport.open() }
          if (transport.status.value.isConnected) {
            backoffMs = minBackoffMs
          } else {
            delay(backoffMs)
            backoffMs = (backoffMs * 2).coerceAtMost(maxBackoffMs)
            continue
          }
        } else {
          backoffMs = minBackoffMs
        }
        delay(2_000L)
      }
    }
    startNavigationLoop()

    // Auto-detect the main back camera HFOV once (Camera2 focal length / sensor size).
    scope.launch(Dispatchers.IO) {
      val hfov = runCatching {
        io.github.invinciblexray.andropi.hardware.HardwareCapabilityManager(appContext)
          .discoverCameras(appContext)
          .mainCamera
          ?.calculatedHfovDeg
      }.getOrNull()
      autoHfovDeg = hfov
      logbook.info(TAG, "Camera HFOV auto-detect: ${hfov?.let { "%.1f°".format(it) } ?: "unavailable (fallback 68°/52°)"}")
      logGeometryIfChanged()
    }

    scope.launch {
      transport.status.collect { transportStatus ->
        if (!transportStatus.isConnected) {
          commandSender.reset()
          navigator.onTransportDisconnected()
          lastFirmwareEstopLatched = false
          sensorRegistry.onConnected(false, System.currentTimeMillis())
        } else if (!wasTransportConnected) {
          // Fresh connection (or ESP32 reboot → reconnect): firmware CONFIG is not persisted
          // on the ESP32 side, so push track width / pivot PWM every time.
          pushRoverConfig(_settings.value, "transport connected")
          sensorRegistry.onConnected(true, System.currentTimeMillis())
          rescanRoverSensors()
        }
        wasTransportConnected = transportStatus.isConnected
        _status.update {
          val kind = when (transport.type) {
            io.github.invinciblexray.andropi.robot.transport.TransportType.USB -> BridgeKind.USB
            io.github.invinciblexray.andropi.robot.transport.TransportType.WIFI -> BridgeKind.WIFI
            io.github.invinciblexray.andropi.robot.transport.TransportType.MOCK -> BridgeKind.MOCK
            io.github.invinciblexray.andropi.robot.transport.TransportType.BLUETOOTH -> BridgeKind.BLUETOOTH
          }
          val linkStatus = when (transportStatus) {
            is io.github.invinciblexray.andropi.robot.transport.TransportStatus.Connected ->
              LinkStatus.Connected(transportStatus.endpointName)
            is io.github.invinciblexray.andropi.robot.transport.TransportStatus.Connecting ->
              LinkStatus.Connecting
            is io.github.invinciblexray.andropi.robot.transport.TransportStatus.Error ->
              LinkStatus.Error(transportStatus.message)
            io.github.invinciblexray.andropi.robot.transport.TransportStatus.Disconnected ->
              if (transport.type == io.github.invinciblexray.andropi.robot.transport.TransportType.USB) {
                bridge.status.value
              } else {
                LinkStatus.Disconnected
              }
          }
          it.copy(
            bridge = it.bridge.copy(
              kind = kind,
              status = linkStatus,
              deviceName = (linkStatus as? LinkStatus.Connected)?.deviceName ?: it.bridge.deviceName,
              telemetry = if (transportStatus.isConnected) it.bridge.telemetry else null,
            )
          )
        }
      }
    }

    scope.launch {
      transport.rawLines.collect { line ->
        val now = System.currentTimeMillis()
        when (val parse = BridgeCodec.parse(line, now)) {
          is BridgeParse.Ok -> {
            _status.update {
              val currentBridge = it.bridge
              it.copy(
                bridge = currentBridge.copy(
                  telemetry = parse.telemetry,
                  lastLineAt = now,
                  linesParsed = currentBridge.linesParsed + 1,
                  recentLines = (listOf(line) + currentBridge.recentLines).take(10),
                )
              )
            }
          }
          is BridgeParse.Rejected -> {
            _status.update {
              val currentBridge = it.bridge
              it.copy(
                bridge = currentBridge.copy(
                  linesRejected = currentBridge.linesRejected + 1,
                  recentLines = (listOf("[REJECT] $line") + currentBridge.recentLines).take(10),
                )
              )
            }
          }
          is BridgeParse.Notice -> {
            BridgeCodec.parseCaps(line)?.let { caps ->
              sensorRegistry.onCaps(caps, now)
              logbook.info(
                "SENSORS",
                "CAPS fw=${caps.firmwareVersion} proto=${caps.protocolVersion} " +
                  caps.sensors.joinToString { "${it.id}=${it.status}/${if (it.enabled) "ON" else "OFF"}" },
              )
            }
            _status.update {
              val currentBridge = it.bridge
              it.copy(
                bridge = currentBridge.copy(
                  recentLines = (listOf(line) + currentBridge.recentLines).take(10),
                )
              )
            }
          }
        }
      }
    }

    scope.launch {
      transport.telemetry.collect { state ->
        val now = System.currentTimeMillis()
        // The navigator acts on the latch (SafetyState.firmwareEstopLatched); this only logs it.
        val latched = state.firmwareEstopLatched
        if (latched && !lastFirmwareEstopLatched) logbook.warn("MOTION", "Rover reports its E-stop latch is on")
        lastFirmwareEstopLatched = latched
        sensorRegistry.onTelemetry(state, now)
        _status.update {
          val currentBridge = it.bridge
          val telemetry = io.github.invinciblexray.andropi.bridge.BridgeTelemetry(
            ultrasonicFront = state.ultrasonicFrontM,
            ultrasonicLeft = state.ultrasonicLeftM,
            ultrasonicRight = state.ultrasonicRightM,
            irLeft = state.irLeft,
            irCenter = state.irCenter,
            irRight = state.irRight,
            imuPitchDeg = state.chassisImuPitchDeg,
            imuRollDeg = state.chassisImuRollDeg,
            estop = state.hardwareEStop,
            estopLatched = state.firmwareEstopLatched,
            uptimeMs = state.uptimeMs,
            timestamp = now,
            tofFront = state.tofFrontM,
            encLeftTicks = state.wheelTicksLeft,
            encRightTicks = state.wheelTicksRight,
          )
          it.copy(
            bridge = currentBridge.copy(
              telemetry = telemetry,
              lastLineAt = now,
            )
          )
        }
      }
    }

    scope.launch {
      socket.commands.collect { cmd -> onCommand(cmd) }
    }

    scope.launch {
      socket.advisory.collect { adv ->
        _status.update {
          it.copy(
            backend = it.backend.copy(
              advisory = adv,
              advisoryAt = if (adv == null) null else System.currentTimeMillis(),
            )
          )
        }
      }
    }

    videoTransport.onUploaded = { bytes, at, _ ->
      camera.noteUploaded(at)
      _status.update {
        it.copy(
          camera = it.camera.copy(
            streamingFps = videoTransport.currentStreamingFps(),
          )
        )
      }
      if (bytes <= 0) logbook.warn(TAG, "Live video frame accepted with zero bytes")
    }

    videoTransport.onDropped = {
      camera.noteDropped()
      _status.update {
        it.copy(
          camera = it.camera.copy(
            streamingFps = videoTransport.currentStreamingFps(),
          )
        )
      }
    }

    camera.wantsJpeg = { videoTransport.isSending || remoteServer?.hasVideoWatchers() == true }
    camera.onLiveFrame = { payload, _ ->
      videoTransport.offer(payload)
      // In Simulator mode the remote sees what the simulated rover sees, not what lies before this phone.
      if (!_status.value.simulatorMode) remoteServer?.offerFrame(payload.jpeg, payload.timestamp, payload.width, payload.height)
    }
    simCamera.onJpegFrame = { jpeg, ts, w, h ->
      if (_status.value.simulatorMode) remoteServer?.offerFrame(jpeg, ts, w, h)
    }

    // Camera geometry + last transmitted motion for the geometric pipeline (F3 / ZUPT context).
    // CommandedMotion is intent, never measured displacement.
    geometricVisionPipeline.cameraGeometryProvider = {
      flightTap.camera(
        if (visionSimulated) simCamera.geometry?.let { g -> if (_settings.value.selfCalibration) simLearned.applyTo(g) else g }
        else currentCameraGeometry(),
      )
    }
    geometricVisionPipeline.gyroTurnProvider = { from, to ->
      flightTap.turn(from, to, if (visionSimulated) simCamera.cameraTurnBetween(from, to) else imu.cameraTurnBetween(from, to))
    }
    geometricVisionPipeline.commandedMotionProvider = { flightTap.command(commandSender.lastSentMotion) }

    geometricVisionPipeline.onGeometricResult = { geoResult ->
      pictureResult = geoResult
      latestGeoResult = geoResult
      latestGeoResultAtMs = System.currentTimeMillis()
      // Pictures really processed during the last second, not what the processing time would allow.
      val nowMs = android.os.SystemClock.elapsedRealtime()
      visionTimesMs.addLast(nowMs)
      while (nowMs - visionTimesMs.first() >= 1_000L) visionTimesMs.removeFirst()
      val fps = visionTimesMs.size.toFloat()
      _status.update {
        it.copy(
          geometricVisionResult = geoResult,
          localPose = geoResult.localPose,
          localMapState = geoResult.mapState,
          perceptionLatencyMs = geoResult.processingTimeMs,
          perceptionFps = fps,
        )
      }
    }

    camera.onPerceptionFrameSubmitted = {
      deviceBenchmarkSession.onFrameSubmitted()
    }

    camera.onPerceptionInferenceStarted = {
      deviceBenchmarkSession.onInferenceStarted()
    }

    camera.onPerceptionFrameSkipped = {
      benchmarkMetrics.recordSkippedFrame()
      deviceBenchmarkSession.onFrameSkipped()
      _status.update { it.copy(benchmarkReport = deviceBenchmarkSession.currentReport(appContext)) }
    }

    camera.phoneTurnDegrees = { imu.phoneTurnDegrees }
    camera.onCameraFrame = { frame ->
      feedVision(simulated = false, frame, _status.value.imu.reading)
    }

    camera.onPerceptionResult = { result ->
      val s = _settings.value
      val imuReading = _status.value.imu.reading
      benchmarkMetrics.recordSuccess(result.inferenceTimeMs)
      val benchmarkSnap = benchmarkMetrics.snapshot()
      val currentCamFps = _status.value.camera.analysisFps
      val benchmarkReport = deviceBenchmarkSession.onInferenceSuccess(
        latencyMs = result.inferenceTimeMs,
        detectedObjectsCount = result.detectedObjects.size,
        context = appContext,
        currentObservedCameraFps = currentCamFps,
      )
      // F3: geometry from settings (no hardcoded 0.95 m / 68° / 52°). The tracker forwards
      // imuPitchDeg to DistanceEstimator as the TOTAL camera pitch (mount + IMU).
      val geometry = currentCameraGeometry()
      val cameraPitchDeg = DistanceEstimator.cameraPitchDeg(geometry, imuReading)
      val tracks = tracker.update(
        detections = result.detectedObjects,
        cameraHfovDeg = geometry.hfovDeg,
        cameraVfovDeg = geometry.vfovDeg,
        cameraHeightM = geometry.heightM,
        imuPitchDeg = cameraPitchDeg,
        imuReading = imuReading ?: io.github.invinciblexray.andropi.core.ImuReading(
          isAvailable = _status.value.imu.availability.isUsable,
        ),
      )
      _trackedObjects.value = tracks
      _status.update {
        it.copy(
          radarObjects = tracks,
          phonePerceptionRunning = true,
          perceptionLatencyMs = result.inferenceTimeMs,
          modelName = detector?.modelName ?: "On-Device Neural Detector",
          selectedModelId = s.selectedDetectorModel,
          benchmarkSnapshot = benchmarkSnap,
          benchmarkReport = benchmarkReport,
          executionReport = detector?.executionReport,
        )
      }

      if (s.phonePerceptionEnabled && backendRadarClient.connectionStatus.value == io.github.invinciblexray.andropi.core.BackendConnectionStatus.CONNECTED) {
        scope.launch {
          runCatching {
            backendRadarClient.postPerceptionPacket(
              config = s.toRadarConfig(),
              trackedObjects = tracks,
              visibilityScore = result.visibilityScore,
              imuReading = imuReading ?: io.github.invinciblexray.andropi.core.ImuReading(
                isAvailable = _status.value.imu.availability.isUsable,
              ),
              roadGeometry = io.github.invinciblexray.andropi.core.RoadGeometryState(),
            )
          }
        }
      }
    }
  }

  /** Real and simulated pictures must never mix in one map: only the selected source gets through. */
  private val visionTimesMs = ArrayDeque<Long>() // used under visionLock only

  /** Result for the picture in hand, null until the vision has one. Used under visionLock only. */
  private var pictureResult: io.github.invinciblexray.andropi.vision.GeometricVisionResult? = null
  private var phonePictureTurn: Int? = null // used under visionLock only

  private fun feedVision(
    simulated: Boolean,
    frame: io.github.invinciblexray.andropi.core.model.CameraFrame,
    imu: io.github.invinciblexray.andropi.core.ImuReading?,
  ) {
    synchronized(visionLock) {
      if (simulated != visionSimulated) return
      if (!simulated) {
        val before = phonePictureTurn
        phonePictureTurn = frame.rotationDegrees
        // Somebody turned the phone: position, map and goal belong to how it was before.
        if (before != null && before != frame.rotationDegrees) resetVision("the phone was turned round")
      }
      pictureResult = null
      flightTap.begin()
      spatialMapper.obstacles.roverSize = roverSize(simulated)
      geometricVisionPipeline.processFrame(frame, imu)
      runCatching {
        val hfov = (if (simulated) simCamera.geometry else currentCameraGeometry())?.hfovDeg
        (if (simulated) simRooms else savedRooms).look(frame, localizer.localPoseFlow.value, hfov)?.let {
          spatialMapper.obstacles.loadEarlier(it)
          logbook.info(TAG, "Place recognised: ${it.size} spots remembered from an earlier drive")
        }
      }
      runCatching {
        flightTap.end(frame, simulated, imu, pictureResult, localizer.localPoseFlow.value, geometricVisionPipeline.lastMeasuredForwardSpeedMps)
      }.onFailure { logbook.warn("FLIGHT", "Picture not recorded: ${it.message}") }
    }
  }

  private val cameraSwitch = Mutex()

  /**
   * The phone's camera, plain or through ARCore as set. Either gives it back before the other one takes it. One switch
   * at a time and by the setting of that moment, so quick presses end with what was pressed last. CameraX and [stop]
   * live on the main thread: what is checked there still holds when the camera starts.
   */
  private suspend fun startPhoneCamera(owner: LifecycleOwner) = cameraSwitch.withLock {
    if (_settings.value.arCore) {
      withContext(Dispatchers.Main) { camera.stop() }
      // Letting go takes most of a second. Before that CameraX would take the camera back from ARCore.
      delay(CAMERA_LET_GO_MS)
      withContext(Dispatchers.Main) {
        val s = _settings.value
        if (_status.value.running && s.arCore) {
          isArRunning = true
          arCamera.start(s.cameraIntervalMs)
        }
      }
    } else {
      // Before ARCore has let go CameraX would find the camera taken. It waits up to 2 s each time.
      var tries = 0
      while (!stopArCamera() && ++tries < MAX_AR_STOPS) logbook.warn("ARCORE", "Still holds the camera")
      withContext(Dispatchers.Main) {
        val s = _settings.value
        if (_status.value.running && !s.arCore) camera.start(owner, s.cameraResolution, s.cameraIntervalMs, s.cameraJpegQuality)
      }
    }
  }

  private fun stopArCamera(): Boolean {
    if (!isArRunning) return true
    if (!arCamera.stop()) return false
    isArRunning = false
    poseComparison.clear()
    return true
  }

  private fun onArPicture(frame: io.github.invinciblexray.andropi.core.model.CameraFrame, pose: io.github.invinciblexray.andropi.sensors.ArPose?) {
    feedVision(simulated = false, frame, _status.value.imu.reading)
    remoteServer?.offerLazyFrame(System.currentTimeMillis(), frame.width, frame.height) {
      frame.luma?.let { io.github.invinciblexray.andropi.sensors.YuvJpeg.encodeLuma(it, frame.width, frame.height, 70) }
    }
    if (visionSimulated) return
    val other = pose?.takeIf { it.isTracking }?.let {
      io.github.invinciblexray.andropi.localization.Place(it.xM.toDouble(), it.yM.toDouble(), Math.toRadians(it.yawDeg.toDouble()))
    }
    poseComparison.add(io.github.invinciblexray.andropi.localization.Place.of(localizer.localPoseFlow.value), other)
    val now = System.currentTimeMillis()
    if (now - arLoggedMs < 1_000) return
    arLoggedMs = now
    poseComparison.report().takeIf { it.isNotEmpty() }?.let { logbook.info("ARCORE", it) }
  }

  private fun onArState(state: io.github.invinciblexray.andropi.sensors.ArState) {
    val line = when (state) {
      io.github.invinciblexray.andropi.sensors.ArState.Off -> "Off"
      io.github.invinciblexray.andropi.sensors.ArState.Starting -> "Starting"
      io.github.invinciblexray.andropi.sensors.ArState.NeedsInstall -> "Google Play Services for AR has to be installed or updated"
      is io.github.invinciblexray.andropi.sensors.ArState.NotSupported -> "Not possible on this phone: ${state.reason}"
      is io.github.invinciblexray.andropi.sensors.ArState.Failed -> "Failed: ${state.reason}"
      is io.github.invinciblexray.andropi.sensors.ArState.Running ->
        "${"%.0f".format(state.fps)} pictures a second, ${if (state.tracking) "knows its place" else "does not know its place (${state.reason})"}. ${poseComparison.report()}"
    }
    if (state !is io.github.invinciblexray.andropi.sensors.ArState.Running) logbook.info("ARCORE", line)
    _arCoreLine.value = line
  }

  private fun selectVision(simulated: Boolean) {
    synchronized(visionLock) { visionSimulated = simulated }
    resetVision(if (simulated) "now using the simulated camera" else "now using the phone camera")
  }

  /** Forgets position, map and goal. The rover stands still until new pictures arrive. */
  private fun resetVision(reason: String) {
    stopFollowing()
    navigator.clearGoal()
    navigator.forgetPlaces()
    thingMemory.clear()
    synchronized(visionLock) {
      geometricVisionPipeline.reset()
      localizer.resetOrigin()
      knownPlaces.clear()
      poseComparison.clear()
      spatialMapper.clear()
      leaveRoom()
      selfCalibration.distance.clear()
      latestGeoResult = null
      latestGeoResultAtMs = 0L
      flightRecorder.reset(reason)
    }
    logbook.info(TAG, "Position and map reset: $reason")
  }

  private fun roverSize(simulated: Boolean) = if (simulated) simCamera.roverSize else _settings.value.roverSize

  private fun leaveRoom() {
    savedRooms.leave()
    simRooms.leave()
  }

  /** Operator "Reset": the current place becomes the map origin. */
  fun resetLocalizationAndMap() {
    stopFollowing()
    navigator.clearGoal()
    navigator.forgetPlaces()
    thingMemory.clear()
    synchronized(visionLock) {
      localizer.resetOrigin()
      knownPlaces.clear()
      poseComparison.clear()
      spatialMapper.clear()
      leaveRoom()
      if (visionSimulated) simCamera.markOrigin()
    }
  }

  private fun applySimCamera(s: NodeSettings) {
    simCamera.configure(if (s.simulatorMode && _status.value.running) s.simulatorHost else null)
  }

  /** Applies the real rover / simulator choice. Any change stops and drops the current link. */
  private suspend fun applyLinkMode(s: NodeSettings) {
    val desired = s.simulatorMode to s.simulatorHost
    val previous = appliedLinkMode ?: (false to "")
    if (desired.first != previous.first) selfCalibration.forgetDrive() // another rover
    // The address alone matters only while the simulator is in use.
    if (desired.first != previous.first || (desired.first && desired.second != previous.second)) {
      navigator.onTransportDisconnected()
      // Simulated pictures must be gone before a real rover can be linked, and come only after it is unlinked.
      if (!s.simulatorMode) selectVision(simulated = false)
      transportManager.setSimulatorMode(s.simulatorMode) {
        wifiTransport.configureSimulator(s.simulatorMode, s.simulatorHost)
      }
      if (s.simulatorMode) selectVision(simulated = true)
      logbook.warn("LINK", if (s.simulatorMode) "Simulator mode ON (${s.simulatorHost})" else "Simulator mode OFF")
    }
    appliedLinkMode = desired
    _status.update {
      it.copy(
        simulatorMode = s.simulatorMode,
        camera = if (s.simulatorMode) simCamera.state.value.toCameraState() else camera.state.value,
      )
    }
    applySimCamera(s)
    linkModeReady.complete(Unit)
  }

  private fun applySettings(saved: NodeSettings) {
    val before = _settings.value
    _settings.value = saved
    if (before.remoteControlEnabled != saved.remoteControlEnabled ||
      before.remoteLinkLossPolicy != saved.remoteLinkLossPolicy
    ) {
      scope.launch(Dispatchers.IO) { syncRemoteState() }
    }
    if (before.arCore != saved.arCore && _status.value.running) cameraOwner?.let { owner ->
      scope.launch {
        resetVision(if (saved.arCore) "the camera now runs through ARCore" else "the camera runs without ARCore again")
        startPhoneCamera(owner)
      }
    }
    // In Simulator mode the phone looks at the operator's room: what it detects there must not steer the rover.
    val s = if (saved.simulatorMode) saved.copy(phonePerceptionEnabled = false) else saved
    val safePitchOffset = if (kotlin.math.abs(s.pitchOffsetDeg) > 40f) 0f else s.pitchOffsetDeg
    val safeRollOffset = if (kotlin.math.abs(s.rollOffsetDeg) > 40f) 0f else s.rollOffsetDeg
    imu.setMountOffsets(safePitchOffset, safeRollOffset)
    _status.update {
      it.copy(
        vehicleId = s.vehicleId,
        backend = it.backend.copy(baseUrl = s.httpBaseUrl),
        selectedModelId = s.selectedDetectorModel,
      )
    }

    camera.phonePerceptionEnabled = s.phonePerceptionEnabled
    camera.sensitivity = s.detectorSensitivity
    // F11: performance profile caps the on-device AI inference rate (Lite 2 / Balanced 4 / Power 10 Hz).
    camera.maxPerceptionHz = s.performanceProfile.maxPerceptionHz

    logGeometryIfChanged()

    applyMotorStart(s)
    commandSender.trackWidthM = s.trackWidthM

    // Push changed track width / pivot PWM to the firmware while connected.
    val desiredRoverConfig = s.trackWidthM to s.pivotMinPwm
    val connected = runCatching { transport.status.value.isConnected }.getOrDefault(false)
    if (connected && desiredRoverConfig != lastRoverConfigSent) {
      pushRoverConfig(s, "settings changed")
    }

    val isModelChanged = s.selectedDetectorModel != activeDetectorModelId
    if (s.phonePerceptionEnabled) {
      if (detector == null || isModelChanged) {
        if (isModelChanged && detector != null) {
          camera.phonePerceptionEnabled = false
          tracker.reset()
          benchmarkMetrics.resetForModelSwitch(s.selectedDetectorModel)
          deviceBenchmarkSession.reset()
          _trackedObjects.value = emptyList()
          _semanticObjects.value = emptyList()
        }
        scope.launch(Dispatchers.IO) {
          initDetector(s)
        }
      }
    } else {
      camera.perceptionEngine = null
      camera.phonePerceptionEnabled = false
      activeDetectorModelId = null
      _trackedObjects.value = emptyList()
      _semanticObjects.value = emptyList()
      _worldModel.value = null
      _status.update {
        it.copy(
          radarObjects = emptyList(),
          phonePerceptionRunning = false,
          modelName = "Disabled (Server-Side Inference Active)",
          selectedModelId = s.selectedDetectorModel,
          benchmarkSnapshot = benchmarkMetrics.snapshot(),
        )
      }
    }
  }

  /** Asks the firmware for a fresh sensor capability report (GET_CAPS). */
  fun rescanRoverSensors() {
    scope.launch {
      val ok = runCatching { commandSender.requestCapabilities() }.getOrDefault(false)
      if (!ok) logbook.warn("SENSORS", "GET_CAPS not sent (link down?)")
    }
  }

  /** Operator ON/OFF for an optional rover sensor; the firmware stores it (NVS) and re-sends CAPS. */
  fun setRoverSensorEnabled(sensorId: String, on: Boolean) {
    val now = System.currentTimeMillis()
    sensorRegistry.onEnableRequested(sensorId, on, now)
    scope.launch {
      val ok = runCatching { commandSender.sendSensorEnable(sensorId, on) }.getOrDefault(false)
      logbook.info("SENSORS", "SENSOR_ENABLE $sensorId -> ${if (on) "ON" else "OFF"} ${if (ok) "sent" else "NOT sent"}")
      if (!ok) sensorRegistry.onEnableRequested(sensorId, !on, System.currentTimeMillis())
    }
  }

  private fun pushRoverConfig(s: NodeSettings, reason: String) {
    val trackWidthM = s.trackWidthM
    val pivotMinPwm = s.pivotMinPwm
    lastRoverConfigSent = trackWidthM to pivotMinPwm
    scope.launch {
      val ok = runCatching { commandSender.sendConfig(trackWidthM, pivotMinPwm) }
        .onFailure { logbook.error("MOTION", "CONFIG send failed: ${it.message}") }
        .getOrDefault(false)
      if (!ok && lastRoverConfigSent == (trackWidthM to pivotMinPwm)) {
        lastRoverConfigSent = null // retry on next connect / settings change
      }
      logbook.info(
        "MOTION",
        "CONFIG track_width_m=$trackWidthM pivot_min_pwm=$pivotMinPwm ($reason) -> ${if (ok) "sent" else "NOT sent"}",
      )
    }
  }

  private fun logGeometryIfChanged() {
    val g = runCatching { currentCameraGeometry() }.getOrNull() ?: return
    if (g == lastLoggedGeometry) return
    lastLoggedGeometry = g
    logbook.info(
      TAG,
      "Camera geometry: height=${"%.3f".format(g.heightM)} m (${if (g.isCalibrated) "calibrated" else "NOT calibrated"}), " +
        "mount_pitch=${"%.1f".format(g.mountPitchDeg)}°, hfov=${"%.1f".format(g.hfovDeg)}°, vfov=${"%.1f".format(g.vfovDeg)}°",
    )
  }

  /**
   * Builds the text for the "Export logs" action: header (app version, device, time, current
   * non-secret settings, resolved camera geometry) + the whole Logbook buffer, oldest first.
   * Passwords / auth tokens are deliberately NOT included.
   */
  fun buildLogExport(nowMs: Long = System.currentTimeMillis()): String {
    val s = _settings.value
    val g = currentCameraGeometry()
    val st = _status.value
    val transportLabel = runCatching { "${transport.type} ${transport.status.value}" }.getOrDefault("unknown")
    val header = listOf(
      "app" to "${io.github.invinciblexray.andropi.BuildConfig.APPLICATION_ID} ${io.github.invinciblexray.andropi.BuildConfig.VERSION_NAME} " +
        "(code ${io.github.invinciblexray.andropi.BuildConfig.VERSION_CODE}, ${if (io.github.invinciblexray.andropi.BuildConfig.DEBUG) "debug" else "release"})",
      "device" to "${android.os.Build.MANUFACTURER} ${android.os.Build.MODEL} / Android ${android.os.Build.VERSION.RELEASE} (SDK ${android.os.Build.VERSION.SDK_INT})",
      "node_running" to st.running.toString(),
      "transport" to transportLabel,
      "vehicle_id" to s.vehicleId,
      "backend" to s.httpBaseUrl,
      "camera_resolution" to s.cameraResolution.label,
      "use_camera2" to s.useCamera2.toString(),
      "phone_perception" to s.phonePerceptionEnabled.toString(),
      "detector_model" to s.selectedDetectorModel.displayName,
      "performance_profile" to "${s.performanceProfile.label} (max AI ${s.performanceProfile.maxPerceptionHz} Hz)",
      "imu_offsets_deg" to "pitch=${s.pitchOffsetDeg} roll=${s.rollOffsetDeg}",
      "camera_height_m" to "${s.cameraHeightM} (${if (s.cameraHeightCalibrated) "calibrated" else "NOT calibrated"})",
      "camera_mount_pitch_deg" to s.cameraMountPitchDeg.toString(),
      "camera_fov_override_deg" to "h=${s.cameraHfovOverrideDeg} v=${s.cameraVfovOverrideDeg} (0 = auto)",
      "camera_hfov_auto_deg" to (autoHfovDeg?.toString() ?: "unavailable"),
      "camera_geometry_effective" to "h=${g.heightM} m pitch=${g.mountPitchDeg}° ahead=${g.aheadM} m hfov=${"%.1f".format(g.hfovDeg)}° vfov=${"%.1f".format(g.vfovDeg)}°",
      "track_width_m" to s.trackWidthM.toString(),
      "pivot_min_pwm" to s.pivotMinPwm.toString(),
      "drive_min_pwm" to s.driveMinPwm.toString(),
      "rover_config_last_sent" to (lastRoverConfigSent?.let { "track=${it.first} pivot=${it.second}" } ?: "none"),
    )
    return LogExportFormatter.format(
      header = header,
      entries = logbook.snapshotChronological(),
      droppedCount = logbook.droppedCount.value,
      generatedAtMs = nowMs,
    )
  }

  private fun initDetector(s: NodeSettings) {
    try {
      logbook.info(TAG, "Initializing on-device perception detector for model: ${s.selectedDetectorModel.displayName}...")
      val t0 = android.os.SystemClock.elapsedRealtime()
      val creationResult = DetectorFactory.createDetector(s.selectedDetectorModel, appContext)
      val durationMs = android.os.SystemClock.elapsedRealtime() - t0
      lastInitDurationMs = durationMs

      val oldDetector = detector
      detector = creationResult.detector
      camera.perceptionEngine = detector
      activeDetectorModelId = creationResult.activeModelId

      val readiness = when (creationResult) {
        is DetectorCreationResult.Success -> ModelReadinessStatus.READY
        is DetectorCreationResult.Unavailable -> creationResult.status
      }

      benchmarkMetrics.recordInitialization(
        durationMs = durationMs,
        activeModel = creationResult.activeModelId,
        name = creationResult.detector?.modelName ?: "None",
        readiness = readiness,
      )

      if (oldDetector != null && oldDetector !== creationResult.detector) {
        oldDetector.close()
      }

      val isActive = creationResult.detector != null
      camera.phonePerceptionEnabled = isActive
      if (!isActive) {
        _trackedObjects.value = emptyList()
        _semanticObjects.value = emptyList()
      }

      logbook.info(TAG, "Active perception engine: ${detector?.modelName ?: "None (Unavailable)"} (init=${durationMs}ms, message=${creationResult.message})")
      _status.update {
        it.copy(
          selectedModelId = s.selectedDetectorModel,
          phonePerceptionRunning = isActive,
          modelName = detector?.modelName ?: "None (${creationResult.message})",
          benchmarkSnapshot = benchmarkMetrics.snapshot(),
          executionReport = detector?.executionReport,
        )
      }
    } catch (e: Exception) {
      logbook.error(TAG, "Failed to initialize detector: ${e.message}")
      detector?.close()
      detector = null
      camera.perceptionEngine = null
      camera.phonePerceptionEnabled = false
      activeDetectorModelId = null
      _trackedObjects.value = emptyList()
      _semanticObjects.value = emptyList()
      benchmarkMetrics.recordInitialization(
        durationMs = 0L,
        activeModel = null,
        name = "None (Error: ${e.message})",
        readiness = ModelReadinessStatus.ERROR,
      )
      _status.update {
        it.copy(
          selectedModelId = s.selectedDetectorModel,
          phonePerceptionRunning = false,
          modelName = "Error: ${e.message}",
          benchmarkSnapshot = benchmarkMetrics.snapshot(),
          executionReport = null,
        )
      }
    }
  }

  suspend fun updateSettings(transform: (NodeSettings) -> NodeSettings) {
    settingsStore.update(transform)
  }

  suspend fun applyConnection(host: String, port: Int, vehicleId: String) {
    val h = host.trim()
    val v = vehicleId.trim()
    settingsStore.update { it.copy(backendHost = h, backendPort = port, vehicleId = v) }
    withTimeoutOrNull(SETTINGS_SETTLE_MS) {
      settings.first { it.backendHost == h && it.backendPort == port && it.vehicleId == v }
    }
  }

  suspend fun loadedSettings(): NodeSettings = settingsStore.settings.first()

  suspend fun calibrateLevel(): Boolean {
    val offsets = imu.calibrateLevel() ?: return false
    settingsStore.update { it.copy(pitchOffsetDeg = offsets.first, rollOffsetDeg = offsets.second) }
    logbook.info(
      TAG,
      "Mount calibrated — pitch offset ${"%.1f".format(offsets.first)}°, " +
        "roll offset ${"%.1f".format(offsets.second)}°",
    )
    return true
  }

  fun startBenchmarkSession(durationMs: Long = 60_000L, warmupFrames: Int = 10): DeviceBenchmarkReport {
    val s = _settings.value
    val activeBackendLabel = when (detector?.executionReport?.backend) {
      io.github.invinciblexray.andropi.hardware.InferenceBackend.GPU -> "GPU"
      io.github.invinciblexray.andropi.hardware.InferenceBackend.CPU -> if (detector?.executionReport?.isFallbackActive == true) "CPU_XNNPACK (Fallback)" else "CPU_XNNPACK"
      io.github.invinciblexray.andropi.hardware.InferenceBackend.NNAPI -> "NNAPI"
      null -> "CPU"
    }
    val report = deviceBenchmarkSession.startSession(
      model = s.selectedDetectorModel,
      activeModel = activeDetectorModelId,
      context = appContext,
      warmupFrames = warmupFrames,
      durationMs = durationMs,
      camResolution = s.cameraResolution.label,
      camTargetFps = 30,
      obsCameraFps = _status.value.camera.analysisFps,
      targetPerceptionHz = camera.maxPerceptionHz,
      backend = activeBackendLabel,
      confThresh = s.detectorSensitivity,
      nmsThresh = 0.45f,
      initDurationMs = lastInitDurationMs,
    )
    _status.update { it.copy(benchmarkReport = report) }
    return report
  }

  fun stopBenchmarkSession(): DeviceBenchmarkReport {
    val report = deviceBenchmarkSession.cancel("USER_STOPPED", appContext)
    _status.update { it.copy(benchmarkReport = report) }
    return report
  }

  suspend fun login(username: String, password: String, persist: Boolean = true): Result<String> {
    val s = _settings.value
    val result = backend.login(s.httpBaseUrl, username, password)
    result
      .onSuccess { resp ->
        token = resp.accessToken
        _status.update {
          it.copy(
            backend =
              it.backend.copy(
                loggedIn = true,
                username = resp.username,
                role = resp.role,
                lastError = null,
              )
          )
        }
        logbook.info(TAG, "Authenticated as ${resp.username} (${resp.role})")

        // Propagate token to subsystems
        videoTransport.updateToken(resp.accessToken)
        backendRadarClient.setCachedToken(resp.accessToken)

        if (_status.value.running) {
          openUplink(s)
        }

        if (persist) {
          settingsStore.update {
            it.copy(
              username = username,
              password = password,
              authToken = resp.accessToken,
              authRole = resp.role,
            )
          }
        }
      }
      .onFailure { e ->
        _status.update {
          it.copy(backend = it.backend.copy(loggedIn = false, lastError = BackendClient.describe(e)))
        }
        logbook.error(TAG, "Login failed: ${BackendClient.describe(e)}")
      }
    return result.map { it.accessToken }
  }

  fun logout() {
    token = null
    videoTransport.updateToken(null)
    backendRadarClient.setCachedToken(null)
    socket.close()
    _status.update {
      it.copy(
        backend = it.backend.copy(
          loggedIn = false,
          username = null,
          role = null,
          socket = io.github.invinciblexray.andropi.core.SocketState.Idle,
          txHz = 0f,
        )
      )
    }
    logbook.info(TAG, "Logged out — switched to standalone mode")
    scope.launch {
      settingsStore.update {
        it.copy(authToken = null, authRole = null, password = "")
      }
    }
  }

  suspend fun start(owner: LifecycleOwner) {
    if (_status.value.running) return
    val s = settingsStore.settings.first()
    _settings.value = s
    cameraOwner = owner
    _status.update { it.copy(running = true, startedAt = System.currentTimeMillis()) }
    logbook.info(TAG, "AndroPi starting — vehicle ${s.vehicleId}, backend ${s.httpBaseUrl}")

    network.start()
    battery.start()
    val safePitchOffset = if (kotlin.math.abs(s.pitchOffsetDeg) > 40f) 0f else s.pitchOffsetDeg
    val safeRollOffset = if (kotlin.math.abs(s.rollOffsetDeg) > 40f) 0f else s.rollOffsetDeg
    imu.setMountOffsets(safePitchOffset, safeRollOffset)
    imu.start()
    location.start()
    camera.refreshPermission()
    if (camera.hasPermission()) {
      startPhoneCamera(owner)
    } else {
      logbook.warn(TAG, "Camera permission missing — streaming will report NOT AVAILABLE")
    }
    applySimCamera(s)

    transport.open()

    ensureToken(s)
    probeHealth(s)
    openUplink(s)
    videoTransport.start(s.httpBaseUrl, token, s.vehicleId)

    if (token != null) {
      backendRadarClient.setCachedToken(token)
    } else if (s.phonePerceptionEnabled && s.hasCredentials) {
      scope.launch(Dispatchers.IO) {
        backendRadarClient.authenticate(s.toRadarConfig())
      }
    }

    startUplinkLoop()
    startHealthLoop()
    startNavigationLoop()
    scope.launch(Dispatchers.IO) { syncRemoteState() }
  }

  fun stop() {
    stopRemote()
    if (!_status.value.running) return
    logbook.info(TAG, "AndroPi stopping")
    flightRecorder.stop()
    navigator.setManualCommand(io.github.invinciblexray.andropi.core.model.MotionCommand.STOP)
    // The loop that drives goes on, and a goal kept here would set the rover off again after the next start.
    stopFollowing()
    navigator.clearGoal("AndroPi stopped")
    uplinkJob?.cancel()
    uplinkJob = null
    healthJob?.cancel()
    healthJob = null
    socket.close()
    videoTransport.stop()
    camera.stop()
    stopArCamera()
    simCamera.configure(null)
    imu.stop()
    location.stop()
    battery.stop()
    network.stop()
    txWindow.clear()
    cameraOwner = null
    _trackedObjects.value = emptyList()
    _semanticObjects.value = emptyList()
    _worldModel.value = null
    _status.update {
      it.copy(
        running = false,
        startedAt = null,
        backend = it.backend.copy(socket = io.github.invinciblexray.andropi.core.SocketState.Idle, txHz = 0f),
      )
    }
  }

  fun onPermissionsChanged() {
    camera.refreshPermission()
    if (!_status.value.running) return
    if (location.hasPermission()) location.start()
    val owner = cameraOwner ?: return
    if (camera.hasPermission() && !_status.value.camera.isActive) {
      scope.launch { startPhoneCamera(owner) }
    }
  }

  fun shutdown() {
    stop()
    stopRemote()
    transportSupervisorJob?.cancel()
    transportSupervisorJob = null
    navJob?.cancel()
    navJob = null
    transport.close()
    camera.shutdown()
    detector?.close()
    detector = null
  }

  private suspend fun ensureToken(s: NodeSettings) {
    if (token != null) return
    if (!s.authToken.isNullOrBlank()) {
      token = s.authToken
      _status.update {
        it.copy(
          backend = it.backend.copy(
            loggedIn = true,
            username = s.username,
            role = s.authRole ?: "operator",
            lastError = null,
          )
        )
      }
      videoTransport.updateToken(s.authToken)
      backendRadarClient.setCachedToken(s.authToken)
      logbook.info(TAG, "Restored stored auth token for ${s.username}")
      return
    }
    if (!s.hasCredentials) {
      logbook.info(TAG, "No stored credentials — running in standalone mode")
      return
    }
    login(s.username, s.password, persist = true)
  }

  private fun openUplink(s: NodeSettings) {
    val t = token
    if (t == null) {
      _status.update {
        it.copy(backend = it.backend.copy(socket = io.github.invinciblexray.andropi.core.SocketState.Idle))
      }
      return
    }
    _status.update { it.copy(backend = it.backend.copy(transport = io.github.invinciblexray.andropi.core.UplinkTransport.WEBSOCKET)) }
    socket.connect(s.wsIngestUrl, t, s.vehicleId)
  }

  fun retryUplink() {
    scope.launch {
      val s = _settings.value
      ensureToken(s)
      val t = token
      if (t == null) return@launch
      socket.connect(s.wsIngestUrl, t, s.vehicleId)
    }
  }

  private fun startUplinkLoop() {
    uplinkJob?.cancel()
    uplinkJob =
      scope.launch {
        while (isActive) {
          val s = _settings.value
          val started = System.currentTimeMillis()
          runCatching { tick(s, started) }
            .onFailure { logbook.error(TAG, "Uplink tick failed: ${BackendClient.describe(it)}") }
          val elapsed = System.currentTimeMillis() - started
          delay((s.telemetryIntervalMs - elapsed).coerceAtLeast(MIN_TICK_MS))
        }
      }
  }

  private suspend fun tick(s: NodeSettings, now: Long) {
    val current = _status.value
    val assembled =
      TelemetryAssembler.build(
        vehicleId = s.vehicleId,
        now = now,
        imu = current.imu,
        location = current.location,
        battery = current.battery,
        camera = current.camera,
        bridge = current.bridge,
        peakAccel = imu.consumePeakSample(),
        semanticObjects = if (s.phonePerceptionEnabled && current.camera.isActive) {
          _worldModel.value?.semanticObjects ?: emptyList()
        } else {
          emptyList()
        },
      )

    // In Simulator mode the phone is not on the rover: show only the simulated rover's readings.
    val simulated = current.simulatorMode
    val simulatedImu = current.bridge.telemetry.takeIf { assembled.bridgeFresh }
    val verdict =
      SafetyMirror.evaluate(
        pitchDeg = if (simulated) simulatedImu?.imuPitchDeg else assembled.frame.imuPitch,
        rollDeg = if (simulated) simulatedImu?.imuRollDeg else assembled.frame.imuRoll,
        accelMagG = if (simulated) null else assembled.accelMagG,
        minObstacleM = assembled.minObstacleM,
        bridgeConnected = assembled.bridgeFresh,
        visibility = if (simulated) null else assembled.frame.visibility,
      )

    _status.update {
      it.copy(
        mirror = verdict,
        imuSource = assembled.imuSource,
        bridgeFresh = assembled.bridgeFresh,
      )
    }

    if (current.backend.transport == io.github.invinciblexray.andropi.core.UplinkTransport.WEBSOCKET && socket.isConnected) {
      val sent = socket.send(assembled.frame)
      if (sent) {
        noteTx(now)
        _status.update {
          it.copy(
            backend =
              it.backend.copy(
                lastSentAt = now,
                framesSent = it.backend.framesSent + 1,
                txHz = currentTxHz(),
                lastError = null,
              )
          )
        }
      } else {
        _status.update {
          it.copy(backend = it.backend.copy(framesFailed = it.backend.framesFailed + 1))
        }
      }
    } else if (current.backend.loggedIn) {
      val t = token ?: return
      val res = backend.postTelemetry(s.httpBaseUrl, t, s.vehicleId, assembled.frame)
      res
        .onSuccess { ack ->
          noteTx(now)
          _status.update {
            it.copy(
              backend =
                it.backend.copy(
                  transport = io.github.invinciblexray.andropi.core.UplinkTransport.HTTP,
                  lastSentAt = now,
                  lastAcceptedAt = now,
                  framesSent = it.backend.framesSent + 1,
                  txHz = currentTxHz(),
                  lastError = null,
                )
            )
          }
          ack.commands.forEach { frame ->
            CommandFrame.from(frame, now)?.let { onCommand(it) }
          }
        }
        .onFailure { e ->
          _status.update {
            it.copy(
              backend =
                it.backend.copy(
                  framesFailed = it.backend.framesFailed + 1,
                  lastError = BackendClient.describe(e),
                )
            )
          }
        }
    }
  }

  private fun startHealthLoop() {
    healthJob?.cancel()
    healthJob =
      scope.launch {
        while (isActive) {
          delay(HEALTH_PROBE_INTERVAL_MS)
          val s = _settings.value
          if (s.isHostConfigured) probeHealth(s)
        }
      }
  }

  private suspend fun probeHealth(s: NodeSettings) {
    val res = backend.health(s.httpBaseUrl)
    res
      .onSuccess { (info, rtt) ->
        _status.update { it.copy(backend = it.backend.copy(latencyMs = rtt, lastError = null)) }
      }
      .onFailure { e ->
        _status.update {
          it.copy(backend = it.backend.copy(latencyMs = null, lastError = BackendClient.describe(e)))
        }
      }
  }

  fun setRoverMode(mode: io.github.invinciblexray.andropi.robot.mode.RobotMode) {
    if (_roverMode.value == mode) return
    val prevMode = _roverMode.value
    stopFollowing()
    _roverMode.value = mode
    if (prevMode == io.github.invinciblexray.andropi.robot.mode.RobotMode.AUTONOMOUS_NAVIGATION) {
      navigator.clearGoal()
    }
    if (prevMode == io.github.invinciblexray.andropi.robot.mode.RobotMode.MANUAL &&
      mode != io.github.invinciblexray.andropi.robot.mode.RobotMode.MANUAL
    ) {
      navigator.clearManualCommandForModeSwitch()
    }
  }

  fun setLocalGoal(xM: Float, yM: Float): String? {
    stopFollowing()
    val st = _status.value
    if (st.simulatorMode) {
      val problem = if (st.running) simCamera.state.value.problem() else "Press Start first."
      if (problem != null) return problem
    }
    val goal = io.github.invinciblexray.andropi.nav.model.LocalGoal(xM, yM)
    val wm = io.github.invinciblexray.andropi.nav.model.NavigationWorldModel(
      pose = localizer.localPoseFlow.value,
      spatialMap = spatialMapper.spatialMap.snapshot(),
      mapSummary = spatialMapper.mapStateFlow.value,
      geometryTrust = st.geometricVisionResult?.geometryTrust ?: io.github.invinciblexray.andropi.vision.GeometryTrustLevel.UNTRUSTED,
      motionState = st.geometricVisionResult?.motionState ?: io.github.invinciblexray.andropi.vision.MotionState.UNKNOWN,
      recommendedCorridor = st.geometricVisionResult?.recommendedCorridor ?: io.github.invinciblexray.andropi.vision.RecommendedCorridor.NONE_AVAILABLE,
      ttcResult = st.geometricVisionResult?.ttcResult,
      visualConfidence = st.geometricVisionResult?.motionConfidence ?: 0f,
    )
    val res = navigator.setGoal(goal, wm)
    Log.i("AUTONAV", "setLocalGoal(x=${"%.2f".format(xM)}, y=${"%.2f".format(yM)}): valid=${res.isValid}, reason=${res.reason}")
    return if (res.isValid) null else "Goal rejected: ${res.reason}"
  }

  fun returnHome(): String? = knownPlaces.where(0f, 0f, 0).let { (x, y) -> setLocalGoal(x, y) }

  fun refreshRemoteStatus() {
    _remoteHasKey.value = remoteKeyStore.hasPairingKey()
    _remoteServerRunning.value = remoteServer?.isRunning == true
  }

  fun ensureRemotePairingKey(): Boolean {
    if (remoteKeyStore.hasPairingKey()) {
      _remoteHasKey.value = true
      return true
    }
    val code = remoteKeyStore.generateAndStore() ?: return false
    code.clear()
    _remoteHasKey.value = true
    return true
  }

  fun loadRemotePairingCode(): String? {
    val code = remoteKeyStore.loadPairingCode() ?: return null
    return try {
      code.formatGrouped()
    } finally {
      code.clear()
    }
  }

  fun rotateRemotePairingCode(): String? {
    val code = remoteKeyStore.generateAndStore() ?: return null
    val formatted: String
    val newKey: io.github.invinciblexray.andropi.link.PairingKey
    try {
      formatted = code.formatGrouped()
      newKey = io.github.invinciblexray.andropi.link.Pairing.deriveKey(code)
    } finally {
      code.clear()
    }
    _remoteHasKey.value = true
    synchronized(remoteLock) {
      val server = remoteServer
      if (server != null && server.isRunning) {
        server.rotateKey(newKey)
      } else {
        newKey.clear()
      }
    }
    syncRemoteState()
    return formatted
  }

  fun syncRemoteState() = synchronized(remoteLock) {
    val st = _status.value
    val s = _settings.value
    _remoteHasKey.value = remoteKeyStore.hasPairingKey()
    if (!st.running || !s.remoteControlEnabled) {
      stopRemoteLocked()
      return
    }
    if (remoteServer?.isRunning == true && activeRemotePolicy == s.remoteLinkLossPolicy) {
      _remoteServerRunning.value = true
      return
    }
    val key = remoteKeyStore.loadPairingKey()
    if (key == null) {
      stopRemoteLocked()
      _remoteHasKey.value = false
      return
    }
    stopRemoteLocked()
    if (!_status.value.running || !_settings.value.remoteControlEnabled) {
      key.clear()
      return
    }
    val gate = io.github.invinciblexray.andropi.remote.RemoteGate(
      rover = buildRemotePort(),
      policy = s.remoteLinkLossPolicy,
      clockMs = { android.os.SystemClock.elapsedRealtime() },
      onStatus = { status -> remoteServer?.pushStatus(status) },
      logger = { msg -> logbook.info("REMOTE", msg) },
    )
    val server = io.github.invinciblexray.andropi.remote.RemoteServer(listener = gate)
    gate.start()
    if (!server.start(key)) {
      gate.stop()
      _remoteServerRunning.value = false
      return
    }
    remoteGate = gate
    remoteServer = server
    activeRemotePolicy = s.remoteLinkLossPolicy
    _remoteServerRunning.value = true
  }

  fun stopRemote() = synchronized(remoteLock) {
    stopRemoteLocked()
  }

  private fun stopRemoteLocked() {
    val server = remoteServer
    val gate = remoteGate
    remoteServer = null
    remoteGate = null
    activeRemotePolicy = null
    server?.stop()
    gate?.stop()
    _remoteServerRunning.value = false
  }

  private fun buildRemotePort(): io.github.invinciblexray.andropi.remote.RemoteRoverPort =
    object : io.github.invinciblexray.andropi.remote.RemoteRoverPort {
      override fun state(): io.github.invinciblexray.andropi.remote.RoverAppState {
        val now = System.currentTimeMillis()
        // Read before stop state to pair with AutonomousNavigator incrementing after transitioning to IDLE.
        val appliedClears = navigator.appliedClearCount
        val st = _status.value
        val nav = navigator.stateMachine.snapshot.value
        val safety = safetyController.safetyState.value
        val isStopped = navigator.isStoppedByOperator ||
          nav.state == io.github.invinciblexray.andropi.nav.state.NavigationState.ESTOP ||
          safety.isEmergencyStop
        val reasonText = nav.reason.ifBlank { safety.reasons.firstOrNull() ?: nav.state.label }
        val measuredFresh = latestGeoResultAtMs > 0L && (now - latestGeoResultAtMs) in 0..1_000L
        val speed = if (measuredFresh) geometricVisionPipeline.lastMeasuredForwardSpeedMps?.toDouble() ?: 0.0 else 0.0
        return io.github.invinciblexray.andropi.remote.RoverAppState(
          isStopped = isStopped,
          hasGoal = navigator.activeGoal.value != null,
          canDriveAlone = canDriveAlone(now),
          batteryPercent = st.battery.percent,
          speedMps = speed,
          reasonText = reasonText,
          isAutonomous = _roverMode.value == io.github.invinciblexray.andropi.robot.mode.RobotMode.AUTONOMOUS_NAVIGATION,
          appliedClears = appliedClears,
        )
      }

      override fun triggerEmergencyStop(reason: String) {
        navigator.triggerEmergencyStop(reason)
      }

      override fun requestClearEmergencyStop(): io.github.invinciblexray.andropi.remote.ClearResult {
        val now = System.currentTimeMillis()
        val isConnected = transport.status.value.isConnected
        if (!isConnected) return io.github.invinciblexray.andropi.remote.ClearResult(false, "Rover link is disconnected")
        val safety = safetyController.safetyState.value
        if (safety.isEmergencyStop) {
          return io.github.invinciblexray.andropi.remote.ClearResult(false, safety.reasons.firstOrNull() ?: "Safety fault still active")
        }
        if (safety.holdStill) {
          return io.github.invinciblexray.andropi.remote.ClearResult(false, safety.reasons.firstOrNull() ?: "Holding still; wait until clear")
        }
        val telemetryAgeMs = safety.telemetryTimestampMs?.let { now - it }
        if (telemetryAgeMs == null || telemetryAgeMs !in 0..1_000L) {
          return io.github.invinciblexray.andropi.remote.ClearResult(false, "Rover telemetry is stale")
        }
        if ((now - safety.evaluatedAtMs) !in 0..1_000L) {
          return io.github.invinciblexray.andropi.remote.ClearResult(false, "Safety state is stale")
        }
        val rawWm = _worldModel.value
          ?: return io.github.invinciblexray.andropi.remote.ClearResult(false, "Camera data is not ready")
        val activeManager = transport as? io.github.invinciblexray.andropi.robot.transport.RoverTransportManager
        val simulated = activeManager?.simulatorMode == true
        val esp32State = activeManager?.latestTelemetry ?: _status.value.bridge.telemetry?.toSensorState()
        val wm = io.github.invinciblexray.andropi.nav.safety.RoverSafetyInputs.select(
          simulatorMode = simulated,
          hasGoal = navigator.activeGoal.value != null,
          worldModel = rawWm,
          phone = null,
          visibilityScore = null,
          rover = esp32State,
        ).worldModel
        if ((now - wm.timestampMs) !in 0..1_000L) {
          return io.github.invinciblexray.andropi.remote.ClearResult(false, "Camera data is stale")
        }
        if (wm.pose.trackingState == io.github.invinciblexray.andropi.localization.TrackingQuality.LOST) {
          return io.github.invinciblexray.andropi.remote.ClearResult(false, "Position tracking is lost")
        }
        if (wm.geometryTrust == io.github.invinciblexray.andropi.vision.GeometryTrustLevel.UNTRUSTED) {
          return io.github.invinciblexray.andropi.remote.ClearResult(false, wm.visionProblem ?: "Camera geometry untrusted")
        }
        navigator.clearEmergencyStop()
        return io.github.invinciblexray.andropi.remote.ClearResult(true)
      }

      override fun cancelPendingClear() {
        navigator.cancelPendingClear()
      }

      override fun setRemoteManualCommand(linearMps: Float, angularRadS: Float, holdMs: Long) {
        navigator.setRemoteManualCommand(
          io.github.invinciblexray.andropi.core.model.MotionCommand(
            linearVelocityMps = linearMps,
            angularVelocityRadS = angularRadS,
            source = io.github.invinciblexray.andropi.nav.AutonomousNavigator.REMOTE_MANUAL,
          ),
          holdMs = holdMs,
        )
      }

      override fun clearRemoteManualCommand() {
        navigator.clearRemoteManualCommand()
      }

      override fun enterAutonomousKeepGoal(): String? {
        if (!_status.value.running) return "Press Start first."
        setRoverMode(io.github.invinciblexray.andropi.robot.mode.RobotMode.AUTONOMOUS_NAVIGATION)
        return null
      }

      override fun enterAutonomousGoHome(): String? {
        if (!_status.value.running) return "Press Start first."
        if (_status.value.simulatorMode) {
          simCamera.state.value.problem()?.let { return it }
        }
        setRoverMode(io.github.invinciblexray.andropi.robot.mode.RobotMode.AUTONOMOUS_NAVIGATION)
        return returnHome()
      }

      override fun enterManual() {
        setRoverMode(io.github.invinciblexray.andropi.robot.mode.RobotMode.MANUAL)
      }
    }

  private fun canDriveAlone(nowMs: Long): Boolean = runCatching {
    val st = _status.value
    if (!st.running || !transport.status.value.isConnected) return false
    if (navigator.isStoppedByOperator) return false
    val navState = navigator.stateMachine.currentState
    if (navState == io.github.invinciblexray.andropi.nav.state.NavigationState.ESTOP ||
      navState == io.github.invinciblexray.andropi.nav.state.NavigationState.FAULT ||
      navState == io.github.invinciblexray.andropi.nav.state.NavigationState.LINK_LOST
    ) return false
    val safety = safetyController.safetyState.value
    if (safety.isEmergencyStop || safety.holdStill || safety.firmwareEstopLatched != false) return false
    val telemetryAgeMs = safety.telemetryTimestampMs?.let { nowMs - it } ?: return false
    if (telemetryAgeMs !in 0..1_000L || (nowMs - safety.evaluatedAtMs) !in 0..1_000L) return false
    val geo = latestGeoResult ?: return false
    if (geo.geometryTrust == io.github.invinciblexray.andropi.vision.GeometryTrustLevel.UNTRUSTED) return false
    val cameraOk = if (st.simulatorMode) {
      val sim = simCamera.state.value
      sim.isSteady(nowMs) &&
        sim.evidenceTimeMs(latestGeoResultAtMs, nowMs).let { it > 0L && (nowMs - it) in 0..1_000L } &&
        sim.visibility?.score?.let { it >= safetyController.config.minVisibilityScore } == true
    } else {
      st.camera.isActive &&
        latestGeoResultAtMs > 0L && (nowMs - latestGeoResultAtMs) in 0..1_000L &&
        st.camera.visibility?.score?.let { it >= safetyController.config.minVisibilityScore } == true
    }
    if (!cameraOk) return false
    localizer.localPoseFlow.value.trackingState == io.github.invinciblexray.andropi.localization.TrackingQuality.TRACKING
  }.getOrDefault(false)

  /** Operator's "Follow me". Returns why it cannot, or null when it started. */
  fun startFollowing(): String? {
    if (_status.value.simulatorMode) return "Follow me needs the phone's own camera; the simulator shows no people to recognise."
    if (!_status.value.running) return "Press Start first."
    if (!_settings.value.phonePerceptionEnabled || detector == null) return "Turn on detection on the phone in Settings first."
    if (navigator.stateMachine.currentState == io.github.invinciblexray.andropi.nav.state.NavigationState.ESTOP) return "Clear the emergency stop first."
    navigator.clearGoal()
    followMe.start()
    _followStatus.value = "Looking for a person to follow"
    return null
  }

  fun stopFollowing() {
    if (!followMe.isActive) return
    followMe.stop()
    _followStatus.value = null
    navigator.clearGoal()
  }

  /** Only moves the goal; planner, arbiter and safety gate decide about every command as always. */
  private fun followStep(worldModel: io.github.invinciblexray.andropi.nav.model.NavigationWorldModel, nowMs: Long) {
    if (!followMe.isActive) return
    val nav = navigator.stateMachine.snapshot.value
    val gaveUp = navigator.isHeldTooLong ||
      nav.state == io.github.invinciblexray.andropi.nav.state.NavigationState.ESTOP ||
      nav.state == io.github.invinciblexray.andropi.nav.state.NavigationState.LINK_LOST ||
      (navigator.activeGoal.value == null && nav.state == io.github.invinciblexray.andropi.nav.state.NavigationState.LOCALIZATION_LOST)
    if (gaveUp) {
      stopFollowing()
      logbook.warn(TAG, "Follow me ended: ${if (navigator.isHeldTooLong) "the rover had to hold still for too long" else nav.reason}")
      return
    }
    when (val step = followMe.step(worldModel.semanticObjects, worldModel.pose, nowMs)) {
      is io.github.invinciblexray.andropi.nav.FollowMe.Step.GoTo -> {
        val res = navigator.moveGoal(step.goal, worldModel, nowMs)
        _followStatus.value = if (res.isValid) "Following" else "Cannot go there: ${res.reason}"
        if (!res.isValid) navigator.clearGoal("Follow me: ${res.reason}")
      }
      io.github.invinciblexray.andropi.nav.FollowMe.Step.KeepGoal -> Unit
      is io.github.invinciblexray.andropi.nav.FollowMe.Step.Wait -> {
        _followStatus.value = step.reason
        if (navigator.activeGoal.value != null) navigator.clearGoal(step.reason)
      }
      is io.github.invinciblexray.andropi.nav.FollowMe.Step.GaveUp -> {
        _followStatus.value = null
        navigator.clearGoal(step.reason)
        logbook.warn(TAG, "Follow me ended: ${step.reason}")
      }
    }
  }

  private fun startNavigationLoop() {
    navJob?.cancel()
    navJob = scope.launch {
      var tickCount = 0L
      while (isActive) {
        tickCount++
        val now = System.currentTimeMillis()
        val geo = latestGeoResult
        val activeTransport: io.github.invinciblexray.andropi.robot.transport.RobotTransport =
          (runCatching { transport }.getOrNull() ?: commandSender.transport)
        val isConnected = activeTransport.status.value.isConnected
        val activeManager = activeTransport as? io.github.invinciblexray.andropi.robot.transport.RoverTransportManager
        val simulated = activeManager?.simulatorMode == true
        val simView = if (simulated) simCamera.state.value else null

        val currentPose = localizer.localPoseFlow.value
        val semantic = io.github.invinciblexray.andropi.nav.model.ObjectWorldProjection.projectTracks(
          tracks = if (simulated) emptyList() else _trackedObjects.value,
          pose = currentPose,
          nowMs = now,
        )

        // Whatever goes wrong with these hints, the loop that carries every stop goes on.
        val hints = runCatching {
          thingMemory.add(semantic)
          _things.value = thingMemory.things(now)
          thingMemory.hints(now)
        }.getOrDefault(emptyList())

        val seenNow = if (simView != null) simView.visibility else _status.value.camera.let { c -> c.visibility.takeIf { c.isActive } }
        val seenWorld = io.github.invinciblexray.andropi.nav.model.NavigationWorldModel(
          // Steer by where the rover points now, not by where it pointed when the picture was taken.
          // Without a gyro the loop must go on: it also carries every stop.
          pose = currentPose.turnedBy(
            runCatching {
              if (simulated) simCamera.turnSince(currentPose.timestampNs) else imu.turnSince(currentPose.timestampNs)
            }.getOrNull(),
          ),
          // Planner works on a consistent copy; the camera thread keeps writing the live map.
          spatialMap = spatialMapper.spatialMap.snapshot().also { it.earlierPoints += hints },
          mapSummary = spatialMapper.mapStateFlow.value,
          geometryTrust = geo?.geometryTrust ?: io.github.invinciblexray.andropi.vision.GeometryTrustLevel.UNTRUSTED,
          motionState = geo?.motionState ?: io.github.invinciblexray.andropi.vision.MotionState.UNKNOWN,
          recommendedCorridor = geo?.recommendedCorridor ?: io.github.invinciblexray.andropi.vision.RecommendedCorridor.CENTER,
          isKnownThingAhead = geo?.isKnownThingAhead == true,
          isWayAheadUnmeasured = geo?.isWayAheadUnmeasured == true,
          isStandingAllowance = geo?.isStandingAllowance == true,
          isNothingToFollow = geo?.isNothingToFollow == true && seenNow?.isDark == false,
          wallFeet = geo?.wallFeet,
          wallFeetPose = geo?.localPose,
          ttcResult = geo?.ttcResult,
          visualConfidence = geo?.motionConfidence ?: 0f,
          roverSize = spatialMapper.obstacles.roverSize, // as the map was made with
          // Age of the PERCEPTION evidence, not of this tick: if the camera / vision pipeline
          // stalls, the safety gate's staleness check must trip (0 = no result yet = stale).
          timestampMs = when {
            geo == null -> 0L
            simView != null -> simView.evidenceTimeMs(latestGeoResultAtMs, now)
            else -> latestGeoResultAtMs
          },
          semanticObjects = semantic,
          visionProblem = geo?.problem,
        )
        // Like everything extra in this loop it must never stop the loop: that carries every stop.
        val worldModel = runCatching {
          io.github.invinciblexray.andropi.rust.NativeDecide.unless(navigator.isStoppedByOperator) {
          navigator.losingSight.look(seenNow?.score, seenNow?.timestamp ?: 0L)
          if (navigator.activeGoal.value == null) seenWorld else navigator.losingSight.applyTo(
            seenWorld,
            droveForward = commandSender.lastSentMotion?.let { io.github.invinciblexray.andropi.nav.safety.LosingSight.isDrivingForward(it.linearMps, it.angularRadS) } == true,
            nowMs = now,
          )
          }
        }.getOrDefault(seenWorld)

        _worldModel.value = worldModel
        _semanticObjects.value = semantic
        // A mistake in following must never stop this loop: it also carries every stop.
        runCatching { followStep(worldModel, now) }.onFailure { runCatching { stopFollowing() } }

        val currentStatus = _status.value
        val latestTransportTelemetry = activeManager?.latestTelemetry
        val bridgeTelemetry = currentStatus.bridge.telemetry
        val esp32State = if (isConnected) {
          latestTransportTelemetry ?: bridgeTelemetry?.toSensorState()
        } else null
        if (esp32State != null && now - esp32State.timestampMs in -1_000L..500L) {
          spatialMapper.obstacles.addRange(
            listOfNotNull(esp32State.ultrasonicFrontM, esp32State.tofFrontM).minOrNull(), worldModel.pose, now,
          )
          // Learning must never stop this loop: it also carries every stop.
          runCatching { selfCalibration.distance.add(worldModel.pose, listOfNotNull(esp32State.ultrasonicFrontM, esp32State.tofFrontM).minOrNull()) }
        }

        val imuState = currentStatus.imu
        sensorRegistry.onPhoneImu(
          usable = imuState.availability.isUsable,
          pitchDeg = imuState.reading?.pitchDeg,
          rollDeg = imuState.reading?.rollDeg,
          nowMs = now,
        )
        val phoneState = io.github.invinciblexray.andropi.core.model.PhoneSensorState(
          imuStatus = if (imuState.availability.isUsable) io.github.invinciblexray.andropi.core.model.SensorStatus.ACTIVE else io.github.invinciblexray.andropi.core.model.SensorStatus.WAITING,
          imu = imuState.reading,
          timestampMs = now,
        )

        val visibilityScore = currentStatus.camera.visibility?.score.takeIf { currentStatus.camera.isActive }

        val safetyInputs = io.github.invinciblexray.andropi.nav.safety.RoverSafetyInputs.select(
          simulatorMode = simulated,
          hasGoal = navigator.activeGoal.value != null,
          worldModel = worldModel,
          phone = if (simView != null) simView.phoneState(now) else phoneState,
          visibilityScore = if (simView != null) simView.visibility?.score else visibilityScore,
          rover = esp32State,
        )

        val safetyState = safetyController.evaluate(
          esp32 = esp32State,
          phone = safetyInputs.phone,
          visibilityScore = safetyInputs.visibilityScore,
          isTransportConnected = isConnected,
          nowMs = now,
        )

        runCatching {
          navigator.tick(
            worldModel = safetyInputs.worldModel,
            safetyState = safetyState,
            isTransportConnected = isConnected,
            nowMs = now,
          )
        }.onSuccess { arbitrated ->
          val linear = arbitrated.command.linearVelocityMps
          val angular = arbitrated.command.angularVelocityRadS
          val manualRequest = navigator.pendingManualCommand
          val hasManualMotionRequest = manualRequest != null &&
            (manualRequest.linearVelocityMps != 0f || manualRequest.angularVelocityRadS != 0f)
          val hasMotionRequest = linear != 0f || angular != 0f || arbitrated.command.emergencyStop || hasManualMotionRequest
          val verdict = navigator.lastSafetyVerdict.value
          // Whatever goes wrong with a recording, the loop that stops the rover goes on.
          runCatching { if (flightRecorder.isRecording) recordTick(now, worldModel, arbitrated, verdict, esp32State, safetyState, isConnected) }
          if (hasMotionRequest && verdict != null) {
            val diagnostic = "DECISION input=${manualRequest?.source ?: "none"} requested_manual=(v=${manualRequest?.linearVelocityMps},w=${manualRequest?.angularVelocityRadS}) " +
              "priority=${arbitrated.activePriority} reason=${arbitrated.reason} " +
              "requested=(v=$linear,w=$angular) gate=${verdict.action} safe=(v=${verdict.safeCommand.linearVelocityMps},w=${verdict.safeCommand.angularVelocityRadS}) " +
              "gate_reasons=${verdict.reasons.joinToString("|")} transport_connected=$isConnected"
            if (diagnostic != lastMotionDecisionDiagnostic) {
              runCatching {
                logbook.info("MOTION", diagnostic)
                Log.i("MOTION", diagnostic)
              }
              lastMotionDecisionDiagnostic = diagnostic
            }
          } else {
            lastMotionDecisionDiagnostic = null
          }
        }.onFailure { error ->
          runCatching {
            logbook.error("MOTION", "Navigation command tick failed: ${error.message} -> sending STOP")
            Log.e("MOTION", "Navigation command tick failed: ${error.message}", error)
          }
          // Never leave the last motion running on a failed tick (firmware ttl is only a backstop).
          runCatching {
            commandSender.sendCommand(
              // A plain STOP latches nothing: what the operator pressed must reach the rover all the same.
              (if (navigator.isStoppedByOperator) io.github.invinciblexray.andropi.core.model.MotionCommand.EMERGENCY_STOP
              else io.github.invinciblexray.andropi.core.model.MotionCommand.STOP).copy(source = "NAV_TICK_FAILED"),
              now,
              force = true,
            )
          }
        }

        val gateProblem = io.github.invinciblexray.andropi.rust.NativeGate.problem
        if (gateProblem != null && gateProblem != loggedGateProblem) runCatching { logbook.warn("SAFETY", gateProblem) }
        loggedGateProblem = gateProblem

        val hasGoal = navigator.activeGoal.value != null
        if (hadGoal && !hasGoal) {
          runCatching { learnFromDrive(simulated) }
          runCatching { saveRoom(simulated) }
        }
        hadGoal = hasGoal

        if (simView != null && tickCount % 2 == 0L) runCatching { reportBelief(worldModel) }

        delay(100L) // 10 Hz navigation tick
      }
    }
  }

  private fun recordTick(
    now: Long,
    worldModel: io.github.invinciblexray.andropi.nav.model.NavigationWorldModel,
    asked: io.github.invinciblexray.andropi.nav.arbiter.ArbitratedCommand,
    verdict: io.github.invinciblexray.andropi.nav.safety.SafetyGateVerdict?,
    rover: io.github.invinciblexray.andropi.core.model.Esp32SensorState?,
    safety: io.github.invinciblexray.andropi.core.model.SafetyState,
    connected: Boolean,
  ) {
    val nav = navigator.stateMachine.snapshot.value
    val goal = navigator.activeGoal.value
    flightRecorder.tick(
      io.github.invinciblexray.andropi.flight.FlightTick(
        ms = now, state = nav.state.name, reason = nav.reason,
        x = worldModel.pose.xM, y = worldModel.pose.yM, yawDeg = worldModel.pose.yawDeg,
        goalX = goal?.targetX, goalY = goal?.targetY,
        askedV = asked.command.linearVelocityMps, askedW = asked.command.angularVelocityRadS,
        sentV = verdict?.safeCommand?.linearVelocityMps ?: 0f, sentW = verdict?.safeCommand?.angularVelocityRadS ?: 0f,
        gate = verdict?.action?.name, gateReasons = verdict?.reasons.orEmpty(),
        ultrasonicM = rover?.ultrasonicFrontM, tofM = rover?.tofFrontM,
        connected = connected, estop = safety.isEmergencyStop,
      ),
    )
  }

  /** Lets the simulator draw what the app believes next to the truth. */
  private fun reportBelief(worldModel: io.github.invinciblexray.andropi.nav.model.NavigationWorldModel) {
    val run = simCamera.run ?: return
    val nav = navigator.stateMachine.snapshot.value
    simCamera.sendBelief(
      io.github.invinciblexray.andropi.sim.SimBelief.encode(
        run = run,
        originTMs = simCamera.originTMs,
        pose = worldModel.pose,
        map = worldModel.spatialMap,
        goal = navigator.activeGoal.value,
        path = navigator.activePath.value,
        navState = nav.state.name,
        navReason = nav.reason,
      ),
    )
  }

  private fun onCommand(cmd: CommandFrame) {
    logbook.warn(TAG, "Command received: ${cmd.type} (val=${cmd.value}) [seq=${cmd.seq}]")
    _status.update {
      val count = it.bridge.commandsForwarded + 1
      it.copy(
        backend = it.backend.copy(lastCommand = cmd, lastCommandAt = System.currentTimeMillis()),
        bridge = it.bridge.copy(commandsForwarded = count),
      )
    }

    when (cmd.type) {
      "EMERGENCY_STOP" -> navigator.triggerEmergencyStop("Remote emergency stop command received")
      "CLEAR_ESTOP" -> navigator.clearEmergencyStop()
      // A held button of the backend: without a new command the rover stops, also when the link is gone.
      "STOP" -> remoteManual(0f, 0f)
      "MOVE_FORWARD", "SET_SPEED" -> remoteManual(cmd.value ?: 0.35f, 0f)
      "MOVE_BACKWARD" -> remoteManual(-(cmd.value ?: 0.35f), 0f)
      "TURN_LEFT" -> remoteManual(0f, 0.8f)
      "TURN_RIGHT" -> remoteManual(0f, -0.8f)
      else -> {
        // Informational or ping downlink frame
      }
    }
  }

  private fun remoteManual(linearMps: Float, angularRadS: Float) = navigator.setManualCommand(
    io.github.invinciblexray.andropi.core.model.MotionCommand(linearVelocityMps = linearMps, angularVelocityRadS = angularRadS, source = io.github.invinciblexray.andropi.nav.AutonomousNavigator.REMOTE_MANUAL),
    holdMs = io.github.invinciblexray.andropi.nav.AutonomousNavigator.REMOTE_HOLD_MS,
  )

  private fun noteTx(now: Long) {
    txWindow.addLast(now)
    while (txWindow.size > TX_WINDOW_SIZE) txWindow.removeFirst()
  }

  private fun currentTxHz(): Float {
    if (txWindow.size < 2) return 0f
    val span = txWindow.last() - txWindow.first()
    if (span <= 0) return 0f
    return (txWindow.size - 1) * 1000f / span
  }

  companion object {
    private const val TAG = "AndroPiController"
    private const val SETTINGS_SETTLE_MS = 1_500L
    private const val MIN_TICK_MS = 50L
    /** Measured on the Redmi Note 7 Pro: closing the camera takes 0.8 s. */
    private const val CAMERA_LET_GO_MS = 1_200L
    private const val MAX_AR_STOPS = 5
    private const val HEALTH_PROBE_INTERVAL_MS = 5_000L
    private const val TX_WINDOW_SIZE = 10
  }
}
