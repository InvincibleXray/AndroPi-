package io.github.invinciblexray.andropi.ui

import io.github.invinciblexray.andropi.core.model.RoverSize
import android.app.Application
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import io.github.invinciblexray.andropi.AndroPiApp
import io.github.invinciblexray.andropi.core.CameraResolution
import io.github.invinciblexray.andropi.core.LogEntry
import io.github.invinciblexray.andropi.core.LogLevel
import io.github.invinciblexray.andropi.core.NodeSettings
import io.github.invinciblexray.andropi.core.AndroPiService
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.robot.mode.RobotMode
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.SharingStarted
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.combine
import kotlinx.coroutines.flow.stateIn
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext

enum class AndroPiTab(val label: String) {
  ROVER_BRAIN("Drive"),
  DIAGNOSTICS("Camera"),
  TELEMETRY("Sensors"),
  LOGS("Logs"),
  SETTINGS("Settings"),
}

/**
 * ViewModel powering the unified Rover Brain Android interface.
 */
class AndroPiViewModel(app: Application) : AndroidViewModel(app) {

  private val controller = AndroPiApp.controllerOf(app)
  private var autoStartChecked = false

  val status = controller.status
  val settings = controller.settings
  val trackedObjects = controller.trackedObjects
  val worldModel = controller.worldModel
  val semanticObjects = controller.semanticObjects
  val log = controller.logbook.log
  val droppedLogCount = controller.logbook.droppedCount
  val camera = controller.camera

  // Phase 5 Localization & Mapping Runtime Bindings
  val localPose = controller.localizer.localPoseFlow
  val simCameraState = controller.simCamera.state
  val mapState = controller.spatialMapper.mapStateFlow
  val spatialMap = controller.spatialMapper.spatialMap
  val landmarkManager = controller.localizer.landmarkManager

  // Phase 6 Autonomous Navigation Runtime Bindings
  val navigator = controller.navigator
  val navigationState = controller.navigator.stateMachine.snapshot
  val activeGoal = controller.navigator.activeGoal
  val activePath = controller.navigator.activePath
  val lastArbitratedCommand = controller.navigator.lastArbitratedCommand
  val lastSafetyVerdict = controller.navigator.lastSafetyVerdict

  // Optional rover sensors (firmware auto-detect) + phone IMU
  val sensorPanel = controller.sensorRegistry.state

  private val _tab = MutableStateFlow(AndroPiTab.ROVER_BRAIN)
  val tab: StateFlow<AndroPiTab> = _tab.asStateFlow()

  private val _showBoundingBoxes = MutableStateFlow(true)
  val showBoundingBoxes: StateFlow<Boolean> = _showBoundingBoxes.asStateFlow()

  private val _showGrid = MutableStateFlow(false)
  val showGrid: StateFlow<Boolean> = _showGrid.asStateFlow()

  private val _isTorchEnabled = MutableStateFlow(false)
  val isTorchEnabled: StateFlow<Boolean> = _isTorchEnabled.asStateFlow()

  private val _selectedTargetId = MutableStateFlow<String?>(null)
  val selectedTargetId: StateFlow<String?> = _selectedTargetId.asStateFlow()

  private val _centerOnRover = MutableStateFlow(true)
  val centerOnRover: StateFlow<Boolean> = _centerOnRover.asStateFlow()

  private val _showCameraPip = MutableStateFlow(false)
  val showCameraPip: StateFlow<Boolean> = _showCameraPip.asStateFlow()

  private val _mapZoom = MutableStateFlow(1.0f)
  val mapZoom: StateFlow<Float> = _mapZoom.asStateFlow()

  private val _busy = MutableStateFlow(false)
  val busy: StateFlow<Boolean> = _busy.asStateFlow()

  private val _message = MutableStateFlow<String?>(null)
  val message: StateFlow<String?> = _message.asStateFlow()

  private val _now = MutableStateFlow(System.currentTimeMillis())
  val now: StateFlow<Long> = _now.asStateFlow()

  // Phase 7 Robot Mode State Flow
  private val _roverMode = MutableStateFlow(RobotMode.MANUAL)
  val roverMode: StateFlow<RobotMode> = _roverMode.asStateFlow()

  // Phase 7 Log Filtering State Flows
  private val _logFilterLevel = MutableStateFlow<LogLevel?>(null)
  val logFilterLevel: StateFlow<LogLevel?> = _logFilterLevel.asStateFlow()

  private val _logFilterTag = MutableStateFlow<String?>(null)
  val logFilterTag: StateFlow<String?> = _logFilterTag.asStateFlow()

  private val _suppressHttpErrors = MutableStateFlow(false)
  val suppressHttpErrors: StateFlow<Boolean> = _suppressHttpErrors.asStateFlow()

  private val _logSearchQuery = MutableStateFlow("")
  val logSearchQuery: StateFlow<String> = _logSearchQuery.asStateFlow()

  val filteredLogs: StateFlow<List<LogEntry>> = combine(
    log,
    _logFilterLevel,
    _logFilterTag,
    _suppressHttpErrors,
    _logSearchQuery,
  ) { list, level, tag, suppressHttp, query ->
    list.filter { entry ->
      val matchesLevel = level == null || entry.level == level
      val matchesTag = tag == null || entry.tag.equals(tag, ignoreCase = true)
      val notSuppressed = !suppressHttp || !(
        entry.tag.contains("HTTP", ignoreCase = true) ||
        entry.tag.contains("UPLINK", ignoreCase = true) ||
        entry.message.contains("Failed to connect", ignoreCase = true) ||
        entry.message.contains("10.144.146.199", ignoreCase = true)
      )
      val matchesQuery = query.isBlank() ||
        entry.message.contains(query, ignoreCase = true) ||
        entry.tag.contains(query, ignoreCase = true)
      matchesLevel && matchesTag && notSuppressed && matchesQuery
    }
  }.stateIn(viewModelScope, SharingStarted.WhileSubscribed(5_000), emptyList())

  init {
    viewModelScope.launch {
      while (isActive) {
        _now.value = System.currentTimeMillis()
        delay(1_000)
      }
    }
  }

  fun selectTab(tab: AndroPiTab) {
    _tab.value = tab
  }

  fun toggleBoundingBoxes() {
    _showBoundingBoxes.value = !_showBoundingBoxes.value
  }

  fun toggleGrid() {
    _showGrid.value = !_showGrid.value
  }

  fun toggleTorch() {
    _isTorchEnabled.value = !_isTorchEnabled.value
  }

  fun selectTarget(id: String?) {
    _selectedTargetId.value = id
  }

  fun consumeMessage() {
    _message.value = null
  }

  fun toggleCenterOnRover() {
    _centerOnRover.value = !_centerOnRover.value
  }

  fun toggleCameraPip() {
    _showCameraPip.value = !_showCameraPip.value
  }

  fun cycleMapZoom() {
    _mapZoom.value = when (_mapZoom.value) {
      1.0f -> 1.5f
      1.5f -> 2.0f
      2.0f -> WHOLE_MAP_ZOOM
      else -> 1.0f
    }
  }

  fun resetLocalizationAndMap() {
    controller.resetLocalizationAndMap()
    _message.value = "Localization origin and local map reset"
  }

  val followStatus = controller.followStatus
  val things = controller.things

  fun startFollowing() {
    _message.value = controller.startFollowing() ?: "Following: walk slowly, 1 to 2 m ahead of the phone"
  }

  fun stopFollowing() {
    controller.stopFollowing()
    _message.value = "Stopped following"
  }

  /** Back to where the map started, as far as known floor tells where that is by now. */
  fun returnHome() = controller.knownPlaces.where(0f, 0f, 0).let { (x, y) -> setLocalGoal(x, y) }

  fun setLocalGoal(xM: Float, yM: Float) {
    controller.stopFollowing()
    val status = controller.status.value
    if (status.simulatorMode) {
      val problem = if (status.running) controller.simCamera.state.value.problem() else "Press Start first."
      if (problem != null) {
        _message.value = problem
        return
      }
    }
    val goal = io.github.invinciblexray.andropi.nav.model.LocalGoal(xM, yM)
    val wm = io.github.invinciblexray.andropi.nav.model.NavigationWorldModel(
      pose = localPose.value,
      spatialMap = spatialMap.snapshot(), // consistent copy (camera thread writes the live map)
      mapSummary = mapState.value,
      geometryTrust = controller.status.value.geometricVisionResult?.geometryTrust ?: io.github.invinciblexray.andropi.vision.GeometryTrustLevel.UNTRUSTED,
      motionState = controller.status.value.geometricVisionResult?.motionState ?: io.github.invinciblexray.andropi.vision.MotionState.UNKNOWN,
      recommendedCorridor = controller.status.value.geometricVisionResult?.recommendedCorridor ?: io.github.invinciblexray.andropi.vision.RecommendedCorridor.NONE_AVAILABLE,
      ttcResult = controller.status.value.geometricVisionResult?.ttcResult,
      visualConfidence = controller.status.value.geometricVisionResult?.motionConfidence ?: 0f,
    )
    val res = controller.navigator.setGoal(goal, wm)
    android.util.Log.i("AUTONAV", "setLocalGoal(x=${"%.2f".format(xM)}, y=${"%.2f".format(yM)}): valid=${res.isValid}, reason=${res.reason}")
    if (res.isValid) {
      _message.value = "Local goal set to (${"%.1f".format(xM)}m, ${"%.1f".format(yM)}m)"
    } else {
      _message.value = "Goal rejected: ${res.reason}"
    }
  }

  fun clearLocalGoal() {
    controller.stopFollowing()
    controller.navigator.clearGoal()
    _message.value = "Local goal cleared"
  }

  fun triggerEmergencyStop() {
    controller.navigator.triggerEmergencyStop("Operator E-Stop button pressed")
    _message.value = "EMERGENCY STOP TRIGGERED"
  }

  fun setRoverSensorEnabled(sensorId: String, on: Boolean) {
    controller.setRoverSensorEnabled(sensorId, on)
    _message.value = "Sensor $sensorId -> ${if (on) "ON" else "OFF"} (waiting for rover confirmation)"
  }

  fun rescanRoverSensors() {
    controller.rescanRoverSensors()
    _message.value = "Re-scanning rover sensors…"
  }

  fun clearEmergencyStop() {
    controller.navigator.clearEmergencyStop()
    _message.value = "Emergency Stop Cleared"
  }

  fun signIn(host: String, port: Int, vehicleId: String, username: String, password: String) {
    if (_busy.value) return
    viewModelScope.launch {
      _busy.value = true
      controller.applyConnection(host, port, vehicleId)
      controller
        .login(username, password)
        .onSuccess { _message.value = "Signed in as $username" }
        .onFailure { _message.value = "Sign-in failed: ${it.message ?: "unknown error"}" }
      _busy.value = false
    }
  }

  fun signOut() {
    controller.logout()
    _message.value = "Signed out"
  }

  fun startNode() {
    AndroPiService.start(getApplication())
  }

  fun stopNode() {
    AndroPiService.stop(getApplication())
  }

  fun calibrateLevel() {
    viewModelScope.launch {
      val ok = controller.calibrateLevel()
      _message.value = if (ok) "Mount level calibrated" else "IMU not available for calibration"
    }
  }

  fun togglePhonePerception(enabled: Boolean) {
    viewModelScope.launch {
      controller.updateSettings { it.copy(phonePerceptionEnabled = enabled) }
      _message.value = if (enabled) "On-Device Neural Perception Enabled" else "Server-Side Perception Active"
    }
  }

  fun toggleUseCamera2(enabled: Boolean) {
    viewModelScope.launch {
      controller.updateSettings { it.copy(useCamera2 = enabled) }
      _message.value = if (enabled) "Camera2 API Requested (Fallback to CameraX on failure)" else "CameraX Engine Active"
    }
  }

  fun selectDetectorModel(modelId: io.github.invinciblexray.andropi.perception.model.DetectorModelId) {
    viewModelScope.launch {
      controller.updateSettings { it.copy(selectedDetectorModel = modelId) }
      _message.value = "Selected detector: ${modelId.displayName}"
    }
  }

  fun startBenchmark(durationSeconds: Long = 60L) {
    val report = controller.startBenchmarkSession(durationMs = durationSeconds * 1000L)
    _message.value = "Benchmark started: ${report.runId} (${report.modelId.displayName})"
  }

  fun stopBenchmark() {
    val report = controller.stopBenchmarkSession()
    _message.value = "Benchmark stopped: ${report.benchmarkStatus.label}"
  }

  fun exportBenchmarkJson(): String? {
    return status.value.benchmarkReport?.toJsonString()
  }

  fun updateSettings(
    host: String,
    port: Int,
    vehicleId: String,
    username: String = settings.value.username,
    password: String = settings.value.password,
    cameraRes: CameraResolution,
    cameraHz: Float,
    telemetryHz: Float,
    phonePerception: Boolean,
    useCamera2: Boolean = settings.value.useCamera2,
    selectedModel: io.github.invinciblexray.andropi.perception.model.DetectorModelId = settings.value.selectedDetectorModel,
  ) {
    viewModelScope.launch {
      controller.updateSettings {
        it.copy(
          backendHost = host.trim(),
          backendPort = port,
          vehicleId = vehicleId.trim(),
          username = username.trim(),
          password = password,
          cameraResolution = cameraRes,
          cameraFrameHz = cameraHz,
          telemetryHz = telemetryHz,
          phonePerceptionEnabled = phonePerception,
          useCamera2 = useCamera2,
          selectedDetectorModel = selectedModel,
        )
      }
      _message.value = "Settings updated"
    }
  }

  fun retryUplink() {
    controller.retryUplink()
  }

  fun onPermissionsChanged() {
    controller.onPermissionsChanged()
  }

  fun setRoverMode(mode: RobotMode) {
    if (_roverMode.value == mode) return
    val prevMode = _roverMode.value
    controller.stopFollowing()
    _roverMode.value = mode
    if (prevMode == RobotMode.AUTONOMOUS_NAVIGATION) {
      controller.navigator.clearGoal()
    }
    if (prevMode == RobotMode.MANUAL && mode != RobotMode.MANUAL) {
      // Mode selection leaves Manual teleoperation; don't retain its STOP in the
      // higher-priority manual slot where it would mask future autonomous output.
      controller.navigator.clearManualCommandForModeSwitch()
    }
    _message.value = "Switched to ${mode.label}"
  }

  /** A held drive button; it has to be called again before [MANUAL_HOLD_MS] or the rover stops. */
  fun sendManualCommand(linearMps: Float, angularRadS: Float) {
    if (_roverMode.value == RobotMode.AUTONOMOUS_NAVIGATION) return
    val cmd = MotionCommand(
      linearVelocityMps = linearMps,
      angularVelocityRadS = angularRadS,
      source = "OPERATOR_MANUAL",
    )
    controller.navigator.setManualCommand(cmd, holdMs = MANUAL_HOLD_MS)
  }

  fun stopManualCommand() {
    // A button let go while the mode changes: a STOP kept in the manual slot would mask Autonomous.
    if (_roverMode.value == RobotMode.AUTONOMOUS_NAVIGATION) return controller.navigator.clearManualCommandForModeSwitch()
    controller.navigator.setManualCommand(
      MotionCommand.STOP.copy(source = "OPERATOR_MANUAL_STOP")
    )
  }

  fun setLogFilterLevel(level: LogLevel?) {
    _logFilterLevel.value = level
  }

  fun setLogFilterTag(tag: String?) {
    _logFilterTag.value = tag
  }

  fun toggleSuppressHttpErrors() {
    _suppressHttpErrors.value = !_suppressHttpErrors.value
  }

  fun setLogSearchQuery(query: String) {
    _logSearchQuery.value = query
  }

  fun clearLogFilters() {
    _logFilterLevel.value = null
    _logFilterTag.value = null
    _suppressHttpErrors.value = false
    _logSearchQuery.value = ""
  }

  fun updateSetting(transform: (NodeSettings) -> NodeSettings) {
    viewModelScope.launch {
      controller.updateSettings(transform)
      _message.value = "Settings updated"
    }
  }

  /** Camera geometry currently used by distance estimation (settings + auto HFOV). */
  fun currentCameraGeometry(): io.github.invinciblexray.andropi.core.model.CameraGeometry =
    controller.currentCameraGeometry()

  /**
   * Saves the rover/camera geometry settings. Saving a camera height marks it calibrated
   * (the operator has entered a measured value), which clears the "not calibrated" warning.
   */
  fun saveRoverGeometry(
    cameraHeightM: Float,
    cameraMountPitchDeg: Float,
    cameraAheadM: Float,
    hfovOverrideDeg: Float,
    vfovOverrideDeg: Float,
    trackWidthM: Float,
    roverWidthM: Float,
    roverLengthM: Float,
    pivotMinPwm: Int,
    driveMinPwm: Int,
    profile: io.github.invinciblexray.andropi.core.config.PerformanceProfile,
  ) {
    viewModelScope.launch {
      controller.updateSettings {
        it.copy(
          cameraHeightM = NodeSettings.sanitizeCameraHeightM(cameraHeightM),
          cameraHeightCalibrated = true,
          cameraMountPitchDeg = NodeSettings.sanitizeMountPitchDeg(cameraMountPitchDeg),
          cameraAheadM = NodeSettings.sanitizeCameraAheadM(cameraAheadM),
          cameraHfovOverrideDeg = NodeSettings.sanitizeFovOverrideDeg(hfovOverrideDeg),
          cameraVfovOverrideDeg = NodeSettings.sanitizeFovOverrideDeg(vfovOverrideDeg),
          trackWidthM = NodeSettings.sanitizeTrackWidthM(trackWidthM),
          roverSize = RoverSize(
            RoverSize.sanitize(roverWidthM, RoverSize.DEFAULT_WIDTH_M), RoverSize.sanitize(roverLengthM, RoverSize.DEFAULT_LENGTH_M),
          ),
          pivotMinPwm = NodeSettings.sanitizePivotMinPwm(pivotMinPwm),
          driveMinPwm = NodeSettings.sanitizeDriveMinPwm(driveMinPwm),
          // New measurements by hand: what was learned with the old ones no longer fits.
          learned = io.github.invinciblexray.andropi.core.LearnedCorrections.NONE,
          performanceProfile = profile,
        )
      }
      _message.value = "Rover geometry saved (camera height marked calibrated)"
    }
  }

  val arCoreLine = controller.arCoreLine

  fun setArCore(on: Boolean) {
    viewModelScope.launch { controller.updateSettings { it.copy(arCore = on) } }
  }

  fun setSelfCalibration(on: Boolean) {
    viewModelScope.launch { controller.updateSettings { it.copy(selfCalibration = on) } }
  }

  val rememberedPlaces = controller.rememberedPlaces

  fun forgetPlaces() {
    controller.forgetPlaces()
    _message.value = "Remembered places forgotten"
  }

  fun forgetLearned() {
    controller.forgetLearned()
    _message.value = "Learned corrections forgotten"
  }

  /**
   * F7: writes the Logbook (all tags incl. MOTION / WIFI) plus a settings header to
   * `cache/logs/robo_brain_log_<time>.txt` and opens the Android share sheet via FileProvider.
   * The main test phone has no working ADB, so this is the way to get logs off the device.
   */
  fun exportLogs() {
    val app = getApplication<Application>()
    viewModelScope.launch {
      val result = runCatching {
        val now = System.currentTimeMillis()
        val text = controller.buildLogExport(now)
        val file = withContext(Dispatchers.IO) {
          val dir = java.io.File(app.cacheDir, LOG_EXPORT_DIR).apply { mkdirs() }
          // Keep only the newest few exports so the cache does not grow without bound.
          dir.listFiles()
            ?.filter { it.name.startsWith(LOG_EXPORT_PREFIX) }
            ?.sortedByDescending { it.lastModified() }
            ?.drop(MAX_KEPT_LOG_EXPORTS - 1)
            ?.forEach { it.delete() }
          val stamp = java.text.SimpleDateFormat("yyyyMMdd_HHmmss", java.util.Locale.US).format(java.util.Date(now))
          java.io.File(dir, "$LOG_EXPORT_PREFIX$stamp.txt").apply { writeText(text, Charsets.UTF_8) }
        }
        share(file, "text/plain", "Share AndroPi logs")
        file
      }
      _message.value = result.fold(
        onSuccess = { "Log file ready: ${it.name}" },
        onFailure = { "Log export failed: ${it.message ?: it.javaClass.simpleName}" },
      )
    }
  }

  val recorder = controller.flightRecorder.state
  private val _recordings = MutableStateFlow<List<java.io.File>>(emptyList())
  val recordings: StateFlow<List<java.io.File>> = _recordings.asStateFlow()

  fun refreshRecordings() {
    viewModelScope.launch(Dispatchers.IO) { _recordings.value = controller.flightRecorder.recordings() }
  }

  fun toggleRecording() {
    val recorder = controller.flightRecorder
    if (recorder.isRecording) {
      recorder.stop()
      viewModelScope.launch(Dispatchers.IO) {
        recorder.awaitSaved()
        _recordings.value = recorder.recordings()
      }
    } else if (!controller.startRecording()) {
      _message.value = recorder.state.value.problem
    }
  }

  fun shareRecording(file: java.io.File) {
    runCatching { share(file, "application/octet-stream", "Share recording") }
      .onFailure { _message.value = "Sharing failed: ${it.message ?: it.javaClass.simpleName}" }
  }

  fun deleteRecording(file: java.io.File) {
    viewModelScope.launch(Dispatchers.IO) {
      if (!controller.flightRecorder.delete(file)) _message.value = "Could not delete ${file.name}"
      _recordings.value = controller.flightRecorder.recordings()
    }
  }

  private fun share(file: java.io.File, mime: String, title: String) {
    val app = getApplication<Application>()
    val uri = androidx.core.content.FileProvider.getUriForFile(app, "${app.packageName}.fileprovider", file)
    val send = android.content.Intent(android.content.Intent.ACTION_SEND).apply {
      type = mime
      putExtra(android.content.Intent.EXTRA_STREAM, uri)
      putExtra(android.content.Intent.EXTRA_SUBJECT, file.name)
      clipData = android.content.ClipData.newRawUri(file.name, uri)
      addFlags(android.content.Intent.FLAG_GRANT_READ_URI_PERMISSION)
    }
    app.startActivity(
      android.content.Intent.createChooser(send, title).apply {
        addFlags(android.content.Intent.FLAG_ACTIVITY_NEW_TASK or android.content.Intent.FLAG_GRANT_READ_URI_PERMISSION)
      },
    )
  }

  fun maybeAutoStart() {
    if (autoStartChecked) return
    autoStartChecked = true
    viewModelScope.launch {
      val s = controller.loadedSettings()
      if (s.autoStart && s.isHostConfigured) {
        startNode()
      }
    }
  }

  private companion object {
    /** Dead-man time of the drive buttons (they repeat every 150 ms while held). */
    const val MANUAL_HOLD_MS = 600L
    /** 20 m on the screen. */
    const val WHOLE_MAP_ZOOM = 0.3f
    const val LOG_EXPORT_DIR = "logs"
    const val LOG_EXPORT_PREFIX = "robo_brain_log_"
    const val MAX_KEPT_LOG_EXPORTS = 5
  }
}
