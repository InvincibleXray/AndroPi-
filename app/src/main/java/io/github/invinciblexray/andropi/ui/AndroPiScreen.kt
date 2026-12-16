package io.github.invinciblexray.andropi.ui

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Card
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.OutlinedTextFieldDefaults
import androidx.compose.material3.Scaffold
import androidx.compose.material3.SnackbarHost
import androidx.compose.material3.SnackbarHostState
import androidx.compose.material3.Switch
import androidx.compose.material3.SwitchDefaults
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.PasswordVisualTransformation
import androidx.compose.material3.AlertDialog
import androidx.compose.ui.platform.LocalClipboardManager
import androidx.compose.ui.text.AnnotatedString
import androidx.compose.ui.text.input.VisualTransformation
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.material3.Slider
import androidx.compose.material3.SliderDefaults
import io.github.invinciblexray.andropi.bridge.LinkStatus
import io.github.invinciblexray.andropi.core.CameraResolution
import io.github.invinciblexray.andropi.core.MirrorLevel
import io.github.invinciblexray.andropi.core.SocketState
import io.github.invinciblexray.andropi.perception.model.DetectorModelId
import io.github.invinciblexray.andropi.robot.mode.RobotMode
import io.github.invinciblexray.andropi.ui.components.AutonomousNavigationCard
import io.github.invinciblexray.andropi.ui.components.CameraPreviewView
import io.github.invinciblexray.andropi.ui.components.FreeSpaceCard
import io.github.invinciblexray.andropi.ui.components.LocalizationCard
import io.github.invinciblexray.andropi.ui.components.LocalMapView
import io.github.invinciblexray.andropi.ui.components.ManualTeleopCard
import io.github.invinciblexray.andropi.ui.components.MotionCard
import io.github.invinciblexray.andropi.ui.components.PerceptionStatusCard
import io.github.invinciblexray.andropi.ui.components.RoverModeSelectorCard
import io.github.invinciblexray.andropi.ui.components.RoverStatusBar
import io.github.invinciblexray.andropi.ui.components.RoverStatusSummaryCard
import io.github.invinciblexray.andropi.ui.components.SafetyHudCard
import io.github.invinciblexray.andropi.ui.components.VisualInertialMotionView
import io.github.invinciblexray.andropi.ui.theme.BackgroundDark
import io.github.invinciblexray.andropi.ui.theme.CardBackground
import io.github.invinciblexray.andropi.ui.theme.RadarCyan
import io.github.invinciblexray.andropi.ui.theme.RadarGreen
import io.github.invinciblexray.andropi.ui.theme.RadarRed
import io.github.invinciblexray.andropi.ui.theme.TextMuted
import io.github.invinciblexray.andropi.ui.theme.TextPrimary
import io.github.invinciblexray.andropi.vision.MotionState
import io.github.invinciblexray.andropi.vision.RecommendedCorridor

@Composable
fun AndroPiScreen(viewModel: AndroPiViewModel) {
  val status by viewModel.status.collectAsState()
  val settings by viewModel.settings.collectAsState()
  val trackedObjects by viewModel.trackedObjects.collectAsState()
  val activeTab by viewModel.tab.collectAsState()
  val showBoxes by viewModel.showBoundingBoxes.collectAsState()
  val showGrid by viewModel.showGrid.collectAsState()
  val isTorch by viewModel.isTorchEnabled.collectAsState()
  val selectedTargetId by viewModel.selectedTargetId.collectAsState()
  val message by viewModel.message.collectAsState()
  val roverMode by viewModel.roverMode.collectAsState()

  var showResetDialog by remember { mutableStateOf(false) }
  val snackbarHostState = remember { SnackbarHostState() }

  LaunchedEffect(message) {
    message?.let {
      snackbarHostState.showSnackbar(it)
      viewModel.consumeMessage()
    }
  }

  Scaffold(
    snackbarHost = { SnackbarHost(hostState = snackbarHostState) },
    containerColor = BackgroundDark,
  ) { padding ->
    Column(
      modifier = Modifier
        .fillMaxSize()
        .padding(padding)
        .background(BackgroundDark)
    ) {
      // 1. Unified Landscape Top Bar
      TopBar(
        status = status,
        roverMode = roverMode,
        onStart = { viewModel.startNode() },
        onStop = { viewModel.stopNode() },
        onResetRequest = { showResetDialog = true },
      )

      // 2. Navigation Tab Bar
      TabBar(
        activeTab = activeTab,
        onSelectTab = { viewModel.selectTab(it) }
      )

      // 3. Tab Contents
      Box(modifier = Modifier.fillMaxSize()) {
        when (activeTab) {
          AndroPiTab.ROVER_BRAIN -> {
            RoverBrainView(
              viewModel = viewModel,
              onResetRequest = { showResetDialog = true },
            )
          }
          AndroPiTab.DIAGNOSTICS -> {
            DiagnosticsView(
              viewModel = viewModel,
              showBoxes = showBoxes,
              showGrid = showGrid,
              isTorch = isTorch,
              selectedTargetId = selectedTargetId,
            )
          }
          AndroPiTab.TELEMETRY -> {
            val sensorPanel by viewModel.sensorPanel.collectAsState()
            TelemetryView(
              status = status,
              onCalibrate = { viewModel.calibrateLevel() },
              sensorPanel = sensorPanel,
              onToggleSensor = { id, on -> viewModel.setRoverSensorEnabled(id, on) },
              onRescanSensors = { viewModel.rescanRoverSensors() },
            )
          }
          AndroPiTab.SETTINGS -> {
            SettingsView(viewModel = viewModel)
          }
          AndroPiTab.LOGS -> {
            LogsView(viewModel = viewModel)
          }
        }
      }
    }
  }

  // Reset Confirmation Modal
  if (showResetDialog) {
    AlertDialog(
      onDismissRequest = { showResetDialog = false },
      title = {
        Text(
          text = "RESET LOCALIZATION & LOCAL MAP?",
          fontFamily = FontFamily.Monospace,
          fontWeight = FontWeight.Bold,
          fontSize = 13.sp,
          color = RadarRed,
        )
      },
      text = {
        Text(
          text = "This will reset the rover's estimated local pose to (X=0.0m, Y=0.0m, Yaw=0°) and clear all active spatial map cells and visual landmarks. Do you want to proceed?",
          fontSize = 11.sp,
          color = TextPrimary,
        )
      },
      confirmButton = {
        Button(
          onClick = {
            viewModel.resetLocalizationAndMap()
            showResetDialog = false
          },
          colors = ButtonDefaults.buttonColors(containerColor = RadarRed),
          shape = RoundedCornerShape(4.dp),
        ) {
          Text("RESET", fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold, fontSize = 11.sp)
        }
      },
      dismissButton = {
        Button(
          onClick = { showResetDialog = false },
          colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF334155)),
          shape = RoundedCornerShape(4.dp),
        ) {
          Text("CANCEL", fontFamily = FontFamily.Monospace, fontSize = 11.sp)
        }
      },
      containerColor = Color(0xFF0F172A),
      shape = RoundedCornerShape(8.dp),
    )
  }
}

@Composable
private fun TopBar(
  status: io.github.invinciblexray.andropi.core.NodeStatus,
  roverMode: RobotMode,
  onStart: () -> Unit,
  onStop: () -> Unit,
  onResetRequest: () -> Unit,
) {
  Row(
    modifier = Modifier
      .fillMaxWidth()
      .background(Color(0xFF0F172A))
      .padding(horizontal = 10.dp, vertical = 5.dp),
    verticalAlignment = Alignment.CenterVertically,
    horizontalArrangement = Arrangement.SpaceBetween,
  ) {
    Row(verticalAlignment = Alignment.CenterVertically) {
      Box(
        modifier = Modifier
          .size(9.dp)
          .clip(CircleShape)
          .background(
            when {
              !status.running -> Color(0xFF64748B)
              status.backend.isConnected -> RadarGreen
              status.backend.socket is SocketState.Connecting -> Color(0xFFF59E0B)
              else -> RadarCyan
            }
          )
      )
      Spacer(modifier = Modifier.width(6.dp))
      Text(
        text = "ANDROPI",
        fontFamily = FontFamily.Monospace,
        fontWeight = FontWeight.Bold,
        fontSize = 13.sp,
        color = RadarCyan,
      )
      Spacer(modifier = Modifier.width(8.dp))
      Badge(label = status.vehicleId, color = Color(0xFF1E293B))

      // Current Operational Mode
      val isAuto = roverMode == RobotMode.AUTONOMOUS_NAVIGATION
      Spacer(modifier = Modifier.width(6.dp))
      Badge(
        label = if (isAuto) "AUTONOMOUS" else "MANUAL",
        color = if (isAuto) RadarCyan.copy(alpha = 0.25f) else Color(0xFF334155),
        textColor = if (isAuto) RadarCyan else TextPrimary,
      )

      // Connection Link State
      val (socketStatus, socketColor) = when {
        status.backend.socket is SocketState.Connected -> "ONLINE" to RadarGreen
        status.backend.socket is SocketState.Connecting -> "CONNECTING" to Color(0xFFF59E0B)
        status.backend.isConnected -> "ONLINE" to RadarGreen
        !status.backend.loggedIn -> "STANDALONE" to Color(0xFF94A3B8)
        else -> "OFFLINE" to TextMuted
      }
      Spacer(modifier = Modifier.width(6.dp))
      Badge(label = socketStatus, color = socketColor.copy(alpha = 0.2f), textColor = socketColor)

      // Safety Status State (with prominent red for ESTOP)
      val (systemStatusLabel, systemStatusColor) = when {
        status.mirror.isEStop || status.bridge.telemetry?.estop == true || status.mirror.level == MirrorLevel.LOCAL_ESTOP -> "E-STOP" to RadarRed
        status.mirror.level == MirrorLevel.CAUTION -> "CAUTION" to Color(0xFFF59E0B)
        status.running -> "SAFE" to RadarGreen
        else -> "STANDBY" to Color(0xFF64748B)
      }
      Spacer(modifier = Modifier.width(6.dp))
      Badge(
        label = systemStatusLabel,
        color = if (systemStatusLabel == "E-STOP") RadarRed else systemStatusColor.copy(alpha = 0.2f),
        textColor = if (systemStatusLabel == "E-STOP") Color.White else systemStatusColor,
      )

      if (status.camera.streamingFps > 0.1f) {
        Spacer(modifier = Modifier.width(6.dp))
        Badge(
          label = "${String.format(java.util.Locale.US, "%.1f", status.camera.streamingFps)} FPS STREAM",
          color = Color(0xFF0E7490).copy(alpha = 0.4f),
          textColor = RadarCyan,
        )
      }
    }

    Row(
      verticalAlignment = Alignment.CenterVertically,
      horizontalArrangement = Arrangement.spacedBy(6.dp)
    ) {
      Button(
        onClick = onResetRequest,
        colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF334155)),
        shape = RoundedCornerShape(6.dp),
      ) {
        Text("RESET", fontFamily = FontFamily.Monospace, fontSize = 11.sp, fontWeight = FontWeight.Bold, color = TextPrimary)
      }

      if (status.running) {
        Button(
          onClick = onStop,
          colors = ButtonDefaults.buttonColors(containerColor = RadarRed),
          shape = RoundedCornerShape(6.dp),
        ) {
          Text("STOP", fontFamily = FontFamily.Monospace, fontSize = 12.sp, fontWeight = FontWeight.Bold)
        }
      } else {
        Button(
          onClick = onStart,
          colors = ButtonDefaults.buttonColors(containerColor = RadarGreen),
          shape = RoundedCornerShape(6.dp),
        ) {
          Text("START", fontFamily = FontFamily.Monospace, fontSize = 12.sp, fontWeight = FontWeight.Bold)
        }
      }
    }
  }
}

@Composable
private fun TabBar(
  activeTab: AndroPiTab,
  onSelectTab: (AndroPiTab) -> Unit,
) {
  Row(
    modifier = Modifier
      .fillMaxWidth()
      .background(Color(0xFF090D16))
      .padding(horizontal = 8.dp, vertical = 4.dp),
    horizontalArrangement = Arrangement.spacedBy(8.dp),
  ) {
    AndroPiTab.entries.forEach { tab ->
      val isSelected = tab == activeTab
      Box(
        modifier = Modifier
          .clip(RoundedCornerShape(6.dp))
          .background(if (isSelected) Color(0xFF1E293B) else Color.Transparent)
          .border(
            1.dp,
            if (isSelected) RadarCyan else Color.Transparent,
            RoundedCornerShape(6.dp)
          )
          .clickable { onSelectTab(tab) }
          .padding(horizontal = 14.dp, vertical = 6.dp)
      ) {
        Text(
          text = tab.label,
          fontFamily = FontFamily.Monospace,
          fontSize = 11.sp,
          fontWeight = if (isSelected) FontWeight.Bold else FontWeight.Normal,
          color = if (isSelected) TextPrimary else TextMuted,
        )
      }
    }
  }
}

@Composable
private fun RoverBrainView(
  viewModel: AndroPiViewModel,
  onResetRequest: () -> Unit,
) {
  val status by viewModel.status.collectAsState()
  val localPose by viewModel.localPose.collectAsState()
  val mapState by viewModel.mapState.collectAsState()
  val centerOnRover by viewModel.centerOnRover.collectAsState()
  val zoom by viewModel.mapZoom.collectAsState()
  val geoResult = status.geometricVisionResult
  val landmarks = remember(localPose) { viewModel.landmarkManager.activeLandmarks }
  val keyframes = remember(mapState) { viewModel.spatialMap.storedKeyframes }

  val activeGoal by viewModel.activeGoal.collectAsState()
  val activePath by viewModel.activePath.collectAsState()
  val navState by viewModel.navigationState.collectAsState()
  val lastCommand by viewModel.lastArbitratedCommand.collectAsState()
  val semanticObjects by viewModel.semanticObjects.collectAsState()
  val roverMode by viewModel.roverMode.collectAsState()
  val settings by viewModel.settings.collectAsState()

  val showCameraPip by viewModel.showCameraPip.collectAsState()
  val trackedObjects by viewModel.trackedObjects.collectAsState()
  val showBoxes by viewModel.showBoundingBoxes.collectAsState()
  val showGrid by viewModel.showGrid.collectAsState()
  val isTorch by viewModel.isTorchEnabled.collectAsState()
  val selectedTargetId by viewModel.selectedTargetId.collectAsState()

  var showDetailedTelemetry by remember { mutableStateOf(false) }

  val isEstop = false

  Column(
    modifier = Modifier
      .fillMaxSize()
      .background(BackgroundDark)
  ) {
    // 1. Primary Split Screen Area
    Row(
      modifier = Modifier
        .weight(1f)
        .fillMaxWidth()
        .padding(horizontal = 6.dp, vertical = 4.dp),
      horizontalArrangement = Arrangement.spacedBy(6.dp),
    ) {
      // Left: 2D Tactical Local Spatial Map (takes 60% of landscape width)
      Box(
        modifier = Modifier
          .weight(0.60f)
          .fillMaxHeight()
      ) {
        LocalMapView(
          spatialMap = viewModel.spatialMap,
          localPose = localPose,
          landmarks = landmarks,
          keyframes = keyframes,
          activeGoal = activeGoal,
          activePath = activePath,
          semanticObjects = semanticObjects,
          centerOnRover = centerOnRover,
          zoom = zoom,
          showPip = showCameraPip,
          onTogglePip = { viewModel.toggleCameraPip() },
          onToggleCenter = { viewModel.toggleCenterOnRover() },
          onCycleZoom = { viewModel.cycleMapZoom() },
          onResetRequest = onResetRequest,
          onSetGoal = if (roverMode == RobotMode.AUTONOMOUS_NAVIGATION) {
            { x, y -> viewModel.setLocalGoal(x, y) }
          } else null,
          modifier = Modifier.fillMaxSize(),
        )

        // Floating Camera Preview PiP (top-right overlay inside map area)
        if (showCameraPip) {
          Box(
            modifier = Modifier
              .align(Alignment.TopEnd)
              .padding(top = 34.dp, end = 6.dp)
              .size(width = 170.dp, height = 110.dp)
              .clip(RoundedCornerShape(6.dp))
              .border(1.dp, RadarCyan, RoundedCornerShape(6.dp))
              .background(Color.Black)
          ) {
            CameraPreviewView(
              cameraController = viewModel.camera,
              trackedObjects = trackedObjects,
              showBoundingBoxes = showBoxes,
              showGrid = showGrid,
              isTorchEnabled = isTorch,
              isDetectionActive = status.phonePerceptionRunning,
              selectedTargetId = selectedTargetId,
              onToggleBoundingBoxes = { viewModel.toggleBoundingBoxes() },
              onToggleGrid = { viewModel.toggleGrid() },
              onToggleTorch = { viewModel.toggleTorch() },
              onSelectTarget = { viewModel.selectTarget(it) },
              fps = status.camera.streamingFps,
              latencyMs = status.perceptionLatencyMs,
              isCompact = true,
              modifier = Modifier.fillMaxSize(),
            )
          }
        }
      }

      // Right: Rover Operator Panels (takes 40% of landscape width)
      Column(
        modifier = Modifier
          .weight(0.40f)
          .fillMaxHeight()
          .verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(6.dp),
      ) {
        // 1. Dominant Safety HUD Banner at top of controls
        SafetyHudCard(
          status = status,
        )

        if (!settings.cameraHeightCalibrated) {
          CameraHeightNotCalibratedWarning()
        }

        // 2. High-Level Robot Mode Selector
        RoverModeSelectorCard(
          currentMode = roverMode,
          onSelectMode = { viewModel.setRoverMode(it) },
        )

        // 3. Conditional Mode Controls
        if (roverMode == RobotMode.MANUAL) {
          ManualTeleopCard(
            lastCommand = lastCommand,
            isEstop = isEstop,
            onSendCommand = { v, w -> viewModel.sendManualCommand(v, w) },
            onStop = { viewModel.stopManualCommand() },
          )
        } else if (roverMode == RobotMode.AUTONOMOUS_NAVIGATION) {
          AutonomousNavigationCard(
            navigationState = navState,
            activeGoal = activeGoal,
            activePath = activePath,
            lastCommand = lastCommand,
            onSetSampleGoal = {
              val headingRad = Math.toRadians((localPose.yawDeg).toDouble()).toFloat()
              val targetX = localPose.xM + 1.5f * kotlin.math.cos(headingRad)
              val targetY = localPose.yM + 1.5f * kotlin.math.sin(headingRad)
              viewModel.setLocalGoal(targetX, targetY)
            },
            onClearGoal = { viewModel.clearLocalGoal() },
            onEmergencyStop = { viewModel.triggerEmergencyStop() },
            onClearEmergencyStop = { viewModel.clearEmergencyStop() },
          )
        }

        // 4. Consolidated Telemetry Summary
        RoverStatusSummaryCard(
          localPose = localPose,
          status = status,
          settings = settings,
        )

        // 5. Collapsible Detailed Telemetry Breakdown
        Box(
          modifier = Modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(4.dp))
            .background(Color(0xFF1E293B))
            .clickable { showDetailedTelemetry = !showDetailedTelemetry }
            .padding(horizontal = 8.dp, vertical = 6.dp),
        ) {
          Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
          ) {
            Text(
              text = if (showDetailedTelemetry) "▲ COLLAPSE DETAILED TELEMETRY" else "▼ EXPAND DETAILED TELEMETRY",
              color = RadarCyan,
              fontSize = 9.sp,
              fontWeight = FontWeight.Bold,
              fontFamily = FontFamily.Monospace,
            )
          }
        }

        if (showDetailedTelemetry) {
          // Perception & AI Status
          PerceptionStatusCard(
            status = status,
            settings = settings,
          )

          // Free-Space Card (Phase 4 3-corridor clearance, recommended route)
          FreeSpaceCard(
            freeSpace = geoResult?.freeSpace,
            recommendedCorridor = geoResult?.recommendedCorridor ?: RecommendedCorridor.NONE_AVAILABLE,
          )

          // Localization Card (True tracking quality, position, scale)
          LocalizationCard(localPose = localPose)

          // Motion Card (Macroscopic motion state, sensor source, confidence)
          MotionCard(
            motionState = geoResult?.motionState ?: MotionState.UNKNOWN,
            motionConfidence = geoResult?.motionConfidence ?: 0.0f,
            isImuAvailable = status.imu.reading != null,
          )
        }
      }
    }

    // 2. Compact Bottom Status Bar (CAM, IMU, LOC, MAP, LINK, SAFE)
    RoverStatusBar(status = status)
  }
}

@Composable
private fun DiagnosticsView(
  viewModel: AndroPiViewModel,
  showBoxes: Boolean,
  showGrid: Boolean,
  isTorch: Boolean,
  selectedTargetId: String?,
) {
  val trackedObjects by viewModel.trackedObjects.collectAsState()
  val semanticObjects by viewModel.semanticObjects.collectAsState()
  val status by viewModel.status.collectAsState()

  Row(
    modifier = Modifier
      .fillMaxSize()
      .padding(6.dp),
    horizontalArrangement = Arrangement.spacedBy(6.dp),
  ) {
    // Left: Live Camera View
    Box(
      modifier = Modifier
        .weight(0.50f)
        .fillMaxHeight()
    ) {
      CameraPreviewView(
        cameraController = viewModel.camera,
        trackedObjects = trackedObjects,
        showBoundingBoxes = showBoxes,
        showGrid = showGrid,
        isTorchEnabled = isTorch,
        isDetectionActive = status.phonePerceptionRunning,
        selectedTargetId = selectedTargetId,
        onToggleBoundingBoxes = { viewModel.toggleBoundingBoxes() },
        onToggleGrid = { viewModel.toggleGrid() },
        onToggleTorch = { viewModel.toggleTorch() },
        onSelectTarget = { viewModel.selectTarget(it) },
        fps = status.camera.streamingFps,
        latencyMs = status.perceptionLatencyMs,
        modifier = Modifier.fillMaxSize(),
      )
    }

    // Right: Real Visual-Inertial Motion Display & Engineering Diagnostics
    Box(
      modifier = Modifier
        .weight(0.50f)
        .fillMaxHeight()
    ) {
      VisualInertialMotionView(
        result = status.geometricVisionResult,
        imuReading = status.imu.reading,
        fps = status.perceptionFps.takeIf { it > 0 } ?: status.camera.analysisFps,
        latencyMs = status.perceptionLatencyMs,
        semanticObjects = semanticObjects,
        modifier = Modifier.fillMaxSize(),
      )
    }
  }
}

@Composable
private fun TelemetryView(
  status: io.github.invinciblexray.andropi.core.NodeStatus,
  onCalibrate: () -> Unit,
  sensorPanel: io.github.invinciblexray.andropi.robot.sensors.SensorPanelState,
  onToggleSensor: (String, Boolean) -> Unit,
  onRescanSensors: () -> Unit,
) {
  Row(
    modifier = Modifier
      .fillMaxSize()
      .padding(12.dp),
    horizontalArrangement = Arrangement.spacedBy(12.dp),
  ) {
    Column(
      modifier = Modifier
        .weight(1f)
        .verticalScroll(rememberScrollState()),
      verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
      io.github.invinciblexray.andropi.ui.components.RoverSensorsCard(
        panel = sensorPanel,
        onToggle = onToggleSensor,
        onRescan = onRescanSensors,
      )

      SectionTitle("PHONE SENSORS")

      InfoCard(title = "Battery") {
        Text("Charge: ${status.battery.percent ?: "—"}%", color = TextPrimary)
        Text("Charging: ${if (status.battery.charging) "YES" else "NO"}", color = TextMuted)
      }

      InfoCard(title = "IMU (Inertial Motion Unit)") {
        val r = status.imu.reading
        Text("Pitch: ${r?.pitchDeg?.let { "%.1f°".format(it) } ?: "—"}", color = TextPrimary)
        Text("Roll: ${r?.rollDeg?.let { "%.1f°".format(it) } ?: "—"}", color = TextPrimary)
        val axStr = r?.let { String.format(java.util.Locale.US, "%.2f", it.axG) } ?: "—"
        val ayStr = r?.let { String.format(java.util.Locale.US, "%.2f", it.ayG) } ?: "—"
        val azStr = r?.let { String.format(java.util.Locale.US, "%.2f", it.azG) } ?: "—"
        Text("Linear Accel: [$axStr, $ayStr, $azStr] g", color = TextMuted)
        Spacer(modifier = Modifier.height(4.dp))
        Button(
          onClick = onCalibrate,
          shape = RoundedCornerShape(4.dp),
          colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF1E293B)),
        ) {
          Text("Calibrate Mount Level", fontSize = 11.sp, fontFamily = FontFamily.Monospace)
        }
      }

      InfoCard(title = "GNSS Location") {
        val loc = status.location.reading
        Text("Lat/Lon: ${loc?.let { "${it.latitude}, ${it.longitude}" } ?: "Searching GPS..."}", color = TextPrimary)
        Text("Ground Speed: ${loc?.speedMps?.let { "%.1f m/s".format(it) } ?: "—"}", color = TextMuted)
      }
    }

    Column(
      modifier = Modifier
        .weight(1f)
        .verticalScroll(rememberScrollState()),
      verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
      SectionTitle("ESP32 HARDWARE BRIDGE")

      InfoCard(title = "ESP32 Transport (${status.bridge.kind.name})") {
        val linkLabel = status.bridge.status.label
        val connected = status.bridge.status is LinkStatus.Connected
        Text("Transport: ${status.bridge.kind.name}", color = if (connected) RadarCyan else TextMuted, fontWeight = FontWeight.SemiBold)
        Text("Status: $linkLabel", color = if (connected) RadarGreen else RadarRed, fontWeight = FontWeight.Bold)
        if (status.bridge.deviceName != null) {
          Text("Endpoint: ${status.bridge.deviceName}", color = TextPrimary, fontFamily = FontFamily.Monospace)
        }
      }

      InfoCard(title = "Chassis Telemetry") {
        val t = status.bridge.telemetry
        Text("ESP32 Uptime: ${t?.uptimeMs?.let { "${it / 1000} s (${it} ms)" } ?: "—"}", color = TextPrimary)
        Text("Chassis IMU Pitch / Roll: ${t?.imuPitchDeg?.let { "%.1f°".format(it) } ?: "—"} / ${t?.imuRollDeg?.let { "%.1f°".format(it) } ?: "—"}", color = TextPrimary)
        Text("Front Ultrasonic: ${t?.ultrasonicFront?.let { "%.2f m".format(it) } ?: "—"}", color = TextPrimary)
        Text("Left Ultrasonic: ${t?.ultrasonicLeft?.let { "%.2f m".format(it) } ?: "—"}", color = TextPrimary)
        Text("Right Ultrasonic: ${t?.ultrasonicRight?.let { "%.2f m".format(it) } ?: "—"}", color = TextPrimary)
        Text("IR Line Sensors: [L:${t?.irLeft ?: "—"}, C:${t?.irCenter ?: "—"}, R:${t?.irRight ?: "—"}]", color = TextMuted)
        Text("Hardware E-Stop: ${t?.estop ?: "OFF"}", color = if (t?.estop == true) RadarRed else RadarGreen)
      }

      InfoCard(title = "Future Sensors (Architecture)") {
        Row(
          modifier = Modifier.fillMaxWidth(),
          horizontalArrangement = Arrangement.SpaceBetween,
        ) {
          Text("Ultrasonic (HC-SR04):", color = TextPrimary)
          Text("DISABLED", color = TextMuted, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
        }
        Row(
          modifier = Modifier.fillMaxWidth(),
          horizontalArrangement = Arrangement.SpaceBetween,
        ) {
          Text("ToF Laser Ranging:", color = TextPrimary)
          Text("DISABLED", color = TextMuted, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
        }
        Row(
          modifier = Modifier.fillMaxWidth(),
          horizontalArrangement = Arrangement.SpaceBetween,
        ) {
          Text("Wheel Encoders:", color = TextPrimary)
          Text("DISABLED", color = TextMuted, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
        }
      }

      SectionTitle("SAFETY MIRROR")
      InfoCard(title = "Local Mirror Verdict") {
        Text("Status: ${status.mirror.level}", color = if (status.mirror.isEStop) RadarRed else RadarGreen, fontWeight = FontWeight.Bold)
        status.mirror.reasons.forEach {
          Text("• $it", color = RadarRed, fontSize = 11.sp)
        }
      }
    }
  }
}

@Composable
private fun SettingsView(viewModel: AndroPiViewModel) {
  val settings by viewModel.settings.collectAsState()
  val status by viewModel.status.collectAsState()
  val busy by viewModel.busy.collectAsState()

  var host by remember(settings.backendHost) { mutableStateOf(settings.backendHost) }
  var port by remember(settings.backendPort) { mutableStateOf(settings.backendPort.toString()) }
  var vehicleId by remember(settings.vehicleId) { mutableStateOf(settings.vehicleId) }
  var username by remember(settings.username) { mutableStateOf(settings.username) }
  var password by remember(settings.password) { mutableStateOf(settings.password) }
  var passwordVisible by remember { mutableStateOf(false) }
  var phonePerception by remember(settings.phonePerceptionEnabled) { mutableStateOf(settings.phonePerceptionEnabled) }
  var useCamera2 by remember(settings.useCamera2) { mutableStateOf(settings.useCamera2) }
  var selectedModel by remember(settings.selectedDetectorModel) { mutableStateOf(settings.selectedDetectorModel) }
  val clipboardManager = LocalClipboardManager.current
  var copiedNotification by remember { mutableStateOf(false) }

  // Phase 7 Hidden Settings State
  var cameraRes by remember(settings.cameraResolution) { mutableStateOf(settings.cameraResolution) }
  var cameraHz by remember(settings.cameraFrameHz) { mutableStateOf(settings.cameraFrameHz) }
  var telemetryHz by remember(settings.telemetryHz) { mutableStateOf(settings.telemetryHz) }
  var cameraQuality by remember(settings.cameraJpegQuality) { mutableStateOf(settings.cameraJpegQuality) }
  var autoStart by remember(settings.autoStart) { mutableStateOf(settings.autoStart) }
  var preferHttpFallback by remember(settings.preferHttpFallback) { mutableStateOf(settings.preferHttpFallback) }
  var pitchOffset by remember(settings.pitchOffsetDeg) { mutableStateOf(settings.pitchOffsetDeg) }
  var rollOffset by remember(settings.rollOffsetDeg) { mutableStateOf(settings.rollOffsetDeg) }
  var radarPublishHz by remember(settings.radarPublishHz) { mutableStateOf(settings.radarPublishHz) }
  var sensitivity by remember(settings.detectorSensitivity) { mutableStateOf(settings.detectorSensitivity) }
  var visionFps by remember(settings.visionFps) { mutableStateOf(settings.visionFps) }
  var maxFeatures by remember(settings.maxFeatureCount) { mutableStateOf(settings.maxFeatureCount) }
  var showAdvanced by remember { mutableStateOf(false) }

  Column(
    modifier = Modifier
      .fillMaxSize()
      .padding(16.dp)
      .verticalScroll(rememberScrollState()),
    verticalArrangement = Arrangement.spacedBy(12.dp),
  ) {
    SectionTitle("BACKEND CONNECTION")

    Row(horizontalArrangement = Arrangement.spacedBy(12.dp)) {
      OutlinedTextField(
        value = host,
        onValueChange = { host = it },
        label = { Text("Backend Host / IP") },
        modifier = Modifier.weight(2f),
        colors = textFieldColors(),
      )
      OutlinedTextField(
        value = port,
        onValueChange = { port = it },
        label = { Text("Port") },
        modifier = Modifier.weight(1f),
        colors = textFieldColors(),
      )
    }

    OutlinedTextField(
      value = vehicleId,
      onValueChange = { vehicleId = it },
      label = { Text("Vehicle ID") },
      modifier = Modifier.fillMaxWidth(),
      colors = textFieldColors(),
    )

    SectionTitle("BACKEND AUTHENTICATION (OPTIONAL)")

    Card(
      modifier = Modifier.fillMaxWidth(),
      colors = CardDefaults.cardColors(containerColor = CardBackground),
      shape = RoundedCornerShape(8.dp),
      border = androidx.compose.foundation.BorderStroke(1.dp, Color(0xFF1E293B)),
    ) {
      Column(
        modifier = Modifier.padding(12.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp),
      ) {
        Row(
          modifier = Modifier.fillMaxWidth(),
          horizontalArrangement = Arrangement.SpaceBetween,
          verticalAlignment = Alignment.CenterVertically,
        ) {
          Text(
            text = "Status: ${if (status.backend.loggedIn) "AUTHENTICATED" else "STANDALONE MODE"}",
            fontFamily = FontFamily.Monospace,
            fontWeight = FontWeight.Bold,
            fontSize = 12.sp,
            color = if (status.backend.loggedIn) RadarGreen else Color(0xFF94A3B8),
          )
          Badge(
            label = if (status.backend.loggedIn) "UPLINK READY" else "OFFLINE / LOCAL",
            color = (if (status.backend.loggedIn) RadarGreen else Color(0xFF64748B)).copy(alpha = 0.2f),
            textColor = if (status.backend.loggedIn) RadarGreen else Color(0xFF94A3B8),
          )
        }

        if (status.backend.loggedIn) {
          Text(
            text = "Signed in as: ${status.backend.username ?: username} (${status.backend.role ?: "operator"})",
            fontFamily = FontFamily.Monospace,
            fontSize = 12.sp,
            color = TextPrimary,
          )
          Text(
            text = "Live video and telemetry frames are authenticated and streaming to the control room.",
            fontSize = 11.sp,
            color = TextMuted,
          )
          Spacer(modifier = Modifier.height(4.dp))
          Button(
            onClick = { viewModel.signOut() },
            colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF7F1D1D)),
            shape = RoundedCornerShape(6.dp),
            modifier = Modifier.fillMaxWidth(),
          ) {
            Text(
              "SIGN OUT / DISCONNECT UPLINK",
              fontFamily = FontFamily.Monospace,
              fontWeight = FontWeight.Bold,
              color = Color.White,
              fontSize = 12.sp,
            )
          }
        } else {
          Text(
            text = "Authentication is optional. Local camera, AI perception, radar scope, and sensors operate standalone without credentials. Sign in to enable live uplink to FastAPI control room.",
            fontSize = 11.sp,
            color = TextMuted,
          )

          Row(horizontalArrangement = Arrangement.spacedBy(12.dp)) {
            OutlinedTextField(
              value = username,
              onValueChange = { username = it },
              label = { Text("Username") },
              modifier = Modifier.weight(1f),
              colors = textFieldColors(),
              singleLine = true,
            )
            OutlinedTextField(
              value = password,
              onValueChange = { password = it },
              label = { Text("Password") },
              modifier = Modifier.weight(1f),
              colors = textFieldColors(),
              visualTransformation = if (passwordVisible) VisualTransformation.None else PasswordVisualTransformation(),
              trailingIcon = {
                Text(
                  text = if (passwordVisible) "HIDE" else "SHOW",
                  fontFamily = FontFamily.Monospace,
                  fontSize = 10.sp,
                  fontWeight = FontWeight.Bold,
                  color = RadarCyan,
                  modifier = Modifier
                    .clickable { passwordVisible = !passwordVisible }
                    .padding(end = 8.dp),
                )
              },
              singleLine = true,
            )
          }

          if (status.backend.lastError != null) {
            Text(
              text = "Last error: ${status.backend.lastError}",
              fontFamily = FontFamily.Monospace,
              fontSize = 11.sp,
              color = RadarRed,
            )
          }

          Button(
            onClick = {
              val p = port.toIntOrNull() ?: 8000
              viewModel.signIn(host, p, vehicleId, username, password)
            },
            enabled = !busy && username.isNotBlank(),
            colors = ButtonDefaults.buttonColors(containerColor = RadarCyan),
            shape = RoundedCornerShape(6.dp),
            modifier = Modifier.fillMaxWidth(),
          ) {
            Text(
              if (busy) "AUTHENTICATING..." else "SIGN IN & CONNECT UPLINK",
              fontFamily = FontFamily.Monospace,
              fontWeight = FontWeight.Bold,
              color = Color.Black,
              fontSize = 12.sp,
            )
          }
        }
      }
    }

    SectionTitle("ROVER GEOMETRY & CAMERA MOUNT")

    RoverGeometrySettingsCard(viewModel = viewModel, settings = settings)

    SectionTitle("PERCEPTION CONFIGURATION")

    Row(
      modifier = Modifier
        .fillMaxWidth()
        .clip(RoundedCornerShape(8.dp))
        .background(CardBackground)
        .padding(12.dp),
      verticalAlignment = Alignment.CenterVertically,
      horizontalArrangement = Arrangement.SpaceBetween,
    ) {
      Column(modifier = Modifier.weight(1f)) {
        Text("On-Device AI Perception (YOLO / TFLite)", fontWeight = FontWeight.Bold, color = TextPrimary)
        Text(
          "Runs real-time neural object detection on handset. Recommended for Mi 11X (8GB) & S24 Ultra (12GB). Disable on low-RAM test phones (Redmi 6A).",
          fontSize = 11.sp,
          color = TextMuted,
        )
      }
      Switch(
        checked = phonePerception,
        onCheckedChange = {
          phonePerception = it
          viewModel.togglePhonePerception(it)
        },
        colors = SwitchDefaults.colors(checkedThumbColor = RadarCyan),
      )
    }

    // Phase 6D: Multi-Model Benchmark & Runtime Selection Card
    Card(
      modifier = Modifier.fillMaxWidth(),
      colors = CardDefaults.cardColors(containerColor = CardBackground),
      shape = RoundedCornerShape(8.dp),
      border = androidx.compose.foundation.BorderStroke(1.dp, Color(0xFF1E293B)),
    ) {
      val yolo26Active = status.phonePerceptionRunning && status.benchmarkSnapshot?.activeModelId == DetectorModelId.YOLO26N

      Column(
        modifier = Modifier.padding(12.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp),
      ) {
        Row(
          modifier = Modifier.fillMaxWidth(),
          horizontalArrangement = Arrangement.SpaceBetween,
          verticalAlignment = Alignment.CenterVertically,
        ) {
          Text(
            text = "Detector Model Selection",
            fontFamily = FontFamily.Monospace,
            fontWeight = FontWeight.Bold,
            fontSize = 12.sp,
            color = RadarCyan,
          )
          Badge(
            label = when {
              status.phonePerceptionRunning -> "READY"
              else -> "STANDBY"
            },
            color = RadarGreen.copy(alpha = 0.2f),
            textColor = RadarGreen,
          )
        }

        Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
          Button(
            onClick = {
              selectedModel = DetectorModelId.YOLO26N
              viewModel.selectDetectorModel(DetectorModelId.YOLO26N)
            },
            colors = ButtonDefaults.buttonColors(
              containerColor = if (selectedModel == DetectorModelId.YOLO26N) RadarCyan else Color(0xFF1E293B)
            ),
            shape = RoundedCornerShape(4.dp),
            modifier = Modifier.weight(1f),
            contentPadding = androidx.compose.foundation.layout.PaddingValues(horizontal = 4.dp, vertical = 6.dp),
          ) {
            Text(
              "YOLO26n",
              fontFamily = FontFamily.Monospace,
              fontSize = 10.sp,
              fontWeight = FontWeight.Bold,
              color = if (selectedModel == DetectorModelId.YOLO26N) Color.Black else TextPrimary,
            )
          }

          Button(
            onClick = {
              selectedModel = DetectorModelId.SSD_MOBILENET
              viewModel.selectDetectorModel(DetectorModelId.SSD_MOBILENET)
            },
            colors = ButtonDefaults.buttonColors(
              containerColor = if (selectedModel == DetectorModelId.SSD_MOBILENET) RadarCyan else Color(0xFF1E293B)
            ),
            shape = RoundedCornerShape(4.dp),
            modifier = Modifier.weight(1f),
            contentPadding = androidx.compose.foundation.layout.PaddingValues(horizontal = 4.dp, vertical = 6.dp),
          ) {
            Text(
              "SSD MobileNet",
              fontFamily = FontFamily.Monospace,
              fontSize = 10.sp,
              fontWeight = FontWeight.Bold,
              color = if (selectedModel == DetectorModelId.SSD_MOBILENET) Color.Black else TextPrimary,
            )
          }
        }

        when (selectedModel) {
          DetectorModelId.YOLO26N -> {
            Text(
              text = "YOLO26n: Primary on-device neural detector. GPU preferred with transactional CPU/XNNPACK fallback.",
              fontFamily = FontFamily.Monospace,
              fontSize = 10.sp,
              color = RadarCyan,
            )
          }
          DetectorModelId.SSD_MOBILENET -> {
            Text(
              text = "SSD MobileNet V1: Fallback detector. CPU/XNNPACK execution.",
              fontFamily = FontFamily.Monospace,
              fontSize = 10.sp,
              color = TextMuted,
            )
          }
        }

        val report = status.benchmarkReport
        val isBenchmarking = report != null && (
          report.benchmarkStatus == io.github.invinciblexray.andropi.perception.benchmark.BenchmarkStatus.WARMING_UP ||
          report.benchmarkStatus == io.github.invinciblexray.andropi.perception.benchmark.BenchmarkStatus.RUNNING_STEADY_STATE
        )

        val isModelReadyForBenchmark = true

        Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
          Button(
            onClick = {
              if (isBenchmarking) {
                viewModel.stopBenchmark()
              } else {
                copiedNotification = false
                viewModel.startBenchmark(60L)
              }
            },
            enabled = isModelReadyForBenchmark || isBenchmarking,
            colors = ButtonDefaults.buttonColors(
              containerColor = if (isBenchmarking) Color(0xFF991B1B) else RadarCyan
            ),
            shape = RoundedCornerShape(4.dp),
            modifier = Modifier.weight(1f),
            contentPadding = androidx.compose.foundation.layout.PaddingValues(horizontal = 6.dp, vertical = 6.dp),
          ) {
            Text(
              if (isBenchmarking) "STOP BENCHMARK" else "START 60s BENCHMARK",
              fontFamily = FontFamily.Monospace,
              fontSize = 11.sp,
              fontWeight = FontWeight.Bold,
              color = if (isBenchmarking) Color.White else Color.Black,
            )
          }

          if (report != null) {
            Button(
              onClick = {
                val json = report.toJsonString()
                clipboardManager.setText(AnnotatedString(json))
                copiedNotification = true
              },
              colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF1E293B)),
              shape = RoundedCornerShape(4.dp),
              contentPadding = androidx.compose.foundation.layout.PaddingValues(horizontal = 8.dp, vertical = 6.dp),
            ) {
              Text(
                if (copiedNotification) "COPIED JSON!" else "COPY REPORT",
                fontFamily = FontFamily.Monospace,
                fontSize = 10.sp,
                fontWeight = FontWeight.Bold,
                color = RadarCyan,
              )
            }
          }
        }

        if (report != null) {
          Spacer(modifier = Modifier.height(2.dp))
          Text(
            text = "HARDWARE PROFILE [${report.benchmarkStatus.label.uppercase()}] — ${report.runId}",
            fontFamily = FontFamily.Monospace,
            fontWeight = FontWeight.Bold,
            fontSize = 10.sp,
            color = RadarCyan,
          )
          Text(
            text = "Device: ${report.deviceManufacturer} ${report.deviceModel} (Android ${report.androidVersion}, API ${report.apiLevel}) | Backend: ${report.backend}",
            fontFamily = FontFamily.Monospace,
            fontSize = 10.sp,
            color = TextPrimary,
          )
          Text(
            text = "Warm-up: ${report.warmupCompleted}/${report.warmupTarget} done | Steady Elapsed: ${"%.1f".format(report.elapsedSteadyStateMs / 1000f)}s / 60.0s",
            fontFamily = FontFamily.Monospace,
            fontSize = 10.sp,
            color = TextPrimary,
          )
          Text(
            text = "Steady Latency (${report.inferenceSamples} samples): min ${report.latencyMinMs} ms | p50 ${"%.1f".format(report.latencyP50Ms)} ms | p95 ${"%.1f".format(report.latencyP95Ms)} ms | max ${report.latencyMaxMs} ms",
            fontFamily = FontFamily.Monospace,
            fontSize = 10.sp,
            color = TextPrimary,
          )
          Text(
            text = "Actual Rate: ${"%.2f".format(report.productionInferenceRateHz)} Hz | Max Throughput: ${"%.1f".format(report.theoreticalDetectorThroughputFps)} FPS",
            fontFamily = FontFamily.Monospace,
            fontSize = 10.sp,
            color = TextPrimary,
          )
          Text(
            text = "Frames: ${report.completedFrames} done | ${report.skippedFrames} skipped | ${report.inferenceFailures} failed",
            fontFamily = FontFamily.Monospace,
            fontSize = 10.sp,
            color = TextMuted,
          )
          Text(
            text = "Activity: ${report.totalDetections} detections (${"%.2f".format(report.averageDetectionsPerFrame)}/frame) | Memory: ${"%.1f".format(report.memoryUsageMb)}MB | Thermal: ${report.thermalStatus}",
            fontFamily = FontFamily.Monospace,
            fontSize = 10.sp,
            color = TextMuted,
          )
          if (report.failureReason != null) {
            Text(
              text = "Status Detail: ${report.failureReason}",
              fontFamily = FontFamily.Monospace,
              fontSize = 10.sp,
              color = Color(0xFFF87171),
            )
          }
        } else {
          val snap = status.benchmarkSnapshot
          if (snap != null) {
            Spacer(modifier = Modifier.height(2.dp))
            Text(
              text = "LIVE ROLLING METRICS (${snap.activeModelId?.displayName ?: "NONE / UNAVAILABLE"}):",
              fontFamily = FontFamily.Monospace,
              fontWeight = FontWeight.Bold,
              fontSize = 10.sp,
              color = RadarCyan,
            )
            Text(
              text = "Latency: avg ${"%.1f".format(snap.avgLatencyMs)} ms | p95 ${"%.1f".format(snap.p95LatencyMs)} ms | min ${snap.minLatencyMs} ms | max ${snap.maxLatencyMs} ms",
              fontFamily = FontFamily.Monospace,
              fontSize = 10.sp,
              color = TextPrimary,
            )
            Text(
              text = "Throughput: ${"%.1f".format(snap.detectorThroughputFps)} FPS (max) | Pipeline Rate: ${"%.1f".format(snap.productionRateHz)} Hz",
              fontFamily = FontFamily.Monospace,
              fontSize = 10.sp,
              color = TextPrimary,
            )
            Text(
              text = "Frames: ${snap.successfulInferences} done | ${snap.skippedFrames} skipped | ${snap.failedInferences} failed",
              fontFamily = FontFamily.Monospace,
              fontSize = 10.sp,
              color = TextMuted,
            )
          }
        }
      }
    }

    Row(
      modifier = Modifier
        .fillMaxWidth()
        .clip(RoundedCornerShape(8.dp))
        .background(CardBackground)
        .padding(12.dp),
      verticalAlignment = Alignment.CenterVertically,
      horizontalArrangement = Arrangement.SpaceBetween,
    ) {
      Column(modifier = Modifier.weight(1f)) {
        Text("Use Camera2 API (Experimental)", fontWeight = FontWeight.Bold, color = TextPrimary)
        Text(
          "Direct hardware camera2 access. Default is OFF (CameraX). If unsupported or failed, automatically and silently falls back to CameraX.",
          fontSize = 11.sp,
          color = TextMuted,
        )
      }
      Switch(
        checked = useCamera2,
        onCheckedChange = {
          useCamera2 = it
          viewModel.toggleUseCamera2(it)
        },
        colors = SwitchDefaults.colors(checkedThumbColor = RadarCyan),
      )
    }

    // Phase 7: Expandable Advanced / Engineering Settings Card (11 Parameters)
    Card(
      modifier = Modifier.fillMaxWidth(),
      colors = CardDefaults.cardColors(containerColor = CardBackground),
      shape = RoundedCornerShape(8.dp),
      border = androidx.compose.foundation.BorderStroke(1.dp, if (showAdvanced) RadarCyan.copy(alpha = 0.6f) else Color(0xFF1E293B)),
    ) {
      Column(
        modifier = Modifier.padding(12.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp),
      ) {
        Row(
          modifier = Modifier
            .fillMaxWidth()
            .clickable { showAdvanced = !showAdvanced },
          horizontalArrangement = Arrangement.SpaceBetween,
          verticalAlignment = Alignment.CenterVertically,
        ) {
          Column {
            Text(
              text = "ADVANCED / ENGINEERING SETTINGS",
              fontFamily = FontFamily.Monospace,
              fontWeight = FontWeight.Bold,
              fontSize = 11.sp,
              color = RadarCyan,
            )
            Text(
              text = if (showAdvanced) "12 internal subsystem parameters unlocked" else "Tap to configure 12 internal pipeline parameters",
              fontSize = 10.sp,
              color = TextMuted,
            )
          }
          Badge(
            label = if (showAdvanced) "▲ COLLAPSE" else "▼ EXPAND (12)",
            color = if (showAdvanced) RadarCyan.copy(alpha = 0.2f) else Color(0xFF1E293B),
            textColor = if (showAdvanced) RadarCyan else Color(0xFF94A3B8),
          )
        }

        if (showAdvanced) {
          Spacer(modifier = Modifier.height(4.dp))

          // ─── SECTION 1: CAMERA & VIDEO STREAM (1-4) ───
          Text("─── CAMERA & VIDEO STREAM (1-4) ───", color = RadarCyan, fontSize = 9.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold, modifier = Modifier.padding(vertical = 2.dp))

          // 1. Camera Resolution Presets
          Text("1. Camera Resolution Preset", color = TextPrimary, fontSize = 10.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
          Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(4.dp)) {
            CameraResolution.entries.forEach { res ->
              val isSel = cameraRes == res
              Box(
                modifier = Modifier
                  .weight(1f)
                  .clip(RoundedCornerShape(4.dp))
                  .background(if (isSel) RadarCyan else Color(0xFF1E293B))
                  .border(1.dp, if (isSel) RadarCyan else Color(0xFF334155), RoundedCornerShape(4.dp))
                  .clickable { cameraRes = res }
                  .padding(vertical = 4.dp),
                contentAlignment = Alignment.Center,
              ) {
                Text(
                  text = res.name,
                  color = if (isSel) Color.Black else TextPrimary,
                  fontSize = 9.sp,
                  fontWeight = FontWeight.Bold,
                  fontFamily = FontFamily.Monospace,
                )
              }
            }
          }

          // 2. Camera Frame Rate
          Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text("2. Camera Frame Rate", color = TextPrimary, fontSize = 10.sp, fontFamily = FontFamily.Monospace)
            Text("${cameraHz.toInt()} Hz", color = RadarCyan, fontSize = 10.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
          }
          Slider(
            value = cameraHz,
            onValueChange = { cameraHz = it },
            valueRange = 1f..25f,
            steps = 23,
            colors = SliderDefaults.colors(thumbColor = RadarCyan, activeTrackColor = RadarCyan),
          )

          // 3. Telemetry Rate
          Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text("3. Telemetry Publish Rate", color = TextPrimary, fontSize = 10.sp, fontFamily = FontFamily.Monospace)
            Text("${String.format(java.util.Locale.US, "%.1f", telemetryHz)} Hz", color = RadarCyan, fontSize = 10.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
          }
          Slider(
            value = telemetryHz,
            onValueChange = { telemetryHz = it },
            valueRange = 0.2f..10.0f,
            colors = SliderDefaults.colors(thumbColor = RadarCyan, activeTrackColor = RadarCyan),
          )

          // 4. Camera JPEG Quality
          Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text("4. Camera JPEG Compression", color = TextPrimary, fontSize = 10.sp, fontFamily = FontFamily.Monospace)
            Text("$cameraQuality%", color = RadarCyan, fontSize = 10.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
          }
          Slider(
            value = cameraQuality.toFloat(),
            onValueChange = { cameraQuality = it.toInt() },
            valueRange = 30f..95f,
            steps = 12,
            colors = SliderDefaults.colors(thumbColor = RadarCyan, activeTrackColor = RadarCyan),
          )

          // ─── SECTION 2: PLATFORM AUTOMATION & FALLBACK (5-6) ───
          Text("─── PLATFORM AUTOMATION & FALLBACK (5-6) ───", color = RadarCyan, fontSize = 9.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold, modifier = Modifier.padding(top = 4.dp, bottom = 2.dp))

          // 5. Auto-Start on Launch
          Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
          ) {
            Column(modifier = Modifier.weight(1f)) {
              Text("5. Auto-Start Service on Boot", color = TextPrimary, fontSize = 10.sp, fontFamily = FontFamily.Monospace)
              Text("Automatically activates camera and perception when app opens.", fontSize = 9.sp, color = TextMuted)
            }
            Switch(
              checked = autoStart,
              onCheckedChange = { autoStart = it },
              colors = SwitchDefaults.colors(checkedThumbColor = RadarCyan),
            )
          }

          // 6. Prefer HTTP Fallback
          Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
          ) {
            Column(modifier = Modifier.weight(1f)) {
              Text("6. Prefer HTTP Fallback Over WebSocket", color = TextPrimary, fontSize = 10.sp, fontFamily = FontFamily.Monospace)
              Text("Forces HTTP POST telemetry and JPEG frame transmission.", fontSize = 9.sp, color = TextMuted)
            }
            Switch(
              checked = preferHttpFallback,
              onCheckedChange = { preferHttpFallback = it },
              colors = SwitchDefaults.colors(checkedThumbColor = RadarCyan),
            )
          }

          // ─── SECTION 3: SENSORS, VISION & SAFETY CALIBRATION (7-12) ───
          Text("─── SENSORS, VISION & SAFETY CALIBRATION (7-12) ───", color = RadarCyan, fontSize = 9.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold, modifier = Modifier.padding(top = 4.dp, bottom = 2.dp))

          // 7. IMU Pitch Offset
          Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween, verticalAlignment = Alignment.CenterVertically) {
            Text("7. IMU Pitch Offset", color = TextPrimary, fontSize = 10.sp, fontFamily = FontFamily.Monospace)
            Row(horizontalArrangement = Arrangement.spacedBy(4.dp), verticalAlignment = Alignment.CenterVertically) {
              Text("${String.format(java.util.Locale.US, "%+.1f°", pitchOffset)}", color = RadarCyan, fontSize = 10.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
              Text("[ZERO]", color = Color(0xFFF59E0B), fontSize = 9.sp, fontFamily = FontFamily.Monospace, modifier = Modifier.clickable { pitchOffset = 0f })
            }
          }
          Slider(
            value = pitchOffset,
            onValueChange = { pitchOffset = it },
            valueRange = -45f..45f,
            colors = SliderDefaults.colors(thumbColor = RadarCyan, activeTrackColor = RadarCyan),
          )

          // 8. IMU Roll Offset
          Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween, verticalAlignment = Alignment.CenterVertically) {
            Text("8. IMU Roll Offset", color = TextPrimary, fontSize = 10.sp, fontFamily = FontFamily.Monospace)
            Row(horizontalArrangement = Arrangement.spacedBy(4.dp), verticalAlignment = Alignment.CenterVertically) {
              Text("${String.format(java.util.Locale.US, "%+.1f°", rollOffset)}", color = RadarCyan, fontSize = 10.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
              Text("[ZERO]", color = Color(0xFFF59E0B), fontSize = 9.sp, fontFamily = FontFamily.Monospace, modifier = Modifier.clickable { rollOffset = 0f })
            }
          }
          Slider(
            value = rollOffset,
            onValueChange = { rollOffset = it },
            valueRange = -45f..45f,
            colors = SliderDefaults.colors(thumbColor = RadarCyan, activeTrackColor = RadarCyan),
          )

          // 9. Radar Publish Rate
          Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text("9. Radar Ingest Publish Rate", color = TextPrimary, fontSize = 10.sp, fontFamily = FontFamily.Monospace)
            Text("${String.format(java.util.Locale.US, "%.1f", radarPublishHz)} Hz", color = RadarCyan, fontSize = 10.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
          }
          Slider(
            value = radarPublishHz,
            onValueChange = { radarPublishHz = it },
            valueRange = 0.5f..10.0f,
            colors = SliderDefaults.colors(thumbColor = RadarCyan, activeTrackColor = RadarCyan),
          )

          // 10. Detector Confidence Sensitivity
          Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text("10. Detector Sensitivity Threshold", color = TextPrimary, fontSize = 10.sp, fontFamily = FontFamily.Monospace)
            Text("${String.format(java.util.Locale.US, "%.2f", sensitivity)}", color = RadarCyan, fontSize = 10.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
          }
          Slider(
            value = sensitivity,
            onValueChange = { sensitivity = it },
            valueRange = 0.10f..0.90f,
            colors = SliderDefaults.colors(thumbColor = RadarCyan, activeTrackColor = RadarCyan),
          )

          // 11. Vision FPS Target & Max Features
          Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text("11. Geometric Vision FPS Target", color = TextPrimary, fontSize = 10.sp, fontFamily = FontFamily.Monospace)
            Text("${visionFps.toInt()} FPS", color = RadarCyan, fontSize = 10.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
          }
          Slider(
            value = visionFps,
            onValueChange = { visionFps = it },
            valueRange = 1.0f..30.0f,
            colors = SliderDefaults.colors(thumbColor = RadarCyan, activeTrackColor = RadarCyan),
          )

          Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text("12. FAST Corner Feature Target", color = TextPrimary, fontSize = 10.sp, fontFamily = FontFamily.Monospace)
            Text("$maxFeatures features", color = RadarCyan, fontSize = 10.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
          }
          Slider(
            value = maxFeatures.toFloat(),
            onValueChange = { maxFeatures = it.toInt() },
            valueRange = 20f..500f,
            colors = SliderDefaults.colors(thumbColor = RadarCyan, activeTrackColor = RadarCyan),
          )

          // Reset to Defaults Button
          Button(
            onClick = {
              cameraRes = CameraResolution.VGA
              cameraHz = 12.0f
              telemetryHz = 2.0f
              cameraQuality = 70
              autoStart = false
              preferHttpFallback = false
              pitchOffset = 0f
              rollOffset = 0f
              radarPublishHz = 2.0f
              sensitivity = 0.35f
              visionFps = 10.0f
              maxFeatures = 150
            },
            colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF1E293B)),
            shape = RoundedCornerShape(4.dp),
            modifier = Modifier.fillMaxWidth(),
          ) {
            Text("RESET 12 PARAMETERS TO DEFAULTS", fontFamily = FontFamily.Monospace, fontSize = 10.sp, color = Color(0xFFFBBF24))
          }
        }
      }
    }

    Button(
      onClick = {
        viewModel.updateSetting { current ->
          current.copy(
            backendHost = host.trim(),
            backendPort = port.toIntOrNull() ?: 8000,
            vehicleId = vehicleId.trim(),
            username = username.trim(),
            password = password,
            cameraResolution = cameraRes,
            cameraFrameHz = cameraHz,
            telemetryHz = telemetryHz,
            cameraJpegQuality = cameraQuality,
            autoStart = autoStart,
            preferHttpFallback = preferHttpFallback,
            pitchOffsetDeg = pitchOffset,
            rollOffsetDeg = rollOffset,
            phonePerceptionEnabled = phonePerception,
            radarPublishHz = radarPublishHz,
            detectorSensitivity = sensitivity,
            useCamera2 = useCamera2,
            visionFps = visionFps,
            maxFeatureCount = maxFeatures,
            selectedDetectorModel = selectedModel,
          )
        }
      },
      colors = ButtonDefaults.buttonColors(containerColor = RadarCyan),
      shape = RoundedCornerShape(6.dp),
      modifier = Modifier.fillMaxWidth(),
    ) {
      Text("SAVE ALL SETTINGS", fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold, color = Color.Black)
    }
  }
}

@Composable
private fun LogsView(viewModel: AndroPiViewModel) {
  val logs by viewModel.filteredLogs.collectAsState()
  val allLogs by viewModel.log.collectAsState()
  val droppedCount by viewModel.droppedLogCount.collectAsState()
  val filterLevel by viewModel.logFilterLevel.collectAsState()
  val filterTag by viewModel.logFilterTag.collectAsState()
  val suppressHttp by viewModel.suppressHttpErrors.collectAsState()
  val searchQuery by viewModel.logSearchQuery.collectAsState()

  Column(
    modifier = Modifier
      .fillMaxSize()
      .padding(8.dp)
      .background(Color.Black)
      .border(1.dp, Color(0xFF1E293B), RoundedCornerShape(4.dp))
      .padding(8.dp),
    verticalArrangement = Arrangement.spacedBy(6.dp),
  ) {
    // 1. Level Filter Chips Row
    Row(
      modifier = Modifier.fillMaxWidth(),
      horizontalArrangement = Arrangement.spacedBy(4.dp),
      verticalAlignment = Alignment.CenterVertically,
    ) {
      Text("LEVEL:", color = TextMuted, fontSize = 8.sp, fontFamily = FontFamily.Monospace)
      val levels = listOf<Pair<String, io.github.invinciblexray.andropi.core.LogLevel?>>(
        "ALL" to null,
        "ERROR" to io.github.invinciblexray.andropi.core.LogLevel.ERROR,
        "WARN" to io.github.invinciblexray.andropi.core.LogLevel.WARNING,
        "INFO" to io.github.invinciblexray.andropi.core.LogLevel.INFO,
      )
      levels.forEach { (lbl, lvl) ->
        val selected = filterLevel == lvl
        val chipColor = when (lvl) {
          io.github.invinciblexray.andropi.core.LogLevel.ERROR -> RadarRed
          io.github.invinciblexray.andropi.core.LogLevel.WARNING -> Color(0xFFFBBF24)
          io.github.invinciblexray.andropi.core.LogLevel.INFO -> RadarCyan
          null -> RadarCyan
        }
        Box(
          modifier = Modifier
            .clip(RoundedCornerShape(3.dp))
            .background(if (selected) chipColor.copy(alpha = 0.25f) else Color(0xFF1E293B))
            .border(1.dp, if (selected) chipColor else Color(0xFF334155), RoundedCornerShape(3.dp))
            .clickable { viewModel.setLogFilterLevel(lvl) }
            .padding(horizontal = 8.dp, vertical = 3.dp),
          contentAlignment = Alignment.Center,
        ) {
          Text(
            text = lbl,
            color = if (selected) chipColor else TextMuted,
            fontSize = 8.sp,
            fontWeight = if (selected) FontWeight.Bold else FontWeight.Normal,
            fontFamily = FontFamily.Monospace,
          )
        }
      }
    }

    // 2. Tag Filter Chips Row
    Row(
      modifier = Modifier.fillMaxWidth(),
      horizontalArrangement = Arrangement.spacedBy(4.dp),
      verticalAlignment = Alignment.CenterVertically,
    ) {
      Text("TAG:", color = TextMuted, fontSize = 8.sp, fontFamily = FontFamily.Monospace)
      val tags = listOf<String?> (null, "GEO", "AI", "ESP32", "SAFETY", "NAV", "CAMERA", "MOTION", "WIFI")
      tags.forEach { tag ->
        val selected = filterTag == tag
        Box(
          modifier = Modifier
            .clip(RoundedCornerShape(3.dp))
            .background(if (selected) RadarCyan.copy(alpha = 0.25f) else Color(0xFF1E293B))
            .border(1.dp, if (selected) RadarCyan else Color(0xFF334155), RoundedCornerShape(3.dp))
            .clickable { viewModel.setLogFilterTag(tag) }
            .padding(horizontal = 6.dp, vertical = 2.dp),
          contentAlignment = Alignment.Center,
        ) {
          Text(
            text = tag ?: "ALL",
            color = if (selected) RadarCyan else TextMuted,
            fontSize = 8.sp,
            fontWeight = if (selected) FontWeight.Bold else FontWeight.Normal,
            fontFamily = FontFamily.Monospace,
          )
        }
      }
    }

    // 3. Search & Suppress Row
    Row(
      modifier = Modifier.fillMaxWidth(),
      horizontalArrangement = Arrangement.spacedBy(8.dp),
      verticalAlignment = Alignment.CenterVertically,
    ) {
      OutlinedTextField(
        value = searchQuery,
        onValueChange = { viewModel.setLogSearchQuery(it) },
        placeholder = { Text("Search logs...", fontSize = 9.sp, color = TextMuted) },
        modifier = Modifier.weight(1f).height(42.dp),
        colors = textFieldColors(),
        singleLine = true,
        textStyle = androidx.compose.ui.text.TextStyle(fontSize = 9.sp, fontFamily = FontFamily.Monospace),
      )

      Box(
        modifier = Modifier
          .clip(RoundedCornerShape(4.dp))
          .background(if (suppressHttp) Color(0xFF1E293B) else Color(0xFF0F172A))
          .border(1.dp, if (suppressHttp) RadarCyan else Color(0xFF334155), RoundedCornerShape(4.dp))
          .clickable { viewModel.toggleSuppressHttpErrors() }
          .padding(horizontal = 6.dp, vertical = 6.dp),
      ) {
        Text(
          text = if (suppressHttp) "✓ HIDE HTTP REPEATS" else "SHOW ALL HTTP",
          color = if (suppressHttp) RadarCyan else TextMuted,
          fontSize = 8.sp,
          fontWeight = FontWeight.Bold,
          fontFamily = FontFamily.Monospace,
        )
      }
    }

    // 4. Status Bar (Count & Dropped)
    Row(
      modifier = Modifier.fillMaxWidth(),
      horizontalArrangement = Arrangement.SpaceBetween,
      verticalAlignment = Alignment.CenterVertically,
    ) {
      Text(
        text = "LOG ENTRIES: ${logs.size} / ${allLogs.size}  |  EVICTED: $droppedCount",
        color = TextMuted,
        fontSize = 8.sp,
        fontFamily = FontFamily.Monospace,
      )
      // F7: export the full (unfiltered) log buffer + settings header via the share sheet
      Box(
        modifier = Modifier
          .clip(RoundedCornerShape(3.dp))
          .background(RadarCyan.copy(alpha = 0.20f))
          .border(1.dp, RadarCyan, RoundedCornerShape(3.dp))
          .clickable { viewModel.exportLogs() }
          .padding(horizontal = 8.dp, vertical = 3.dp),
      ) {
        Text(
          text = "EXPORT / SHARE LOGS",
          color = RadarCyan,
          fontSize = 8.sp,
          fontWeight = FontWeight.Bold,
          fontFamily = FontFamily.Monospace,
        )
      }
      if (filterLevel != null || filterTag != null || suppressHttp || searchQuery.isNotBlank()) {
        Text(
          text = "CLEAR FILTERS",
          color = RadarCyan,
          fontSize = 8.sp,
          fontWeight = FontWeight.Bold,
          fontFamily = FontFamily.Monospace,
          modifier = Modifier.clickable { viewModel.clearLogFilters() },
        )
      }
    }

    // 5. Log Output List
    LazyColumn(
      modifier = Modifier
        .fillMaxSize()
        .background(Color(0xFF070B11))
        .border(1.dp, Color(0xFF1E293B), RoundedCornerShape(3.dp))
        .padding(6.dp),
      verticalArrangement = Arrangement.spacedBy(2.dp),
    ) {
      items(logs) { entry ->
        val color = when (entry.level) {
          io.github.invinciblexray.andropi.core.LogLevel.ERROR -> RadarRed
          io.github.invinciblexray.andropi.core.LogLevel.WARNING -> Color(0xFFFBBF24)
          else -> TextPrimary
        }
        val tagColor = when (entry.tag) {
          "SAFETY" -> RadarRed
          "NAV" -> RadarGreen
          "AI" -> RadarCyan
          "GEO" -> Color(0xFF00E5FF)
          "ESP32" -> Color(0xFFFFB300)
          else -> Color(0xFF94A3B8)
        }
        Row(verticalAlignment = Alignment.Top) {
          Text(
            text = "${entry.clock} ",
            color = Color(0xFF475569),
            fontFamily = FontFamily.Monospace,
            fontSize = 8.sp,
          )
          Text(
            text = "[${entry.tag}] ",
            color = tagColor,
            fontFamily = FontFamily.Monospace,
            fontSize = 8.sp,
            fontWeight = FontWeight.Bold,
          )
          Text(
            text = entry.message,
            fontFamily = FontFamily.Monospace,
            fontSize = 8.sp,
            color = color,
            lineHeight = 11.sp,
          )
        }
      }
    }
  }
}

@Composable
private fun CameraHeightNotCalibratedWarning() {
  Text(
    text = "⚠ CAMERA HEIGHT NOT CALIBRATED — object distances use a 0.20 m placeholder. " +
      "Measure floor → camera lens and save it in Settings › Rover Geometry.",
    color = Color(0xFFFBBF24),
    fontSize = 10.sp,
    fontWeight = FontWeight.Bold,
    fontFamily = FontFamily.Monospace,
    modifier = Modifier
      .fillMaxWidth()
      .clip(RoundedCornerShape(4.dp))
      .background(Color(0xFFFBBF24).copy(alpha = 0.12f))
      .border(1.dp, Color(0xFFFBBF24), RoundedCornerShape(4.dp))
      .padding(8.dp),
  )
}

/**
 * F3 / F11: camera mount geometry, rover kinematics (sent to the ESP32 as CONFIG) and the
 * performance profile. Saved separately from "SAVE ALL SETTINGS" because saving here marks
 * the camera height as calibrated.
 */
@Composable
private fun RoverGeometrySettingsCard(
  viewModel: AndroPiViewModel,
  settings: io.github.invinciblexray.andropi.core.NodeSettings,
) {
  var heightText by remember(settings.cameraHeightM) { mutableStateOf(fmtSetting(settings.cameraHeightM, 3)) }
  var pitchText by remember(settings.cameraMountPitchDeg) { mutableStateOf(fmtSetting(settings.cameraMountPitchDeg, 1)) }
  var hfovText by remember(settings.cameraHfovOverrideDeg) { mutableStateOf(fmtSetting(settings.cameraHfovOverrideDeg, 1)) }
  var vfovText by remember(settings.cameraVfovOverrideDeg) { mutableStateOf(fmtSetting(settings.cameraVfovOverrideDeg, 1)) }
  var trackText by remember(settings.trackWidthM) { mutableStateOf(fmtSetting(settings.trackWidthM, 3)) }
  var pivotText by remember(settings.pivotMinPwm) { mutableStateOf(settings.pivotMinPwm.toString()) }
  var profile by remember(settings.performanceProfile) { mutableStateOf(settings.performanceProfile) }
  val effective = remember(settings) { viewModel.currentCameraGeometry() }

  val heightValue = heightText.trim().replace(',', '.').toFloatOrNull()
  val heightOk = heightValue != null &&
    heightValue in io.github.invinciblexray.andropi.core.NodeSettings.MIN_CAMERA_HEIGHT_M..io.github.invinciblexray.andropi.core.NodeSettings.MAX_CAMERA_HEIGHT_M

  Card(
    modifier = Modifier.fillMaxWidth(),
    colors = CardDefaults.cardColors(containerColor = CardBackground),
    shape = RoundedCornerShape(8.dp),
    border = androidx.compose.foundation.BorderStroke(1.dp, Color(0xFF1E293B)),
  ) {
    Column(
      modifier = Modifier.padding(12.dp),
      verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
      if (!settings.cameraHeightCalibrated) {
        CameraHeightNotCalibratedWarning()
      } else {
        Text(
          text = "Camera height calibrated: ${fmtSetting(settings.cameraHeightM, 3)} m",
          color = RadarGreen,
          fontSize = 10.sp,
          fontFamily = FontFamily.Monospace,
        )
      }

      Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        OutlinedTextField(
          value = heightText,
          onValueChange = { heightText = it },
          label = { Text("Camera height above floor (m)") },
          isError = !heightOk,
          modifier = Modifier.weight(1f),
          colors = textFieldColors(),
          singleLine = true,
        )
        OutlinedTextField(
          value = pitchText,
          onValueChange = { pitchText = it },
          label = { Text("Mount tilt down (°, + = down)") },
          modifier = Modifier.weight(1f),
          colors = textFieldColors(),
          singleLine = true,
        )
      }
      Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        OutlinedTextField(
          value = hfovText,
          onValueChange = { hfovText = it },
          label = { Text("HFOV override (°, 0 = auto)") },
          modifier = Modifier.weight(1f),
          colors = textFieldColors(),
          singleLine = true,
        )
        OutlinedTextField(
          value = vfovText,
          onValueChange = { vfovText = it },
          label = { Text("VFOV override (°, 0 = auto)") },
          modifier = Modifier.weight(1f),
          colors = textFieldColors(),
          singleLine = true,
        )
      }
      Text(
        text = "Effective: h=${fmtSetting(effective.heightM, 3)} m, tilt=${fmtSetting(effective.mountPitchDeg, 1)}°, " +
          "HFOV=${fmtSetting(effective.hfovDeg, 1)}°, VFOV=${fmtSetting(effective.vfovDeg, 1)}°. " +
          "Tilt is added to the IMU pitch only after 'Calibrate level'; before that the IMU tilt is used as-is.",
        color = TextMuted,
        fontSize = 10.sp,
        fontFamily = FontFamily.Monospace,
      )

      Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        OutlinedTextField(
          value = trackText,
          onValueChange = { trackText = it },
          label = { Text("Track width (m, wheel centre-centre)") },
          modifier = Modifier.weight(1f),
          colors = textFieldColors(),
          singleLine = true,
        )
        OutlinedTextField(
          value = pivotText,
          onValueChange = { pivotText = it },
          label = { Text("Pivot min PWM (45-255)") },
          modifier = Modifier.weight(1f),
          colors = textFieldColors(),
          singleLine = true,
        )
      }
      Text(
        text = "Track width and pivot PWM are sent to the ESP32 (CONFIG) on connect and on save.",
        color = TextMuted,
        fontSize = 10.sp,
      )

      Row(
        horizontalArrangement = Arrangement.spacedBy(6.dp),
        verticalAlignment = Alignment.CenterVertically,
      ) {
        Text("PROFILE:", color = TextMuted, fontSize = 10.sp, fontFamily = FontFamily.Monospace)
        io.github.invinciblexray.andropi.core.config.PerformanceProfile.entries.forEach { p ->
          val selected = profile == p
          Box(
            modifier = Modifier
              .clip(RoundedCornerShape(3.dp))
              .background(if (selected) RadarCyan.copy(alpha = 0.25f) else Color(0xFF1E293B))
              .border(1.dp, if (selected) RadarCyan else Color(0xFF334155), RoundedCornerShape(3.dp))
              .clickable { profile = p }
              .padding(horizontal = 8.dp, vertical = 4.dp),
          ) {
            Text(
              text = "${p.label} (AI ${p.maxPerceptionHz.toInt()} Hz)",
              color = if (selected) RadarCyan else TextMuted,
              fontSize = 10.sp,
              fontWeight = if (selected) FontWeight.Bold else FontWeight.Normal,
              fontFamily = FontFamily.Monospace,
            )
          }
        }
      }

      Button(
        onClick = {
          heightValue?.let { h ->
          viewModel.saveRoverGeometry(
            cameraHeightM = h,
            cameraMountPitchDeg = pitchText.trim().replace(',', '.').toFloatOrNull() ?: settings.cameraMountPitchDeg,
            hfovOverrideDeg = hfovText.trim().replace(',', '.').toFloatOrNull() ?: settings.cameraHfovOverrideDeg,
            vfovOverrideDeg = vfovText.trim().replace(',', '.').toFloatOrNull() ?: settings.cameraVfovOverrideDeg,
            trackWidthM = trackText.trim().replace(',', '.').toFloatOrNull() ?: settings.trackWidthM,
            pivotMinPwm = pivotText.trim().toIntOrNull() ?: settings.pivotMinPwm,
            profile = profile,
          )
          }
        },
        enabled = heightOk,
        colors = ButtonDefaults.buttonColors(containerColor = RadarCyan),
        shape = RoundedCornerShape(6.dp),
        modifier = Modifier.fillMaxWidth(),
      ) {
        Text(
          if (heightOk) "SAVE ROVER GEOMETRY (marks height calibrated)" else "ENTER A VALID CAMERA HEIGHT (0.03–2.0 m)",
          fontFamily = FontFamily.Monospace,
          fontWeight = FontWeight.Bold,
          color = Color.Black,
          fontSize = 11.sp,
        )
      }
    }
  }
}

private fun fmtSetting(v: Float, decimals: Int): String =
  String.format(java.util.Locale.US, "%.${decimals}f", v)

@Composable
private fun SectionTitle(title: String) {
  Text(
    text = title,
    fontFamily = FontFamily.Monospace,
    fontWeight = FontWeight.Bold,
    fontSize = 12.sp,
    color = RadarCyan,
    modifier = Modifier.padding(vertical = 4.dp),
  )
}

@Composable
private fun InfoCard(title: String, content: @Composable () -> Unit) {
  Card(
    modifier = Modifier.fillMaxWidth(),
    colors = CardDefaults.cardColors(containerColor = CardBackground),
    shape = RoundedCornerShape(8.dp),
    border = androidx.compose.foundation.BorderStroke(1.dp, Color(0xFF1E293B)),
  ) {
    Column(modifier = Modifier.padding(10.dp)) {
      Text(title, fontFamily = FontFamily.Monospace, fontSize = 11.sp, fontWeight = FontWeight.Bold, color = RadarCyan)
      Spacer(modifier = Modifier.height(4.dp))
      content()
    }
  }
}

@Composable
private fun Badge(label: String, color: Color, textColor: Color = TextPrimary) {
  Box(
    modifier = Modifier
      .clip(RoundedCornerShape(4.dp))
      .background(color)
      .padding(horizontal = 6.dp, vertical = 2.dp)
  ) {
    Text(
      text = label,
      fontFamily = FontFamily.Monospace,
      fontSize = 9.sp,
      fontWeight = FontWeight.Bold,
      color = textColor,
    )
  }
}

@Composable
private fun textFieldColors() = OutlinedTextFieldDefaults.colors(
  focusedBorderColor = RadarCyan,
  unfocusedBorderColor = Color(0xFF334155),
  focusedLabelColor = RadarCyan,
  unfocusedLabelColor = TextMuted,
  focusedTextColor = TextPrimary,
  unfocusedTextColor = TextPrimary,
)

