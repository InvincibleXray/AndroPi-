package io.github.invinciblexray.andropi.ui.screens

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.ModalBottomSheet
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.material3.rememberModalBottomSheetState
import androidx.compose.runtime.Composable
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.unit.dp
import io.github.invinciblexray.andropi.core.MirrorLevel
import io.github.invinciblexray.andropi.core.MirrorVerdict
import io.github.invinciblexray.andropi.robot.mode.RobotMode
import io.github.invinciblexray.andropi.ui.AndroPiTab
import io.github.invinciblexray.andropi.ui.AndroPiViewModel
import io.github.invinciblexray.andropi.ui.components.AutonomousNavCard
import io.github.invinciblexray.andropi.ui.components.CameraPreviewView
import io.github.invinciblexray.andropi.ui.components.SimCameraView
import io.github.invinciblexray.andropi.ui.components.FreeSpaceCard
import io.github.invinciblexray.andropi.ui.components.LocalMapView
import io.github.invinciblexray.andropi.ui.components.LocalizationCard
import io.github.invinciblexray.andropi.ui.components.ManualDriveCard
import io.github.invinciblexray.andropi.ui.components.MotionCard
import io.github.invinciblexray.andropi.ui.components.PerceptionStatusCard
import io.github.invinciblexray.andropi.ui.components.RoverStatusSummaryCard
import io.github.invinciblexray.andropi.ui.components.common.AppCard
import io.github.invinciblexray.andropi.ui.components.common.Banner
import io.github.invinciblexray.andropi.ui.components.common.SegmentedControl
import io.github.invinciblexray.andropi.ui.components.common.Tone
import io.github.invinciblexray.andropi.ui.components.collectForDisplay
import io.github.invinciblexray.andropi.ui.theme.AppOutline
import io.github.invinciblexray.andropi.ui.theme.AppSurface
import io.github.invinciblexray.andropi.ui.theme.Dimens
import io.github.invinciblexray.andropi.ui.theme.Shapes
import io.github.invinciblexray.andropi.ui.theme.TextMuted
import io.github.invinciblexray.andropi.vision.MotionState
import io.github.invinciblexray.andropi.vision.RecommendedCorridor
import androidx.compose.ui.graphics.Color

internal data class DriveNotice(val title: String, val text: String, val tone: Tone)

/** The one warning worth showing next to the drive buttons: stop first, then held, then caution. */
internal fun driveNotice(mirror: MirrorVerdict, heldReason: String?): DriveNotice? {
    val reasons = mirror.reasons.joinToString("\n") { "• $it" }
    val danger = mirror.isEStop || mirror.level == MirrorLevel.LOCAL_ESTOP
    return when {
        danger && reasons.isNotEmpty() -> DriveNotice("Emergency stop", reasons, Tone.DANGER)
        heldReason != null -> DriveNotice("Rover is held", heldReason, Tone.WARN)
        mirror.level != MirrorLevel.NOMINAL && reasons.isNotEmpty() -> DriveNotice("Caution: speed reduced", reasons, Tone.WARN)
        else -> null
    }
}

@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun DriveScreen(
    viewModel: AndroPiViewModel,
    onResetRequest: () -> Unit,
) {
    val status by viewModel.status.collectForDisplay()
    val settings by viewModel.settings.collectAsStateWithLifecycle()
    val localPose by viewModel.localPose.collectForDisplay()
    val mapState by viewModel.mapState.collectForDisplay()
    val centerOnRover by viewModel.centerOnRover.collectAsStateWithLifecycle()
    val zoom by viewModel.mapZoom.collectAsStateWithLifecycle()
    val activeGoal by viewModel.activeGoal.collectAsStateWithLifecycle()
    val activePath by viewModel.activePath.collectForDisplay()
    val navState by viewModel.navigationState.collectForDisplay()
    val lastCommand by viewModel.lastArbitratedCommand.collectForDisplay()
    val safetyVerdict by viewModel.lastSafetyVerdict.collectForDisplay()
    val semanticObjects by viewModel.semanticObjects.collectForDisplay()
    val things by viewModel.things.collectForDisplay()
    val followStatus by viewModel.followStatus.collectAsStateWithLifecycle()
    val roverMode by viewModel.roverMode.collectAsStateWithLifecycle()
    val showCameraPip by viewModel.showCameraPip.collectAsStateWithLifecycle()
    val trackedObjects by viewModel.trackedObjects.collectForDisplay()
    val showBoxes by viewModel.showBoundingBoxes.collectAsStateWithLifecycle()
    val showGrid by viewModel.showGrid.collectAsStateWithLifecycle()
    val isTorch by viewModel.isTorchEnabled.collectAsStateWithLifecycle()
    val selectedTargetId by viewModel.selectedTargetId.collectAsStateWithLifecycle()
    val landmarks = remember(localPose) { viewModel.landmarkManager.activeLandmarks }
    val keyframes = remember(mapState) { viewModel.spatialMap.storedKeyframes }
    var showDetails by rememberSaveable { mutableStateOf(false) }
    val geo = status.geometricVisionResult

    Row(
        modifier = Modifier
            .fillMaxSize()
            .padding(Dimens.SpaceS),
        horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
    ) {
        // Left: live map (+ optional camera preview)
        Box(
            modifier = Modifier
                .weight(0.6f)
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
                things = things,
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
            if (showCameraPip) {
                Box(
                    modifier = Modifier
                        .align(Alignment.TopStart)
                        .padding(start = Dimens.SpaceS, top = 64.dp)
                        .size(width = 200.dp, height = 128.dp)
                        .clip(Shapes.Small)
                        .border(1.dp, AppOutline, Shapes.Small)
                        .background(Color.Black)
                ) {
                    if (status.simulatorMode) {
                        SimCameraView(viewModel.simCameraState, Modifier.fillMaxSize())
                    } else {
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
        }

        // Right: controls, and below them a fixed place for warnings. A warning that appears while
        // driving must not push the drive buttons away from under the operator's finger.
        Column(
            modifier = Modifier
                .weight(0.4f)
                .fillMaxHeight(),
            verticalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
        ) {
          Column(
            modifier = Modifier
                .weight(1f)
                .verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
          ) {
            if (!settings.cameraHeightCalibrated && !status.simulatorMode) {
                Banner(
                    title = "Camera height not set",
                    text = "Distances use a 0.20 m placeholder. Measure floor to lens and save it in Settings.",
                    tone = Tone.WARN,
                    action = {
                        TextButton(onClick = { viewModel.selectTab(AndroPiTab.SETTINGS) }) { Text("Settings") }
                    },
                )
            }

            AppCard(title = "Drive mode") {
                SegmentedControl(
                    options = listOf(RobotMode.MANUAL to "Manual", RobotMode.AUTONOMOUS_NAVIGATION to "Autonomous"),
                    selected = if (roverMode == RobotMode.AUTONOMOUS_NAVIGATION) RobotMode.AUTONOMOUS_NAVIGATION else RobotMode.MANUAL,
                    onSelect = { viewModel.setRoverMode(it) },
                )
                Text(
                    "Path corridor and exploration are not available yet.",
                    style = MaterialTheme.typography.bodySmall,
                    color = TextMuted,
                )
            }

            if (roverMode == RobotMode.AUTONOMOUS_NAVIGATION) {
                AutonomousNavCard(
                    navigationState = navState,
                    activeGoal = activeGoal,
                    activePath = activePath,
                    lastCommand = lastCommand,
                    onSetGoalAhead = {
                        val heading = Math.toRadians(localPose.yawDeg.toDouble()).toFloat()
                        viewModel.setLocalGoal(
                            localPose.xM + 1.5f * kotlin.math.cos(heading),
                            localPose.yM + 1.5f * kotlin.math.sin(heading),
                        )
                    },
                    onClearGoal = { viewModel.clearLocalGoal() },
                    followStatus = followStatus,
                    onFollow = { viewModel.startFollowing() },
                    onStopFollowing = { viewModel.stopFollowing() },
                    onReturnHome = { viewModel.returnHome() },
                )
            } else {
                ManualDriveCard(
                    lastCommand = lastCommand,
                    onSendCommand = { v, w -> viewModel.sendManualCommand(v, w) },
                    onStop = { viewModel.stopManualCommand() },
                )
            }

            RoverStatusSummaryCard(
                localPose = localPose,
                status = status,
                settings = settings,
                onShowDetails = { showDetails = true },
            )
          }
          driveNotice(
              mirror = status.mirror,
              heldReason = if (roverMode == RobotMode.AUTONOMOUS_NAVIGATION) null else safetyVerdict?.heldReason(status.simulatorMode),
          )?.let { notice ->
              Banner(
                  title = notice.title,
                  text = notice.text,
                  tone = notice.tone,
                  modifier = Modifier
                      .heightIn(max = 112.dp)
                      .verticalScroll(rememberScrollState()),
              )
          }
        }
    }

    if (showDetails) {
        ModalBottomSheet(
            onDismissRequest = { showDetails = false },
            sheetState = rememberModalBottomSheetState(skipPartiallyExpanded = true),
            containerColor = AppSurface,
        ) {
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .verticalScroll(rememberScrollState())
                    .padding(horizontal = Dimens.SpaceL)
                    .padding(bottom = Dimens.SpaceXl),
                verticalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
            ) {
                Text("Details", style = MaterialTheme.typography.titleLarge)
                Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS)) {
                    LocalizationCard(localPose = localPose, modifier = Modifier.weight(1f))
                    PerceptionStatusCard(status = status, settings = settings, modifier = Modifier.weight(1f))
                }
                Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS)) {
                    FreeSpaceCard(
                        freeSpace = geo?.freeSpace,
                        recommendedCorridor = geo?.recommendedCorridor ?: RecommendedCorridor.NONE_AVAILABLE,
                        modifier = Modifier.weight(1f),
                    )
                    MotionCard(
                        motionState = geo?.motionState ?: MotionState.UNKNOWN,
                        motionConfidence = geo?.motionConfidence ?: 0f,
                        isImuAvailable = status.imu.reading != null,
                        modifier = Modifier.weight(1f),
                    )
                }
            }
        }
    }
}
