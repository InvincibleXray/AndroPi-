package io.github.invinciblexray.andropi.ui.screens

import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.runtime.Composable
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.compose.runtime.getValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import io.github.invinciblexray.andropi.ui.components.collectForDisplay
import io.github.invinciblexray.andropi.ui.AndroPiViewModel
import io.github.invinciblexray.andropi.ui.components.CameraPreviewView
import io.github.invinciblexray.andropi.ui.components.SimCameraView
import io.github.invinciblexray.andropi.ui.components.VisualInertialMotionView
import io.github.invinciblexray.andropi.ui.theme.Dimens
import io.github.invinciblexray.andropi.ui.theme.Shapes

/** Live camera with detections (left) and the visual-inertial motion view (right). */
@Composable
fun CameraScreen(viewModel: AndroPiViewModel) {
    val status by viewModel.status.collectForDisplay()
    val simCamera by viewModel.simCameraState.collectAsStateWithLifecycle()
    val trackedObjects by viewModel.trackedObjects.collectForDisplay()
    val semanticObjects by viewModel.semanticObjects.collectForDisplay()
    val showBoxes by viewModel.showBoundingBoxes.collectAsStateWithLifecycle()
    val showGrid by viewModel.showGrid.collectAsStateWithLifecycle()
    val isTorch by viewModel.isTorchEnabled.collectAsStateWithLifecycle()
    val selectedTargetId by viewModel.selectedTargetId.collectAsStateWithLifecycle()

    Row(
        modifier = Modifier
            .fillMaxSize()
            .padding(Dimens.SpaceS),
        horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
    ) {
        Box(
            modifier = Modifier
                .weight(0.58f)
                .fillMaxHeight()
                .clip(Shapes.Medium)
                .background(Color.Black),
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
                    modifier = Modifier.fillMaxSize(),
                )
            }
        }
        Box(
            modifier = Modifier
                .weight(0.42f)
                .fillMaxHeight()
                .clip(Shapes.Medium),
        ) {
            VisualInertialMotionView(
                result = status.geometricVisionResult,
                imuReading = if (status.simulatorMode) simCamera.imu else status.imu.reading,
                fps = status.perceptionFps.takeIf { it > 0 } ?: status.camera.analysisFps,
                latencyMs = status.perceptionLatencyMs,
                semanticObjects = semanticObjects,
                modifier = Modifier.fillMaxSize(),
            )
        }
    }
}
