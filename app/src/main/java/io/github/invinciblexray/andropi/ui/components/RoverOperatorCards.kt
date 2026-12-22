package io.github.invinciblexray.andropi.ui.components

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.filled.RotateLeft
import androidx.compose.material.icons.automirrored.filled.RotateRight
import androidx.compose.material.icons.filled.KeyboardArrowDown
import androidx.compose.material.icons.filled.KeyboardArrowUp
import androidx.compose.material.icons.filled.Stop
import androidx.compose.material3.Icon
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.unit.dp
import io.github.invinciblexray.andropi.core.NodeSettings
import io.github.invinciblexray.andropi.core.NodeStatus
import io.github.invinciblexray.andropi.core.model.ManualSpeedSetting
import io.github.invinciblexray.andropi.fusion.FreeSpaceClearance
import io.github.invinciblexray.andropi.fusion.FusedFreeSpace
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.MonocularScaleState
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.nav.arbiter.ArbitratedCommand
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.planner.PlannedPath
import io.github.invinciblexray.andropi.nav.state.NavigationState
import io.github.invinciblexray.andropi.nav.state.NavigationStateSnapshot
import io.github.invinciblexray.andropi.ui.components.common.AppCard
import io.github.invinciblexray.andropi.ui.components.common.Banner
import io.github.invinciblexray.andropi.ui.components.common.MetricRow
import io.github.invinciblexray.andropi.ui.components.common.MetricTile
import io.github.invinciblexray.andropi.ui.components.common.PrimaryButton
import io.github.invinciblexray.andropi.ui.components.common.SecondaryButton
import io.github.invinciblexray.andropi.ui.components.common.SegmentedControl
import io.github.invinciblexray.andropi.ui.components.common.StatusChip
import io.github.invinciblexray.andropi.ui.components.common.Tone
import io.github.invinciblexray.andropi.ui.components.common.color
import io.github.invinciblexray.andropi.ui.theme.AppAccent
import io.github.invinciblexray.andropi.ui.theme.AppDanger
import io.github.invinciblexray.andropi.ui.theme.AppPrimary
import io.github.invinciblexray.andropi.ui.theme.AppSuccess
import io.github.invinciblexray.andropi.ui.theme.AppSurfaceHigh
import io.github.invinciblexray.andropi.ui.theme.Dimens
import io.github.invinciblexray.andropi.ui.theme.Shapes
import io.github.invinciblexray.andropi.ui.theme.TextMuted
import io.github.invinciblexray.andropi.ui.theme.TextPrimary
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.MotionState
import io.github.invinciblexray.andropi.vision.RecommendedCorridor
import java.util.Locale

// ---------------------------------------------------------------------------
// State -> label/tone helpers (shared by Drive screen and detail cards)
// ---------------------------------------------------------------------------

internal fun TrackingQuality.labelTone(): Pair<String, Tone> = when (this) {
    TrackingQuality.TRACKING -> "Tracking" to Tone.OK
    TrackingQuality.DEGRADED -> "Degraded" to Tone.WARN
    TrackingQuality.LOST -> "Lost" to Tone.DANGER
    TrackingQuality.RELOCALIZING -> "Relocalizing" to Tone.INFO
    TrackingQuality.INITIALIZING -> "Starting" to Tone.NEUTRAL
}

internal fun MotionState.labelTone(): Pair<String, Tone> = when (this) {
    MotionState.FORWARD_TRANSLATION -> "Forward" to Tone.OK
    MotionState.BACKWARD_TRANSLATION -> "Reverse" to Tone.INFO
    MotionState.TURNING_LEFT -> "Turning left" to Tone.INFO
    MotionState.TURNING_RIGHT -> "Turning right" to Tone.INFO
    MotionState.COMBINED_MOTION -> "Moving + turning" to Tone.INFO
    MotionState.STATIONARY -> "Stationary" to Tone.NEUTRAL
    MotionState.IMU_ONLY -> "IMU only" to Tone.WARN
    MotionState.VISUAL_TRACKING_LOST -> "Visual lost" to Tone.DANGER
    MotionState.UNKNOWN -> "Unknown" to Tone.NEUTRAL
}

internal fun RecommendedCorridor.labelTone(): Pair<String, Tone> = when (this) {
    RecommendedCorridor.CENTER -> "Straight" to Tone.OK
    RecommendedCorridor.LEFT_DETOUR -> "Detour left" to Tone.INFO
    RecommendedCorridor.RIGHT_DETOUR -> "Detour right" to Tone.INFO
    RecommendedCorridor.CENTER_CREEP -> "Ahead, slowly" to Tone.NEUTRAL
    RecommendedCorridor.NONE_AVAILABLE -> "No clear route" to Tone.DANGER
}

internal fun NavigationState.tone(): Tone = when (this) {
    NavigationState.NAVIGATING -> Tone.OK
    NavigationState.READY, NavigationState.STOPPING, NavigationState.GOAL_REACHED -> Tone.INFO
    NavigationState.SLOWING, NavigationState.AVOIDING, NavigationState.REPLANNING,
    NavigationState.PERCEPTION_UNCERTAIN -> Tone.WARN
    NavigationState.ESTOP, NavigationState.FAULT, NavigationState.LOCALIZATION_LOST,
    NavigationState.LINK_LOST -> Tone.DANGER
    else -> Tone.NEUTRAL
}

internal fun NavigationState.friendly(): String =
    label.lowercase(Locale.US).replaceFirstChar { it.titlecase(Locale.US) }

internal fun perceptionLatencyMs(status: NodeStatus): Int = when {
    status.benchmarkReport != null && status.benchmarkReport.latencyP50Ms > 0 -> status.benchmarkReport.latencyP50Ms.toInt()
    status.benchmarkSnapshot != null && status.benchmarkSnapshot.avgLatencyMs > 0 -> status.benchmarkSnapshot.avgLatencyMs.toInt()
    status.perceptionLatencyMs > 0 -> status.perceptionLatencyMs.toInt()
    else -> 0
}

private fun f(fmt: String, vararg a: Any): String = String.format(Locale.US, fmt, *a)

// ---------------------------------------------------------------------------
// Manual drive
// ---------------------------------------------------------------------------

/**
 * Manual drive: speed selector + D-pad. Commands go ViewModel -> AutonomousNavigator
 * -> CommandArbiter (safety gate still applies; E-STOP still overrides).
 */
@Composable
fun ManualDriveCard(
    lastCommand: ArbitratedCommand?,
    onSendCommand: (Float, Float) -> Unit,
    onStop: () -> Unit,
    modifier: Modifier = Modifier,
) {
    var speedTier by remember { mutableIntStateOf(1) } // 0 slow, 1 normal, 2 fast
    val linearSpeed = ManualSpeedSetting.fromTier(speedTier).linearVelocityMps
    val angularSpeed = when (speedTier) {
        0 -> 0.35f
        2 -> 0.70f
        else -> 0.50f
    }
    val cmd = lastCommand?.command
    val pad = remember { DrivePadOwner() }

    AppCard(modifier = modifier, title = "Manual drive") {
        SegmentedControl(
            options = listOf(0 to "Slow", 1 to "Normal", 2 to "Fast"),
            selected = speedTier,
            onSelect = { speedTier = it },
        )
        Column(
            modifier = Modifier.fillMaxWidth(),
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
        ) {
            HoldDriveButton(Icons.Filled.KeyboardArrowUp, "Forward", AppSuccess, pad, onStop) { onSendCommand(linearSpeed, 0f) }
            Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS)) {
                HoldDriveButton(Icons.AutoMirrored.Filled.RotateLeft, "Left", AppPrimary, pad, onStop) { onSendCommand(0f, angularSpeed) }
                DriveButtonFace(
                    Icons.Filled.Stop, "Stop", AppDanger, filled = true,
                    modifier = Modifier.clickable(role = Role.Button) { pad.releaseAll(); onStop() },
                )
                HoldDriveButton(Icons.AutoMirrored.Filled.RotateRight, "Right", AppPrimary, pad, onStop) { onSendCommand(0f, -angularSpeed) }
            }
            HoldDriveButton(Icons.Filled.KeyboardArrowDown, "Reverse", AppAccent, pad, onStop) { onSendCommand(-linearSpeed, 0f) }
            Text("Hold a button to drive. Let go to stop.", style = MaterialTheme.typography.bodySmall, color = TextMuted)
        }
        MetricRow(
            label = "Command",
            value = if (cmd != null) f("v %+.2f m/s  ω %+.2f", cmd.linearVelocityMps, cmd.angularVelocityRadS) else "v +0.00 m/s  ω +0.00",
        )
    }
}

/** The one press that drives. A second finger is ignored, and Stop ends a press that is still held. */
internal class DrivePadOwner {
    private var owner: Any? by mutableStateOf(null)

    fun claim(press: Any): Boolean {
        if (owner != null) return false
        owner = press
        return true
    }

    fun owns(press: Any): Boolean = owner === press

    /** True when [press] was the one driving, so the rover has to be stopped. */
    fun release(press: Any): Boolean {
        if (owner !== press) return false
        owner = null
        return true
    }

    fun releaseAll() {
        owner = null
    }
}

/**
 * Dead-man button: calls [onHold] again and again while a finger is on it and [onRelease] when it
 * is lifted or the touch is cancelled (screen change, app in background). The navigator also stops
 * the rover by itself when the repeats stop.
 */
@Composable
private fun HoldDriveButton(
    icon: ImageVector,
    label: String,
    color: Color,
    pad: DrivePadOwner,
    onRelease: () -> Unit,
    onHold: () -> Unit,
) {
    val hold by rememberUpdatedState(onHold)
    val release by rememberUpdatedState(onRelease)
    var pressed by remember { mutableStateOf(false) }
    DriveButtonFace(
        icon, label, color, filled = pressed,
        modifier = Modifier.pointerInput(pad) {
            awaitEachGesture {
                val down = awaitFirstDown()
                down.consume()
                val press = Any()
                if (pad.claim(press)) {
                    try {
                        pressed = true
                        while (pad.owns(press)) {
                            hold()
                            val event = withTimeoutOrNull(HOLD_REPEAT_MS) { awaitPointerEvent() } ?: continue
                            // Consumed, so that a drifting finger does not scroll the page instead.
                            event.changes.forEach { it.consume() }
                            if (event.changes.none { it.id == down.id && it.pressed }) break
                        }
                    } finally {
                        pressed = false
                        if (pad.release(press)) release()
                    }
                }
            }
        },
    )
}

/** Repeat interval of a held drive button; must stay well below AndroPiViewModel.MANUAL_HOLD_MS. */
private const val HOLD_REPEAT_MS = 150L

@Composable
private fun DriveButtonFace(
    icon: ImageVector,
    label: String,
    color: Color,
    filled: Boolean,
    modifier: Modifier = Modifier,
) {
    Column(
        modifier = Modifier
            .size(width = 84.dp, height = Dimens.TouchLarge)
            .clip(Shapes.Small)
            .background(if (filled) color else color.copy(alpha = 0.14f))
            .border(1.dp, color.copy(alpha = if (filled) 1f else 0.6f), Shapes.Small)
            .then(modifier)
            .semantics { contentDescription = label },
        horizontalAlignment = Alignment.CenterHorizontally,
        verticalArrangement = Arrangement.Center,
    ) {
        Icon(icon, contentDescription = null, tint = if (filled) Color.White else color, modifier = Modifier.size(26.dp))
        Text(label, style = MaterialTheme.typography.labelMedium, color = if (filled) Color.White else TextPrimary)
    }
}

// ---------------------------------------------------------------------------
// Autonomous navigation
// ---------------------------------------------------------------------------

@Composable
fun AutonomousNavCard(
    navigationState: NavigationStateSnapshot?,
    activeGoal: LocalGoal?,
    activePath: PlannedPath?,
    lastCommand: ArbitratedCommand?,
    onSetGoalAhead: () -> Unit,
    onClearGoal: () -> Unit,
    followStatus: String?,
    onFollow: () -> Unit,
    onStopFollowing: () -> Unit,
    onReturnHome: () -> Unit,
    modifier: Modifier = Modifier,
) {
    val state = navigationState?.state ?: NavigationState.IDLE
    val hasGoal = activeGoal != null && activeGoal.valid
    AppCard(
        modifier = modifier,
        title = "Autonomous",
        trailing = { StatusChip(state.friendly(), state.tone()) },
    ) {
        // One text that always takes two lines, or the buttons below would move under the finger.
        Text(
            navigationState?.reason?.takeIf { it.isNotBlank() && state != NavigationState.IDLE }
                ?: if (hasGoal) "" else "Tap a point on the map to set a goal, or use the buttons below.",
            style = MaterialTheme.typography.bodySmall,
            color = TextMuted,
            minLines = 2,
        )
        MetricRow("Goal", if (hasGoal) f("%+.1f, %+.1f m", activeGoal!!.targetX, activeGoal.targetY) else "None")
        MetricRow(
            "Path",
            if (activePath != null && !activePath.isEmpty) f("%.1f m · %d points", activePath.totalLengthM, activePath.size) else "None",
        )
        lastCommand?.command?.let {
            MetricRow("Command", f("v %+.2f  ω %+.2f", it.linearVelocityMps, it.angularVelocityRadS))
        }
        if (followStatus != null) {
            MetricRow("Follow me", followStatus)
            SecondaryButton("Stop following", onStopFollowing, Modifier.fillMaxWidth())
        } else {
            Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS)) {
                if (hasGoal) {
                    SecondaryButton("Clear goal", onClearGoal, Modifier.weight(1f))
                } else {
                    PrimaryButton("Goal 1.5 m ahead", onSetGoalAhead, Modifier.weight(1f))
                }
            }
            if (!hasGoal) {
                Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS)) {
                    SecondaryButton("Follow me", onFollow, Modifier.weight(1f))
                    SecondaryButton("Return home", onReturnHome, Modifier.weight(1f))
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Compact status summary (Drive screen)
// ---------------------------------------------------------------------------

@Composable
fun RoverStatusSummaryCard(
    localPose: LocalPose?,
    status: NodeStatus,
    settings: NodeSettings,
    onShowDetails: () -> Unit,
    modifier: Modifier = Modifier,
) {
    val geo = status.geometricVisionResult
    val (trackLabel, trackTone) = (localPose?.trackingState ?: TrackingQuality.INITIALIZING).labelTone()
    val (motionLabel, motionTone) = (geo?.motionState ?: MotionState.UNKNOWN).labelTone()
    val (routeLabel, routeTone) = (geo?.recommendedCorridor ?: RecommendedCorridor.NONE_AVAILABLE).labelTone()
    val centerDist = geo?.freeSpace?.center?.clearDistanceM

    AppCard(modifier = modifier, title = "Status") {
        Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS)) {
            MetricTile(
                label = "Position · $trackLabel",
                value = localPose?.let { f("%+.1f, %+.1f m", it.xM, it.yM) } ?: "—",
                caption = localPose?.let { f("Heading %+.0f°", it.yawDeg) },
                valueColor = trackTone.color().takeIf { trackTone == Tone.DANGER } ?: TextPrimary,
                modifier = Modifier.weight(1f),
            )
            MetricTile(
                label = "Motion",
                value = motionLabel,
                valueColor = motionTone.color().takeIf { motionTone != Tone.NEUTRAL } ?: TextPrimary,
                caption = geo?.let { "${(it.motionConfidence * 100).toInt()}% confidence" },
                modifier = Modifier.weight(1f),
            )
        }
        Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS)) {
            MetricTile(
                label = "Route",
                value = routeLabel,
                valueColor = routeTone.color(),
                caption = centerDist?.let { f("Ahead clear %.1f m", it) },
                modifier = Modifier.weight(1f),
            )
            val fps = if (status.perceptionFps > 0.1f) status.perceptionFps else status.camera.analysisFps
            MetricTile(
                label = "Detection",
                value = if (settings.phonePerceptionEnabled) settings.selectedDetectorModel.displayName else "Off",
                caption = if (settings.phonePerceptionEnabled) {
                    "${perceptionLatencyMs(status)} ms · ${f("%.0f", fps)} Hz · ${status.radarObjects.size} obj"
                } else null,
                modifier = Modifier.weight(1f),
            )
        }
        SecondaryButton("More details", onShowDetails, Modifier.fillMaxWidth())
    }
}

// ---------------------------------------------------------------------------
// Detail cards (shown in the Drive "More details" sheet)
// ---------------------------------------------------------------------------

@Composable
fun LocalizationCard(localPose: LocalPose?, modifier: Modifier = Modifier) {
    val quality = localPose?.trackingState ?: TrackingQuality.INITIALIZING
    val (label, tone) = quality.labelTone()
    val scale = localPose?.scaleState ?: MonocularScaleState.SCALE_UNKNOWN
    val metric = scale == MonocularScaleState.SCALE_ESTIMATED
    val conf = localPose?.confidence ?: 0f
    AppCard(modifier = modifier, title = "Localization", trailing = { StatusChip(label, tone) }) {
        when (quality) {
            TrackingQuality.LOST -> Banner("Position lost. Map is not confirmed.", Tone.DANGER)
            TrackingQuality.RELOCALIZING -> Banner("Matching saved landmarks…", Tone.INFO)
            else -> Unit
        }
        val unit = if (metric) " m" else " (rel)"
        MetricRow("X", localPose?.let { f("%+.2f", it.xM) + unit } ?: "—")
        MetricRow("Y", localPose?.let { f("%+.2f", it.yM) + unit } ?: "—")
        MetricRow("Heading", localPose?.let { f("%+.1f°", it.yawDeg) } ?: "—")
        MetricRow(
            "Scale",
            when (scale) {
                MonocularScaleState.SCALE_ESTIMATED -> "Estimated"
                MonocularScaleState.SCALE_UNRELIABLE -> "Unreliable"
                MonocularScaleState.SCALE_UNKNOWN -> "Unknown"
            },
        )
        ConfidenceBar(conf, tone.color())
    }
}

@Composable
fun MotionCard(
    motionState: MotionState,
    motionConfidence: Float,
    isImuAvailable: Boolean,
    modifier: Modifier = Modifier,
) {
    val (label, tone) = motionState.labelTone()
    val source = when {
        isImuAvailable && motionState != MotionState.UNKNOWN -> "Camera + IMU"
        isImuAvailable -> "IMU only"
        motionState != MotionState.UNKNOWN -> "Camera only"
        else -> "No source"
    }
    AppCard(modifier = modifier, title = "Motion", trailing = { StatusChip(label, tone) }) {
        MetricRow("Source", source)
        MetricRow("Confidence", "${(motionConfidence * 100).toInt()}%")
        ConfidenceBar(motionConfidence, tone.color())
    }
}

@Composable
fun FreeSpaceCard(
    freeSpace: FusedFreeSpace?,
    recommendedCorridor: RecommendedCorridor,
    modifier: Modifier = Modifier,
) {
    val (label, tone) = recommendedCorridor.labelTone()
    AppCard(modifier = modifier, title = "Free space", trailing = { StatusChip(label, tone) }) {
        Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS)) {
            CorridorTile("Left", freeSpace?.left?.clearDistanceM ?: 0f, freeSpace?.left?.clearance ?: FreeSpaceClearance.UNKNOWN, Modifier.weight(1f))
            CorridorTile("Center", freeSpace?.center?.clearDistanceM ?: 0f, freeSpace?.center?.clearance ?: FreeSpaceClearance.UNKNOWN, Modifier.weight(1f))
            CorridorTile("Right", freeSpace?.right?.clearDistanceM ?: 0f, freeSpace?.right?.clearance ?: FreeSpaceClearance.UNKNOWN, Modifier.weight(1f))
        }
        Text("Unknown space is treated as not safe.", style = MaterialTheme.typography.bodySmall, color = TextMuted)
    }
}

@Composable
private fun CorridorTile(label: String, distM: Float, clearance: FreeSpaceClearance, modifier: Modifier) {
    val (text, tone) = when (clearance) {
        FreeSpaceClearance.CLEAR_WITH_CONFIDENCE -> f("%.1f m", distM) to Tone.OK
        FreeSpaceClearance.BLOCKED -> "Blocked" to Tone.DANGER
        FreeSpaceClearance.CONFLICTING -> "Uncertain" to Tone.WARN
        FreeSpaceClearance.UNKNOWN -> "Unknown" to Tone.NEUTRAL
    }
    MetricTile(label = label, value = text, valueColor = tone.color().takeIf { tone != Tone.NEUTRAL } ?: TextMuted, modifier = modifier)
}

@Composable
fun PerceptionStatusCard(status: NodeStatus, settings: NodeSettings, modifier: Modifier = Modifier) {
    val geo = status.geometricVisionResult
    val onDevice = settings.phonePerceptionEnabled
    val (trustLabel, trustTone) = when (geo?.geometryTrust ?: GeometryTrustLevel.UNTRUSTED) {
        GeometryTrustLevel.TRUSTED -> "Trusted" to Tone.OK
        GeometryTrustLevel.DEGRADED -> "Degraded" to Tone.WARN
        GeometryTrustLevel.UNTRUSTED -> "Untrusted" to Tone.DANGER
    }
    val latency = perceptionLatencyMs(status)
    val fps = when {
        status.perceptionFps > 0.1f -> status.perceptionFps
        onDevice && status.camera.analysisFps > 0.1f -> status.camera.analysisFps
        else -> 0f
    }
    AppCard(
        modifier = modifier,
        title = "Perception",
        trailing = { StatusChip(if (onDevice) "On device" else "Off", if (onDevice) Tone.OK else Tone.NEUTRAL) },
    ) {
        MetricRow("Model", settings.selectedDetectorModel.displayName)
        MetricRow("Latency", if (latency > 0) "$latency ms" else if (onDevice) "Measuring…" else "—")
        MetricRow("Rate", f("%.1f Hz", fps))
        MetricRow("Objects", "${status.radarObjects.size}")
        MetricRow("Geometry", trustLabel, valueColor = trustTone.color())
    }
}

@Composable
private fun ConfidenceBar(value: Float, color: Color) {
    LinearProgressIndicator(
        progress = { value.coerceIn(0f, 1f) },
        modifier = Modifier
            .fillMaxWidth()
            .padding(top = 2.dp),
        color = color,
        trackColor = AppSurfaceHigh,
    )
}
