package io.github.invinciblexray.andropi.ui.screens

import androidx.compose.foundation.background
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.PlayArrow
import androidx.compose.material.icons.filled.PowerSettingsNew
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import io.github.invinciblexray.andropi.bridge.LinkStatus
import io.github.invinciblexray.andropi.core.Availability
import io.github.invinciblexray.andropi.core.BridgeKind
import io.github.invinciblexray.andropi.core.MirrorLevel
import io.github.invinciblexray.andropi.core.NodeStatus
import io.github.invinciblexray.andropi.core.SocketState
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.nav.state.NavigationState
import io.github.invinciblexray.andropi.nav.state.NavigationStateSnapshot
import io.github.invinciblexray.andropi.ui.components.common.EStopButton
import io.github.invinciblexray.andropi.ui.components.common.PrimaryButton
import io.github.invinciblexray.andropi.ui.components.common.SecondaryButton
import io.github.invinciblexray.andropi.ui.components.common.StatusChip
import io.github.invinciblexray.andropi.ui.components.common.Tone
import io.github.invinciblexray.andropi.ui.theme.AppSuccess
import io.github.invinciblexray.andropi.ui.theme.AppOnPrimary
import io.github.invinciblexray.andropi.ui.theme.AppSurface
import io.github.invinciblexray.andropi.ui.theme.Dimens
import io.github.invinciblexray.andropi.ui.theme.TextMuted
import io.github.invinciblexray.andropi.ui.theme.TextPrimary
import java.util.Locale

/** One subsystem's honest state. No fake green: unknown/off is shown as such. */
data class SubsystemStatus(val label: String, val tone: Tone)

/** Overall safety verdict (worst of nav E-STOP, hardware E-STOP, safety mirror). */
fun safetyStatus(status: NodeStatus, nav: NavigationStateSnapshot?): SubsystemStatus {
    val mirror = status.mirror
    val estop = nav?.state == NavigationState.ESTOP ||
        status.bridge.telemetry?.estop == true ||
        mirror.isEStop || mirror.level == MirrorLevel.LOCAL_ESTOP
    return when {
        estop -> SubsystemStatus("E-STOP", Tone.DANGER)
        mirror.level == MirrorLevel.CAUTION -> SubsystemStatus("Caution", Tone.WARN)
        status.running -> SubsystemStatus("Safe", Tone.OK)
        else -> SubsystemStatus("Standby", Tone.NEUTRAL)
    }
}

fun subsystemStatuses(status: NodeStatus): List<SubsystemStatus> {
    val camFps = status.perceptionFps.takeIf { it > 0 } ?: status.camera.analysisFps
    val cam = when {
        status.camera.isActive && camFps > 0.5f -> SubsystemStatus("Camera ${String.format(Locale.US, "%.0f", camFps)} fps", Tone.OK)
        status.camera.isActive -> SubsystemStatus("Camera idle", Tone.WARN)
        status.camera.availability == Availability.NO_PERMISSION -> SubsystemStatus("Camera: no permission", Tone.DANGER)
        else -> SubsystemStatus("Camera off", Tone.NEUTRAL)
    }

    val r = status.imu.reading
    val imuOk = status.imu.availability == Availability.AVAILABLE && r != null
    val imu = when {
        imuOk && kotlin.math.abs(r!!.pitchDeg) > 20f -> SubsystemStatus("Tilt ${r.pitchDeg.toInt()}°", Tone.WARN)
        imuOk -> SubsystemStatus("IMU", Tone.OK)
        status.imu.availability == Availability.WAITING -> SubsystemStatus("IMU waiting", Tone.WARN)
        else -> SubsystemStatus("IMU off", Tone.NEUTRAL)
    }

    val loc = when (status.localPose?.trackingState ?: TrackingQuality.INITIALIZING) {
        TrackingQuality.TRACKING -> SubsystemStatus("Position", Tone.OK)
        TrackingQuality.DEGRADED -> SubsystemStatus("Position weak", Tone.WARN)
        TrackingQuality.LOST -> SubsystemStatus("Position lost", Tone.DANGER)
        TrackingQuality.RELOCALIZING -> SubsystemStatus("Relocalizing", Tone.INFO)
        TrackingQuality.INITIALIZING -> SubsystemStatus("Position starting", Tone.NEUTRAL)
    }

    val bridgeUp = status.bridge.status is LinkStatus.Connected
    val backendUp = status.backend.socket is SocketState.Connected || status.backend.isConnected
    val link = when {
        status.simulatorMode && bridgeUp -> SubsystemStatus("Simulator", Tone.INFO)
        status.simulatorMode -> SubsystemStatus("Simulator offline", Tone.WARN)
        bridgeUp && status.bridge.kind == BridgeKind.WIFI -> SubsystemStatus("Rover Wi-Fi", Tone.OK)
        bridgeUp -> SubsystemStatus("Rover USB", Tone.OK)
        else -> SubsystemStatus("Rover offline", Tone.DANGER)
    }
    val list = mutableListOf(link, cam, imu, loc)
    when {
        backendUp -> list += SubsystemStatus("Server", Tone.OK)
        status.backend.socket is SocketState.Connecting -> list += SubsystemStatus("Server connecting", Tone.WARN)
        else -> Unit // standalone is normal; don't add noise
    }
    return list
}

/**
 * Single status strip at the top of every screen: name, safety, subsystems,
 * start/stop and the always-visible E-STOP.
 */
@Composable
fun StatusStrip(
    recording: Boolean,
    status: NodeStatus,
    nav: NavigationStateSnapshot?,
    onStart: () -> Unit,
    onStop: () -> Unit,
    onEStop: () -> Unit,
    onClearEStop: () -> Unit,
    modifier: Modifier = Modifier,
) {
    val safety = safetyStatus(status, nav)
    Row(
        modifier = modifier
            .fillMaxWidth()
            .background(AppSurface)
            .heightIn(min = 64.dp)
            .padding(horizontal = Dimens.SpaceM, vertical = Dimens.SpaceS),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceM),
    ) {
        Column {
            Text("AndroPi", style = MaterialTheme.typography.titleMedium, color = TextPrimary)
            Text(
                status.vehicleId,
                style = MaterialTheme.typography.labelSmall,
                color = TextMuted,
                maxLines = 1,
                overflow = TextOverflow.Ellipsis,
            )
        }
        // Outside the scrolling row: must never scroll out of sight.
        if (status.simulatorMode) StatusChip("SIMULATION", Tone.WARN, filled = true)
        Row(
            modifier = Modifier
                .weight(1f)
                .horizontalScroll(rememberScrollState()),
            horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            if (recording) StatusChip("Recording", Tone.DANGER)
            StatusChip(safety.label, safety.tone, filled = safety.tone == Tone.DANGER || safety.tone == Tone.WARN)
            subsystemStatuses(status).forEach { StatusChip(it.label, it.tone) }
        }
        if (status.running) {
            SecondaryButton("Stop", onStop, icon = Icons.Filled.PowerSettingsNew)
        } else {
            PrimaryButton(
                "Start",
                onStart,
                icon = Icons.Filled.PlayArrow,
                containerColor = AppSuccess,
                contentColor = AppOnPrimary,
            )
        }
        EStopButton(
            latched = nav?.state == NavigationState.ESTOP,
            onStop = onEStop,
            onClear = onClearEStop,
        )
    }
}
