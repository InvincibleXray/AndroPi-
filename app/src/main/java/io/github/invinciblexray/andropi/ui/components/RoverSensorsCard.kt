package io.github.invinciblexray.andropi.ui.components

import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Refresh
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Switch
import androidx.compose.material3.SwitchDefaults
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.unit.dp
import io.github.invinciblexray.andropi.robot.sensors.SensorEntry
import io.github.invinciblexray.andropi.robot.sensors.SensorHealth
import io.github.invinciblexray.andropi.robot.sensors.SensorPanelState
import io.github.invinciblexray.andropi.ui.components.common.AppCard
import io.github.invinciblexray.andropi.ui.components.common.Banner
import io.github.invinciblexray.andropi.ui.components.common.SecondaryButton
import io.github.invinciblexray.andropi.ui.components.common.StatusChip
import io.github.invinciblexray.andropi.ui.components.common.Tone
import io.github.invinciblexray.andropi.ui.theme.AppBackground
import io.github.invinciblexray.andropi.ui.theme.AppOnPrimary
import io.github.invinciblexray.andropi.ui.theme.AppOutline
import io.github.invinciblexray.andropi.ui.theme.AppSuccess
import io.github.invinciblexray.andropi.ui.theme.AppSurfaceHigh
import io.github.invinciblexray.andropi.ui.theme.AppType
import io.github.invinciblexray.andropi.ui.theme.Dimens
import io.github.invinciblexray.andropi.ui.theme.Shapes
import io.github.invinciblexray.andropi.ui.theme.TextMuted
import io.github.invinciblexray.andropi.ui.theme.TextPrimary
import java.util.Locale

/**
 * Rover sensors: every optional sensor the ESP32 auto-detected (protocol 1.2 CAPS) plus the
 * phone IMU, each with status, live value and an ON/OFF switch. Turning a sensor ON lets its
 * readings feed the safety layer (front range -> forward block); OFF stops them at the firmware.
 */
@Composable
fun RoverSensorsCard(
    panel: SensorPanelState,
    onToggle: (sensorId: String, on: Boolean) -> Unit,
    onRescan: () -> Unit,
    modifier: Modifier = Modifier,
) {
    AppCard(
        modifier = modifier,
        title = "Rover sensors",
        trailing = {
            SecondaryButton("Re-scan", onRescan, enabled = panel.roverConnected, icon = Icons.Filled.Refresh)
        },
    ) {
        Text(headerLine(panel), style = MaterialTheme.typography.bodySmall, color = TextMuted)
        panel.sensors.forEach { entry ->
            SensorRow(entry = entry, onToggle = onToggle, linkUp = panel.roverConnected)
        }
        if (panel.roverConnected && panel.sensors.none { it.switchable }) {
            Banner(
                text = if (panel.firmwareWithoutAutoDetect) {
                    "No sensor report: firmware is older than 1.2. Flash firmware 1.2, then Re-scan."
                } else {
                    "Waiting for the rover sensor report…"
                },
                tone = Tone.WARN,
            )
        }
        panel.reflexStopM?.let {
            Text(
                "Safety reflex: an ON front range sensor below ${String.format(Locale.US, "%.2f", it)} m blocks forward motion.",
                style = MaterialTheme.typography.bodySmall,
                color = TextMuted,
            )
        }
    }
}

@Composable
private fun SensorRow(entry: SensorEntry, onToggle: (String, Boolean) -> Unit, linkUp: Boolean) {
    val (healthLabel, tone) = healthLabelTone(entry.health)
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .heightIn(min = 56.dp)
            .clip(Shapes.Small)
            .background(AppBackground)
            .padding(horizontal = Dimens.SpaceM, vertical = Dimens.SpaceS),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceM),
    ) {
        Column(Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(2.dp)) {
            Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS)) {
                Text(entry.label, style = MaterialTheme.typography.bodyLarge, color = TextPrimary)
                Text(entry.mount, style = MaterialTheme.typography.bodySmall, color = TextMuted)
            }
            Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS)) {
                StatusChip(if (entry.pending) "Switching…" else healthLabel, if (entry.pending) Tone.INFO else tone)
                entry.valueText?.let { Text(it, style = AppType.Numeric, color = TextPrimary) }
                if (!entry.switchable) Text("Always on", style = MaterialTheme.typography.bodySmall, color = TextMuted)
            }
            hintFor(entry)?.let { Text(it, style = MaterialTheme.typography.bodySmall, color = TextMuted) }
        }
        if (entry.switchable) {
            Switch(
                checked = if (entry.pending) !entry.enabled else entry.enabled,
                onCheckedChange = { on -> onToggle(entry.id, on) },
                enabled = linkUp && !entry.pending,
                modifier = Modifier.semantics { contentDescription = "${entry.label} on or off" },
                colors = SwitchDefaults.colors(
                    checkedThumbColor = AppOnPrimary,
                    checkedTrackColor = AppSuccess,
                    uncheckedThumbColor = TextMuted,
                    uncheckedTrackColor = AppSurfaceHigh,
                    uncheckedBorderColor = AppOutline,
                ),
            )
        }
    }
}

private fun headerLine(panel: SensorPanelState): String = when {
    !panel.roverConnected -> "Rover not connected: only phone sensors are shown."
    panel.capsReceivedAtMs == null -> "Rover connected. Asking the firmware which sensors are fitted…"
    else -> "Firmware ${panel.firmwareVersion ?: "?"} · protocol ${panel.protocolVersion ?: "?"} · auto-detected"
}

private fun healthLabelTone(h: SensorHealth): Pair<String, Tone> = when (h) {
    SensorHealth.ONLINE -> "Online" to Tone.OK
    SensorHealth.DISABLED -> "Off" to Tone.NEUTRAL
    SensorHealth.UNVERIFIED -> "Unverified" to Tone.WARN
    SensorHealth.STALE -> "No data" to Tone.WARN
    SensorHealth.NO_DRIVER -> "No driver" to Tone.WARN
    SensorHealth.FAULT -> "Fault" to Tone.DANGER
    SensorHealth.ABSENT -> "Not detected" to Tone.NEUTRAL
    SensorHealth.UNKNOWN -> "Unknown" to Tone.NEUTRAL
}

private fun hintFor(entry: SensorEntry): String? = when (entry.health) {
    SensorHealth.ABSENT -> "Not detected. Check wiring, then Re-scan."
    SensorHealth.NO_DRIVER -> "Found on I2C, but firmware was built without the VL53L0X library."
    SensorHealth.UNVERIFIED ->
        if (entry.enabled) "Drive briefly: it is verified when ticks follow the motors." else null
    SensorHealth.FAULT -> "Misbehaving (noise or no ticks). Check wiring, then switch off and on."
    SensorHealth.STALE -> "No fresh readings."
    else -> null
}
