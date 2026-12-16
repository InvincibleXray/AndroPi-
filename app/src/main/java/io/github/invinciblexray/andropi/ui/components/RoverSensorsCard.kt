package io.github.invinciblexray.andropi.ui.components

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Switch
import androidx.compose.material3.SwitchDefaults
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import io.github.invinciblexray.andropi.robot.sensors.SensorEntry
import io.github.invinciblexray.andropi.robot.sensors.SensorHealth
import io.github.invinciblexray.andropi.robot.sensors.SensorPanelState
import io.github.invinciblexray.andropi.ui.theme.RadarAmber
import io.github.invinciblexray.andropi.ui.theme.RadarCyan
import io.github.invinciblexray.andropi.ui.theme.RadarGreen
import io.github.invinciblexray.andropi.ui.theme.RadarRed
import io.github.invinciblexray.andropi.ui.theme.TextMuted
import io.github.invinciblexray.andropi.ui.theme.TextPrimary

/**
 * SENSORS card: every optional rover sensor the ESP32 auto-detected (protocol 1.2 CAPS) plus the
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
    Column(
        modifier = modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(6.dp))
            .background(Color(0xFF0F172A))
            .border(1.dp, RadarCyan.copy(alpha = 0.4f), RoundedCornerShape(6.dp))
            .padding(8.dp),
        verticalArrangement = Arrangement.spacedBy(6.dp),
    ) {
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Column {
                Text(
                    "SENSORS",
                    color = RadarCyan,
                    fontSize = 11.sp,
                    fontWeight = FontWeight.Bold,
                    fontFamily = FontFamily.Monospace,
                )
                Text(
                    text = headerLine(panel),
                    color = TextMuted,
                    fontSize = 9.sp,
                    fontFamily = FontFamily.Monospace,
                )
            }
            Button(
                onClick = onRescan,
                enabled = panel.roverConnected,
                shape = RoundedCornerShape(4.dp),
                colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF1E293B)),
            ) {
                Text("Re-scan", fontSize = 10.sp, fontFamily = FontFamily.Monospace)
            }
        }

        panel.sensors.forEach { entry ->
            SensorRow(entry = entry, onToggle = onToggle, linkUp = panel.roverConnected)
        }

        if (panel.roverConnected && panel.sensors.none { it.switchable }) {
            Text(
                text = if (panel.firmwareWithoutAutoDetect) {
                    "No CAPS reply: firmware older than 1.2 (no sensor auto-detect). Flash firmware 1.2 and press Re-scan."
                } else {
                    "Waiting for the rover sensor report…"
                },
                color = RadarAmber,
                fontSize = 9.sp,
                fontFamily = FontFamily.Monospace,
            )
        }
        panel.reflexStopM?.let {
            Text(
                text = "Firmware reflex: an ON front range sensor below ${"%.2f".format(it)} m blocks forward motion.",
                color = TextMuted,
                fontSize = 8.sp,
                fontFamily = FontFamily.Monospace,
            )
        }
    }
}

@Composable
private fun SensorRow(entry: SensorEntry, onToggle: (String, Boolean) -> Unit, linkUp: Boolean) {
    val color = healthColor(entry.health)
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(4.dp))
            .background(Color(0xFF090D16))
            .padding(horizontal = 6.dp, vertical = 4.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Box(
            modifier = Modifier
                .size(8.dp)
                .clip(CircleShape)
                .background(color),
        )
        Spacer(modifier = Modifier.width(6.dp))
        Column(modifier = Modifier.weight(1f)) {
            Text(
                text = "${entry.label} • ${entry.mount}",
                color = TextPrimary,
                fontSize = 10.sp,
                fontFamily = FontFamily.Monospace,
            )
            val statusText = buildString {
                append(entry.health.name)
                if (entry.pending) append(" (switching…)")
                entry.valueText?.let { append(" • ").append(it) }
                if (!entry.switchable) append(" • always ON")
            }
            Text(text = statusText, color = color, fontSize = 9.sp, fontFamily = FontFamily.Monospace)
            hintFor(entry)?.let {
                Text(text = it, color = TextMuted, fontSize = 8.sp, fontFamily = FontFamily.Monospace)
            }
        }
        if (entry.switchable) {
            Switch(
                checked = if (entry.pending) !entry.enabled else entry.enabled,
                onCheckedChange = { on -> onToggle(entry.id, on) },
                enabled = linkUp && !entry.pending,
                colors = SwitchDefaults.colors(checkedTrackColor = RadarGreen.copy(alpha = 0.6f)),
            )
        }
    }
}

private fun headerLine(panel: SensorPanelState): String = when {
    !panel.roverConnected -> "Rover link down — only phone sensors shown"
    panel.capsReceivedAtMs == null -> "Rover connected • asking firmware for sensors…"
    else -> "Firmware ${panel.firmwareVersion ?: "?"} (protocol ${panel.protocolVersion ?: "?"}) • auto-detect"
}

private fun hintFor(entry: SensorEntry): String? = when (entry.health) {
    SensorHealth.ABSENT -> "Not detected. Check wiring, then Re-scan."
    SensorHealth.NO_DRIVER -> "Found on I2C, but firmware built without the VL53L0X library."
    SensorHealth.UNVERIFIED ->
        if (entry.enabled) "Drive the rover briefly: verified when ticks follow the motors." else null
    SensorHealth.FAULT -> "Misbehaving (noise / no ticks). Check wiring, then switch OFF -> ON."
    SensorHealth.STALE -> "No fresh readings."
    else -> null
}

private fun healthColor(h: SensorHealth): Color = when (h) {
    SensorHealth.ONLINE -> RadarGreen
    SensorHealth.DISABLED -> TextMuted
    SensorHealth.UNVERIFIED, SensorHealth.STALE, SensorHealth.NO_DRIVER -> RadarAmber
    SensorHealth.FAULT -> RadarRed
    SensorHealth.ABSENT, SensorHealth.UNKNOWN -> Color(0xFF475569)
}
