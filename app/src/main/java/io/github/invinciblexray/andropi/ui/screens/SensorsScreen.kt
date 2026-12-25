package io.github.invinciblexray.andropi.ui.screens

import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Straighten
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.compose.runtime.getValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import io.github.invinciblexray.andropi.ui.components.collectForDisplay
import io.github.invinciblexray.andropi.bridge.LinkStatus
import io.github.invinciblexray.andropi.core.MirrorLevel
import io.github.invinciblexray.andropi.ui.AndroPiViewModel
import io.github.invinciblexray.andropi.ui.components.RoverSensorsCard
import io.github.invinciblexray.andropi.ui.components.common.AppCard
import io.github.invinciblexray.andropi.ui.components.common.Banner
import io.github.invinciblexray.andropi.ui.components.common.MetricRow
import io.github.invinciblexray.andropi.ui.components.common.SecondaryButton
import io.github.invinciblexray.andropi.ui.components.common.StatusChip
import io.github.invinciblexray.andropi.ui.components.common.Tone
import io.github.invinciblexray.andropi.ui.theme.AppBackground
import io.github.invinciblexray.andropi.ui.theme.AppDanger
import io.github.invinciblexray.andropi.ui.theme.AppType
import io.github.invinciblexray.andropi.ui.theme.Dimens
import io.github.invinciblexray.andropi.ui.theme.Shapes
import io.github.invinciblexray.andropi.ui.theme.TextMuted
import io.github.invinciblexray.andropi.ui.theme.TextPrimary
import java.util.Locale

private fun f(fmt: String, v: Any?): String = if (v == null) "—" else String.format(Locale.US, fmt, v)

@Composable
fun SensorsScreen(viewModel: AndroPiViewModel) {
    val status by viewModel.status.collectForDisplay()
    val panel by viewModel.sensorPanel.collectAsStateWithLifecycle()
    val bridge = status.bridge
    val t = bridge.telemetry
    val connected = bridge.status is LinkStatus.Connected

    Row(
        modifier = Modifier
            .fillMaxSize()
            .padding(Dimens.SpaceS),
        horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
    ) {
        // Left: rover (ESP32) side
        Column(
            modifier = Modifier
                .weight(1f)
                .fillMaxHeight()
                .verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
        ) {
            RoverSensorsCard(
                panel = panel,
                onToggle = { id, on -> viewModel.setRoverSensorEnabled(id, on) },
                onRescan = { viewModel.rescanRoverSensors() },
            )

            AppCard(
                title = "ESP32 link",
                trailing = { StatusChip(bridge.status.label, if (connected) Tone.OK else Tone.DANGER) },
            ) {
                if (bridge.isSimulated) {
                    Banner("Simulated link: values are not measured.", Tone.WARN)
                }
                MetricRow("Transport", bridge.kind.name)
                bridge.deviceName?.let { MetricRow("Device", it) }
                MetricRow("Lines OK / rejected", "${bridge.linesParsed} / ${bridge.linesRejected}")
                MetricRow("Commands sent", "${bridge.commandsForwarded}")
                MetricRow("Uptime", t?.uptimeMs?.let { "${it / 1000} s" } ?: "—")
                MetricRow(
                    "Hardware E-STOP",
                    when (t?.estop) { true -> "Active"; false -> "Off"; null -> "—" },
                    valueColor = if (t?.estop == true) AppDanger else TextPrimary,
                )
            }

            AppCard(title = "Rover readings") {
                MetricRow("Front ultrasonic", f("%.2f m", t?.ultrasonicFront))
                MetricRow("Left ultrasonic", f("%.2f m", t?.ultrasonicLeft))
                MetricRow("Right ultrasonic", f("%.2f m", t?.ultrasonicRight))
                MetricRow("Chassis pitch / roll", "${f("%.1f°", t?.imuPitchDeg)} / ${f("%.1f°", t?.imuRollDeg)}")
                MetricRow("Line sensors L / C / R", "${t?.irLeft ?: "—"} / ${t?.irCenter ?: "—"} / ${t?.irRight ?: "—"}")
            }

            if (bridge.recentLines.isNotEmpty()) {
                AppCard(title = "Recent ESP32 lines") {
                    Column(
                        Modifier
                            .fillMaxWidth()
                            .clip(Shapes.Small)
                            .background(AppBackground)
                            .padding(Dimens.SpaceS),
                    ) {
                        bridge.recentLines.takeLast(8).forEach {
                            Text(it, style = AppType.NumericSmall, color = TextMuted, maxLines = 2)
                        }
                    }
                }
            }
        }

        // Right: phone + safety
        Column(
            modifier = Modifier
                .weight(1f)
                .fillMaxHeight()
                .verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
        ) {
            val mirror = status.mirror
            val (safetyLabel, safetyTone) = when {
                mirror.isEStop || mirror.level == MirrorLevel.LOCAL_ESTOP -> "E-STOP" to Tone.DANGER
                mirror.level == MirrorLevel.CAUTION -> "Caution" to Tone.WARN
                else -> "Normal" to Tone.OK
            }
            AppCard(title = "Safety check", trailing = { StatusChip(safetyLabel, safetyTone) }) {
                if (mirror.reasons.isEmpty()) {
                    Text("No active safety triggers.", style = MaterialTheme.typography.bodyMedium, color = TextMuted)
                } else {
                    mirror.reasons.forEach { Text("• $it", style = MaterialTheme.typography.bodyMedium) }
                }
            }

            val r = status.imu.reading
            AppCard(title = "Phone IMU") {
                MetricRow("Pitch", f("%.1f°", r?.pitchDeg))
                MetricRow("Roll", f("%.1f°", r?.rollDeg))
                MetricRow(
                    "Acceleration (g)",
                    if (r == null) "—" else String.format(Locale.US, "%.2f, %.2f, %.2f", r.axG, r.ayG, r.azG),
                )
                SecondaryButton(
                    "Calibrate level",
                    onClick = { viewModel.calibrateLevel() },
                    icon = Icons.Filled.Straighten,
                    modifier = Modifier.fillMaxWidth(),
                )
                Text(
                    "Put the rover on flat ground first. Saves the current tilt as zero.",
                    style = MaterialTheme.typography.bodySmall,
                    color = TextMuted,
                )
            }

            AppCard(title = "Phone") {
                MetricRow("Battery", status.battery.percent?.let { "$it%" } ?: "—")
                MetricRow("Charging", if (status.battery.charging) "Yes" else "No")
                val loc = status.location.reading
                MetricRow("GPS", loc?.let { String.format(Locale.US, "%.5f, %.5f", it.latitude, it.longitude) } ?: "Searching…")
                MetricRow("Ground speed", f("%.1f m/s", loc?.speedMps))
            }
        }
    }
}
