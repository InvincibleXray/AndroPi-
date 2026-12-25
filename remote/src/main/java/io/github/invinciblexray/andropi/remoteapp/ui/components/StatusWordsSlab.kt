package io.github.invinciblexray.andropi.remoteapp.ui.components

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import io.github.invinciblexray.andropi.link.ControlMode
import io.github.invinciblexray.andropi.remoteapp.R
import io.github.invinciblexray.andropi.remoteapp.client.LinkPhase
import io.github.invinciblexray.andropi.remoteapp.client.RemoteClientSnapshot
import io.github.invinciblexray.andropi.remoteapp.client.isStatusFresh
import io.github.invinciblexray.andropi.remoteapp.client.statusAgeMs
import io.github.invinciblexray.andropi.remoteapp.data.plainLabel
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteRadii
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteThemeTokens
import io.github.invinciblexray.andropi.remoteapp.ui.theme.TabularNumberStyle
import java.util.Locale

/**
 * Plain-English rover status slab showing only values reported by the rover.
 * When status is older than 1 s, shows "No fresh status" and greys status values out.
 */
@Composable
fun StatusWordsSlab(
    snapshot: RemoteClientSnapshot,
    nowMs: Long,
    modifier: Modifier = Modifier,
) {
    val palette = RemoteThemeTokens.palette
    val fresh = snapshot.isStatusFresh(nowMs)
    val ageMs = snapshot.statusAgeMs(nowMs)
    val status = snapshot.latestStatus?.status

    val linkTone = when (snapshot.linkPhase) {
        LinkPhase.CONNECTED -> if (fresh) ChipTone.OK else ChipTone.WARN
        LinkPhase.CONNECTING -> ChipTone.WARN
        LinkPhase.REFUSED -> ChipTone.DANGER
        LinkPhase.DISCONNECTED -> ChipTone.NEUTRAL
    }
    val roleLabel = when {
        snapshot.linkPhase != LinkPhase.CONNECTED -> "Unknown"
        snapshot.canDrive -> "Driver"
        else -> "Watcher only"
    }
    val modeLabel = when (status?.mode) {
        ControlMode.MANUAL -> "Manual"
        ControlMode.AUTONOMOUS -> "Autonomous"
        null -> "Unknown"
    }
    val stopLabel = when {
        status == null -> "Unknown"
        status.isStopped && status.stopId >= 1L -> "Stopped - #${status.stopId}"
        status.isStopped -> "Stopped"
        else -> "Clear"
    }
    val speedLabel = if (status != null) {
        String.format(Locale.US, "%.2f m/s", status.speed)
    } else {
        "Unknown"
    }
    val batteryLabel = when {
        status == null -> "Unknown"
        status.battery != null -> "${status.battery}%"
        else -> "Not reported"
    }
    val goalLabel = when (status?.hasGoal) {
        true -> "Yes"
        false -> "No"
        null -> "Unknown"
    }
    val roverReason = status?.text?.takeIf { it.isNotBlank() } ?: "None"

    ClaySlab(
        modifier = modifier.fillMaxWidth(),
        cornerRadius = RemoteRadii.Slab,
        edgeHeight = 10.dp,
    ) {
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .padding(18.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    ClayIcon(
                        resId = R.drawable.icon_connection,
                        contentDescription = null,
                        size = 26.dp,
                    )
                    Text(
                        text = "Rover status",
                        color = palette.ink,
                        style = MaterialTheme.typography.titleMedium,
                    )
                }
                ClayChip(text = snapshot.linkPhase.plainLabel(), tone = linkTone)
            }

            if (!fresh) {
                val ageText = if (ageMs != null) {
                    String.format(Locale.US, "No fresh status (%.1f s old)", ageMs / 1000.0)
                } else {
                    "No fresh status"
                }
                ClayChip(text = ageText, tone = ChipTone.WARN)
            }

            if (snapshot.linkDetail.isNotBlank() && snapshot.linkPhase != LinkPhase.CONNECTED) {
                Text(
                    text = snapshot.linkDetail,
                    color = palette.soft,
                    style = MaterialTheme.typography.bodyMedium,
                )
            }

            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .alpha(if (fresh) 1f else 0.62f),
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                StatusRow("Role", roleLabel)
                StatusRow(
                    label = "Mode",
                    value = modeLabel,
                    pendingNote = snapshot.pendingMode?.let { pending ->
                        val name = if (pending.mode == ControlMode.MANUAL) "Manual" else "Autonomous"
                        if (pending.timedOut) "Asked: $name (no reply)" else "Asked: $name"
                    },
                )
                StatusRow("Stop state", stopLabel)
                StatusRow("Speed", speedLabel, tabular = true)
                StatusRow("Battery", batteryLabel, tabular = true)
                StatusRow("Has goal", goalLabel)
                StatusRow("Rover says", roverReason)
            }

            HorizontalDivider(color = palette.line, thickness = 1.dp)

            StatusRow("If link is lost", "Set on the rover")
        }
    }
}

@Composable
private fun StatusRow(
    label: String,
    value: String,
    pendingNote: String? = null,
    tabular: Boolean = false,
) {
    val palette = RemoteThemeTokens.palette
    Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween,
        verticalAlignment = Alignment.Top,
    ) {
        Text(
            text = label,
            color = palette.mute,
            style = MaterialTheme.typography.bodyMedium.copy(fontWeight = FontWeight.Bold),
            modifier = Modifier.padding(end = 12.dp),
        )
        Column(
            horizontalAlignment = Alignment.End,
            modifier = Modifier.weight(1f),
        ) {
            Text(
                text = value,
                color = palette.ink,
                style = if (tabular) {
                    TabularNumberStyle.copy(
                        fontSize = MaterialTheme.typography.bodyMedium.fontSize,
                        lineHeight = MaterialTheme.typography.bodyMedium.lineHeight,
                    )
                } else {
                    MaterialTheme.typography.bodyMedium.copy(fontWeight = FontWeight.Bold)
                },
                textAlign = TextAlign.End,
            )
            if (pendingNote != null) {
                Text(
                    text = pendingNote,
                    color = palette.soft,
                    style = MaterialTheme.typography.bodySmall.copy(fontWeight = FontWeight.Bold),
                    textAlign = TextAlign.End,
                )
            }
        }
    }
}
