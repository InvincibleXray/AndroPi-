package io.github.invinciblexray.andropi.remote

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import io.github.invinciblexray.andropi.core.NodeSettings
import io.github.invinciblexray.andropi.link.LinkLossPolicy
import io.github.invinciblexray.andropi.ui.AndroPiViewModel
import io.github.invinciblexray.andropi.ui.components.common.AppCard
import io.github.invinciblexray.andropi.ui.components.common.Banner
import io.github.invinciblexray.andropi.ui.components.common.MetricRow
import io.github.invinciblexray.andropi.ui.components.common.PrimaryButton
import io.github.invinciblexray.andropi.ui.components.common.SecondaryButton
import io.github.invinciblexray.andropi.ui.components.common.SegmentedControl
import io.github.invinciblexray.andropi.ui.components.common.SwitchRow
import io.github.invinciblexray.andropi.ui.components.common.Tone
import io.github.invinciblexray.andropi.ui.theme.AppType
import io.github.invinciblexray.andropi.ui.theme.Dimens
import io.github.invinciblexray.andropi.ui.theme.TextMuted
import java.net.Inet4Address
import java.net.NetworkInterface

@Composable
fun RemoteSection(
    viewModel: AndroPiViewModel,
    settings: NodeSettings,
    nodeRunning: Boolean,
) {
    val hasKey by viewModel.remoteHasKey.collectAsStateWithLifecycle()
    val serverRunning by viewModel.remoteServerRunning.collectAsStateWithLifecycle()
    var revealedCode by remember { mutableStateOf<String?>(null) }
    val addresses = remember(serverRunning, settings.remoteControlEnabled) { localIpv4Addresses() }

    DisposableEffect(Unit) {
        viewModel.refreshRemoteStatus()
        onDispose { revealedCode = null }
    }

    when {
        !settings.remoteControlEnabled -> Banner(
            title = "Remote control is off",
            text = "No remote port is open. The rover behaves as standalone.",
            tone = Tone.NEUTRAL,
        )
        serverRunning -> Banner(
            title = "Listening for remote",
            text = "Control port ${RemoteServer.DEFAULT_CONTROL_PORT}, video port ${RemoteServer.DEFAULT_VIDEO_PORT}.",
            tone = Tone.OK,
        )
        !nodeRunning -> Banner(
            title = "Press Start to listen",
            text = "Remote control starts together with the rover service.",
            tone = Tone.INFO,
        )
        else -> Banner(
            title = "Pairing key needed",
            text = "Create a pairing code below before a remote can connect.",
            tone = Tone.WARN,
        )
    }

    AppCard(title = "Remote control") {
        SwitchRow(
            title = "Remote control",
            description = "Let a paired phone on the same Wi-Fi view the rover and send requests through the safety gate.",
            checked = settings.remoteControlEnabled,
            onCheckedChange = { enabled ->
                if (!enabled) revealedCode = null
                viewModel.setRemoteControlEnabled(enabled)
            },
        )
    }

    AppCard(title = "Address") {
        if (addresses.isEmpty()) {
            MetricRow("Rover address", "No local IPv4 address")
        } else {
            addresses.forEach { ip ->
                MetricRow("Control / video", "$ip:${RemoteServer.DEFAULT_CONTROL_PORT} / ${RemoteServer.DEFAULT_VIDEO_PORT}")
            }
        }
        Text(
            "Connect the remote phone to the same Wi-Fi or hotspot as this phone.",
            style = MaterialTheme.typography.bodySmall,
            color = TextMuted,
        )
    }

    AppCard(title = "Pairing code") {
        if (revealedCode != null) {
            Text(revealedCode!!, style = AppType.Numeric)
            Text(
                "Enter this code on the remote phone. It is stored encrypted and never logged.",
                style = MaterialTheme.typography.bodySmall,
                color = TextMuted,
            )
        } else {
            Text(
                if (hasKey) "Code is hidden. Tap Show code when pairing another phone." else "No pairing code created yet.",
                style = MaterialTheme.typography.bodySmall,
                color = TextMuted,
            )
        }
        Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceM)) {
            if (revealedCode != null) {
                SecondaryButton(
                    text = "Hide code",
                    onClick = { revealedCode = null },
                    modifier = Modifier.weight(1f),
                )
            } else {
                SecondaryButton(
                    text = "Show code",
                    enabled = hasKey,
                    onClick = { viewModel.loadRemotePairingCode { revealedCode = it } },
                    modifier = Modifier.weight(1f),
                )
            }
            PrimaryButton(
                text = "New code",
                onClick = { viewModel.regenerateRemotePairingCode { revealedCode = it } },
                modifier = Modifier.weight(1f),
            )
        }
        Text(
            "Creating a new code disconnects all paired remotes immediately.",
            style = MaterialTheme.typography.bodySmall,
            color = TextMuted,
        )
    }

    AppCard(title = "If the connection is lost") {
        SegmentedControl(
            options = listOf(
                LinkLossPolicy.STOP to "Stop",
                LinkLossPolicy.GO_ON_ALONE to "Go on alone",
            ),
            selected = settings.remoteLinkLossPolicy,
            onSelect = { viewModel.setRemoteLinkLossPolicy(it) },
        )
        Text(
            when (settings.remoteLinkLossPolicy) {
                LinkLossPolicy.STOP -> "Default. Emergency stop if the remote stays silent for 1 s."
                LinkLossPolicy.GO_ON_ALONE -> "Hands over after 3 s if the camera sees, the place is known, and no stop is active; otherwise emergency stop after 10 s."
            },
            style = MaterialTheme.typography.bodySmall,
            color = TextMuted,
        )
    }
}

private fun localIpv4Addresses(): List<String> = runCatching {
    val result = mutableListOf<String>()
    val interfaces = NetworkInterface.getNetworkInterfaces() ?: return emptyList()
    while (interfaces.hasMoreElements()) {
        val ni = interfaces.nextElement()
        if (!ni.isUp || ni.isLoopback) continue
        val addrs = ni.inetAddresses
        while (addrs.hasMoreElements()) {
            val addr = addrs.nextElement()
            if (addr is Inet4Address && !addr.isLoopbackAddress) {
                addr.hostAddress?.let(result::add)
            }
        }
    }
    result.sorted()
}.getOrDefault(emptyList())
