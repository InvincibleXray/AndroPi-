package io.github.invinciblexray.andropi.remoteapp.ui.screens

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import io.github.invinciblexray.andropi.remoteapp.R
import io.github.invinciblexray.andropi.remoteapp.data.RemoteUiState
import io.github.invinciblexray.andropi.remoteapp.ui.components.ChipTone
import io.github.invinciblexray.andropi.remoteapp.ui.components.ClayChip
import io.github.invinciblexray.andropi.remoteapp.ui.components.ClayIcon
import io.github.invinciblexray.andropi.remoteapp.ui.components.ClaySlab
import io.github.invinciblexray.andropi.remoteapp.ui.components.ClaySlabButton
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteRadii
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteThemeTokens
import io.github.invinciblexray.andropi.remoteapp.ui.theme.TabularNumberStyle

@Composable
fun SettingsScreen(
    state: RemoteUiState,
    onToggleTheme: () -> Unit,
    onSetVideoEnabled: (Boolean) -> Unit,
    onOpenPairing: () -> Unit,
    onForgetPairing: () -> Unit,
    onDialogOpenChange: (Boolean) -> Unit,
    onBackToDrive: () -> Unit,
) {
    val palette = RemoteThemeTokens.palette
    val scrollState = rememberScrollState()
    var confirmingForget by remember { mutableStateOf(false) }

    DisposableEffect(Unit) {
        onDispose { onDialogOpenChange(false) }
    }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .verticalScroll(scrollState)
            .padding(horizontal = 16.dp, vertical = 8.dp),
        verticalArrangement = Arrangement.spacedBy(14.dp),
    ) {
        Row(
            modifier = Modifier.fillMaxWidth(),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.spacedBy(10.dp),
        ) {
            ClayIcon(
                resId = R.drawable.icon_settings,
                contentDescription = null,
                size = 36.dp,
            )
            Text(
                text = "Settings",
                color = palette.ink,
                style = MaterialTheme.typography.headlineMedium,
            )
        }

        // Appearance slab
        ClaySlab(
            modifier = Modifier.fillMaxWidth(),
            cornerRadius = RemoteRadii.Slab,
            edgeHeight = 10.dp,
        ) {
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .padding(18.dp),
                verticalArrangement = Arrangement.spacedBy(12.dp),
            ) {
                Text(
                    text = "Appearance",
                    color = palette.ink,
                    style = MaterialTheme.typography.titleMedium,
                )
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(10.dp),
                ) {
                    ClaySlabButton(
                        onClick = { if (state.darkMode) onToggleTheme() },
                        selected = !state.darkMode,
                        cornerRadius = RemoteRadii.Chip,
                        minHeight = 52.dp,
                        modifier = Modifier.weight(1f),
                    ) {
                        Text("Day (Peach)", style = MaterialTheme.typography.labelLarge)
                    }
                    ClaySlabButton(
                        onClick = { if (!state.darkMode) onToggleTheme() },
                        selected = state.darkMode,
                        cornerRadius = RemoteRadii.Chip,
                        minHeight = 52.dp,
                        modifier = Modifier.weight(1f),
                    ) {
                        Text("Night (Navy)", style = MaterialTheme.typography.labelLarge)
                    }
                }
            }
        }

        // Rover pairing slab (never shows the pairing code).
        ClaySlab(
            modifier = Modifier.fillMaxWidth(),
            cornerRadius = RemoteRadii.Slab,
            edgeHeight = 10.dp,
        ) {
            if (confirmingForget) {
                Column(
                    modifier = Modifier
                        .fillMaxWidth()
                        .padding(18.dp),
                    verticalArrangement = Arrangement.spacedBy(12.dp),
                ) {
                    Text(
                        text = "Forget this rover?",
                        color = palette.ink,
                        style = MaterialTheme.typography.titleLarge,
                    )
                    Text(
                        text = "This disconnects from the rover and deletes the encrypted pairing code from this device.",
                        color = palette.soft,
                        style = MaterialTheme.typography.bodyMedium,
                    )
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.spacedBy(10.dp),
                    ) {
                        ClaySlabButton(
                            onClick = {
                                confirmingForget = false
                                onDialogOpenChange(false)
                                onForgetPairing()
                            },
                            selected = true,
                            cornerRadius = RemoteRadii.Chip,
                            minHeight = 52.dp,
                            modifier = Modifier.weight(1f),
                        ) {
                            Text("Yes", style = MaterialTheme.typography.labelLarge)
                        }
                        ClaySlabButton(
                            onClick = {
                                confirmingForget = false
                                onDialogOpenChange(false)
                            },
                            cornerRadius = RemoteRadii.Chip,
                            minHeight = 52.dp,
                            modifier = Modifier.weight(1f),
                        ) {
                            Text("No", style = MaterialTheme.typography.labelLarge)
                        }
                    }
                }
            } else {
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
                    Text(
                        text = "Rover pairing",
                        color = palette.ink,
                        style = MaterialTheme.typography.titleMedium,
                    )
                    ClayChip(
                        text = if (state.hasSavedPairing) "Saved in Keystore" else "Not paired",
                        tone = if (state.hasSavedPairing) ChipTone.OK else ChipTone.WARN,
                    )
                }
                SettingsInfoRow(
                    label = "Address",
                    value = state.roverAddress.ifBlank { "Not set" },
                )
                SettingsInfoRow(
                    label = "Ports",
                    value = "Control ${state.controlPort} / Video ${state.videoPort}",
                    tabular = true,
                )
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(10.dp),
                ) {
                    ClaySlabButton(
                        onClick = onOpenPairing,
                        cornerRadius = RemoteRadii.Chip,
                        minHeight = 48.dp,
                        modifier = Modifier.weight(1f),
                    ) {
                        Text("Change pairing", style = MaterialTheme.typography.labelMedium)
                    }
                    if (state.hasSavedPairing) {
                        ClaySlabButton(
                            onClick = {
                                confirmingForget = true
                                onDialogOpenChange(true)
                            },
                            cornerRadius = RemoteRadii.Chip,
                            minHeight = 48.dp,
                            modifier = Modifier.weight(1f),
                        ) {
                            Text("Forget saved code", style = MaterialTheme.typography.labelMedium)
                        }
                    }
                }
                Text(
                    text = "Pairing code stays encrypted with Android Keystore and excluded from backups.",
                    color = palette.mute,
                    style = MaterialTheme.typography.bodySmall,
                )
            }
            }
        }

        // Video stream slab
        ClaySlab(
            modifier = Modifier.fillMaxWidth(),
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
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    ClayIcon(
                        resId = R.drawable.icon_camera,
                        contentDescription = null,
                        size = 26.dp,
                    )
                    Text(
                        text = "Video stream",
                        color = palette.ink,
                        style = MaterialTheme.typography.titleMedium,
                    )
                }
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(10.dp),
                ) {
                    ClaySlabButton(
                        onClick = { onSetVideoEnabled(true) },
                        selected = state.videoEnabled,
                        cornerRadius = RemoteRadii.Chip,
                        minHeight = 48.dp,
                        modifier = Modifier.weight(1f),
                    ) {
                        Text("Video On", style = MaterialTheme.typography.labelLarge)
                    }
                    ClaySlabButton(
                        onClick = { onSetVideoEnabled(false) },
                        selected = !state.videoEnabled,
                        cornerRadius = RemoteRadii.Chip,
                        minHeight = 48.dp,
                        modifier = Modifier.weight(1f),
                    ) {
                        Text("Video Off", style = MaterialTheme.typography.labelLarge)
                    }
                }
                SettingsInfoRow(
                    label = "Dropped invalid frames",
                    value = state.snapshot.droppedVideoFrames.toString(),
                    tabular = true,
                )
            }
        }

        // Safety & motion slab
        ClaySlab(
            modifier = Modifier.fillMaxWidth(),
            cornerRadius = RemoteRadii.Slab,
            edgeHeight = 10.dp,
        ) {
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .padding(18.dp),
                verticalArrangement = Arrangement.spacedBy(10.dp),
            ) {
                Text(
                    text = "Safety & motion",
                    color = palette.ink,
                    style = MaterialTheme.typography.titleMedium,
                )
                SettingsInfoRow("If link is lost", "Set on the rover")
                SettingsInfoRow(
                    label = "Motion",
                    value = if (state.reducedMotion) {
                        "Reduced (system)"
                    } else {
                        "Full (pauses when video is late)"
                    },
                )
                HorizontalDivider(color = palette.line, thickness = 1.dp)
                Text(
                    text = "E-STOP stays pinned at the bottom of every page.",
                    color = palette.mute,
                    style = MaterialTheme.typography.bodySmall,
                )
            }
        }

        ClaySlabButton(
            onClick = onBackToDrive,
            cornerRadius = RemoteRadii.Chip,
            minHeight = 52.dp,
            modifier = Modifier.fillMaxWidth(),
        ) {
            Text("Back to Drive", style = MaterialTheme.typography.labelLarge)
        }
    }
}

@Composable
private fun SettingsInfoRow(
    label: String,
    value: String,
    tabular: Boolean = false,
) {
    val palette = RemoteThemeTokens.palette
    Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween,
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Text(
            text = label,
            color = palette.mute,
            style = MaterialTheme.typography.bodyMedium.copy(fontWeight = FontWeight.Bold),
            modifier = Modifier.padding(end = 12.dp),
        )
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
        )
    }
}
