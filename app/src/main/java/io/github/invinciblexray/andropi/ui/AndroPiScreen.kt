package io.github.invinciblexray.andropi.ui

import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.WindowInsets
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawing
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Gamepad
import androidx.compose.material.icons.filled.PhotoCamera
import androidx.compose.material.icons.filled.Sensors
import androidx.compose.material.icons.filled.Settings
import androidx.compose.material.icons.filled.Terminal
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.NavigationRail
import androidx.compose.material3.NavigationRailItem
import androidx.compose.material3.NavigationRailItemDefaults
import androidx.compose.material3.Scaffold
import androidx.compose.material3.SnackbarHost
import androidx.compose.material3.SnackbarHostState
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.vector.ImageVector
import io.github.invinciblexray.andropi.ui.components.collectForDisplay
import io.github.invinciblexray.andropi.ui.components.common.DangerButton
import io.github.invinciblexray.andropi.ui.components.common.SecondaryButton
import io.github.invinciblexray.andropi.ui.screens.CameraScreen
import io.github.invinciblexray.andropi.ui.screens.DriveScreen
import io.github.invinciblexray.andropi.ui.screens.LogsScreen
import io.github.invinciblexray.andropi.ui.screens.SensorsScreen
import io.github.invinciblexray.andropi.ui.screens.SettingsScreen
import io.github.invinciblexray.andropi.ui.screens.StatusStrip
import io.github.invinciblexray.andropi.ui.screens.safetyStatus
import io.github.invinciblexray.andropi.ui.theme.AppBackground
import io.github.invinciblexray.andropi.ui.theme.AppOnPrimary
import io.github.invinciblexray.andropi.ui.theme.AppPrimary
import io.github.invinciblexray.andropi.ui.theme.AppSurface
import io.github.invinciblexray.andropi.ui.theme.TextMuted
import io.github.invinciblexray.andropi.ui.theme.TextPrimary

private fun AndroPiTab.icon(): ImageVector = when (this) {
    AndroPiTab.ROVER_BRAIN -> Icons.Filled.Gamepad
    AndroPiTab.DIAGNOSTICS -> Icons.Filled.PhotoCamera
    AndroPiTab.TELEMETRY -> Icons.Filled.Sensors
    AndroPiTab.LOGS -> Icons.Filled.Terminal
    AndroPiTab.SETTINGS -> Icons.Filled.Settings
}

/**
 * App shell (landscape): navigation rail on the left, one status strip on top with the
 * always-visible E-STOP, and the selected screen below.
 */
@Composable
fun AndroPiScreen(viewModel: AndroPiViewModel) {
    val navState by viewModel.navigationState.collectAsStateWithLifecycle()
    val status by viewModel.status.collectForDisplay { shown, new ->
        shown.running != new.running || safetyStatus(shown, viewModel.navigationState.value) != safetyStatus(new, viewModel.navigationState.value)
    }
    val recorder by viewModel.recorder.collectAsStateWithLifecycle()
    val activeTab by viewModel.tab.collectAsStateWithLifecycle()
    val message by viewModel.message.collectAsStateWithLifecycle()
    var showResetDialog by rememberSaveable { mutableStateOf(false) }
    val snackbarHostState = remember { SnackbarHostState() }

    LaunchedEffect(message) {
        message?.let {
            snackbarHostState.showSnackbar(it)
            viewModel.consumeMessage()
        }
    }

    Scaffold(
        snackbarHost = { SnackbarHost(hostState = snackbarHostState) },
        containerColor = AppBackground,
        contentWindowInsets = WindowInsets.safeDrawing,
    ) { padding ->
        Row(
            modifier = Modifier
                .fillMaxSize()
                .padding(padding),
        ) {
            NavigationRail(
                modifier = Modifier.fillMaxHeight(),
                containerColor = AppSurface,
                windowInsets = WindowInsets(0),
            ) {
                AndroPiTab.entries.forEach { tab ->
                    NavigationRailItem(
                        selected = tab == activeTab,
                        onClick = { viewModel.selectTab(tab) },
                        icon = { Icon(tab.icon(), contentDescription = null) },
                        label = { Text(tab.label, style = MaterialTheme.typography.labelMedium) },
                        alwaysShowLabel = true,
                        colors = NavigationRailItemDefaults.colors(
                            selectedIconColor = AppOnPrimary,
                            selectedTextColor = TextPrimary,
                            indicatorColor = AppPrimary,
                            unselectedIconColor = TextMuted,
                            unselectedTextColor = TextMuted,
                        ),
                    )
                }
            }

            Column(Modifier.weight(1f)) {
                StatusStrip(
                    recording = recorder.recording,
                    status = status,
                    nav = navState,
                    onStart = { viewModel.startNode() },
                    onStop = { viewModel.stopNode() },
                    onEStop = { viewModel.triggerEmergencyStop() },
                    onClearEStop = { viewModel.clearEmergencyStop() },
                )
                Box(Modifier.weight(1f)) {
                    when (activeTab) {
                        AndroPiTab.ROVER_BRAIN -> DriveScreen(viewModel, onResetRequest = { showResetDialog = true })
                        AndroPiTab.DIAGNOSTICS -> CameraScreen(viewModel)
                        AndroPiTab.TELEMETRY -> SensorsScreen(viewModel)
                        AndroPiTab.LOGS -> LogsScreen(viewModel)
                        AndroPiTab.SETTINGS -> SettingsScreen(viewModel)
                    }
                }
            }
        }
    }

    if (showResetDialog) {
        AlertDialog(
            onDismissRequest = { showResetDialog = false },
            title = { Text("Reset map and position?") },
            text = {
                Text(
                    "The rover's position goes back to 0, 0 facing 0°, and all map cells and saved views are cleared. This cannot be undone.",
                    style = MaterialTheme.typography.bodyMedium,
                )
            },
            confirmButton = {
                DangerButton("Reset", onClick = {
                    viewModel.resetLocalizationAndMap()
                    showResetDialog = false
                })
            },
            dismissButton = {
                SecondaryButton("Cancel", onClick = { showResetDialog = false })
            },
            containerColor = AppSurface,
        )
    }
}
