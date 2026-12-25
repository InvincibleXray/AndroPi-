package io.github.invinciblexray.andropi.remoteapp

import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.activity.viewModels
import androidx.compose.runtime.getValue
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import io.github.invinciblexray.andropi.remoteapp.data.RemoteViewModel
import io.github.invinciblexray.andropi.remoteapp.ui.screens.RemoteAppShell
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteTheme

class MainActivity : ComponentActivity() {
    private val viewModel: RemoteViewModel by viewModels()

    override fun onCreate(savedInstanceState: Bundle?) {
        enableEdgeToEdge()
        super.onCreate(savedInstanceState)

        setContent {
            val state by viewModel.uiState.collectAsStateWithLifecycle()
            RemoteTheme(
                darkTheme = state.darkMode,
                reducedMotion = state.reducedMotion,
                motionPaused = state.motionPaused,
            ) {
                RemoteAppShell(
                    state = state,
                    onEstopDown = viewModel::onEstopPressedFromUi,
                    onBeginDrive = viewModel::beginDrive,
                    onReleaseDrive = viewModel::releaseDrive,
                    onRequestMode = viewModel::requestMode,
                    onRequestClearStop = viewModel::requestClearStop,
                    onSaveAndConnectPairing = viewModel::saveAndConnectPairing,
                    onClearPairingError = viewModel::clearPairingError,
                    onForgetPairing = viewModel::forgetPairing,
                    onToggleTheme = viewModel::toggleTheme,
                    onSetVideoEnabled = viewModel::setVideoEnabled,
                    onNavigate = viewModel::navigate,
                    onDialogOpenChange = viewModel::setDialogOpen,
                    onAppForeground = viewModel::onAppForeground,
                    onAppBackground = viewModel::onAppBackground,
                    onWindowFocusLost = viewModel::onWindowFocusLost,
                    onRotation = viewModel::onRotation,
                )
            }
        }
    }

    override fun onPause() {
        // Belt-and-suspenders release in addition to LifecycleEventObserver.
        viewModel.onAppBackground()
        super.onPause()
    }
}
