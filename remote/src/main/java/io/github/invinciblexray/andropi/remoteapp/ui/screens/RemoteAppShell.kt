package io.github.invinciblexray.andropi.remoteapp.ui.screens

import android.app.Activity
import android.content.Context
import android.content.ContextWrapper
import android.view.WindowManager
import androidx.compose.animation.AnimatedContent
import androidx.compose.animation.EnterTransition
import androidx.compose.animation.ExitTransition
import androidx.compose.animation.core.tween
import androidx.compose.animation.fadeIn
import androidx.compose.animation.fadeOut
import androidx.compose.animation.togetherWith
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.defaultMinSize
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.imePadding
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.statusBarsPadding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.SideEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.BlendMode
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.CompositingStrategy
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.graphicsLayer
import androidx.compose.ui.input.pointer.PointerEventPass
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.platform.LocalConfiguration
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.platform.LocalView
import androidx.compose.ui.platform.LocalWindowInfo
import androidx.compose.ui.res.painterResource
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.role
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.core.view.WindowCompat
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import androidx.lifecycle.compose.LocalLifecycleOwner
import io.github.invinciblexray.andropi.link.ControlMode
import io.github.invinciblexray.andropi.remoteapp.R
import io.github.invinciblexray.andropi.remoteapp.client.HoldReleaseReason
import io.github.invinciblexray.andropi.remoteapp.client.LinkPhase
import io.github.invinciblexray.andropi.remoteapp.client.isStatusFresh
import io.github.invinciblexray.andropi.remoteapp.data.RemoteDestination
import io.github.invinciblexray.andropi.remoteapp.data.RemoteUiState
import io.github.invinciblexray.andropi.remoteapp.data.plainLabel
import io.github.invinciblexray.andropi.remoteapp.ui.components.ClayIcon
import io.github.invinciblexray.andropi.remoteapp.ui.components.EstopButton
import io.github.invinciblexray.andropi.remoteapp.ui.components.RoverCharacter
import io.github.invinciblexray.andropi.remoteapp.ui.components.RoverMood
import io.github.invinciblexray.andropi.remoteapp.ui.components.resolveRoverMood
import io.github.invinciblexray.andropi.remoteapp.ui.layout.DRIVE_LARGE_FONT_SCALE_THRESHOLD
import io.github.invinciblexray.andropi.remoteapp.ui.layout.DriveLayoutInput
import io.github.invinciblexray.andropi.remoteapp.ui.layout.DriveOrientation
import io.github.invinciblexray.andropi.remoteapp.ui.layout.computeDriveLayout
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteRadii
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteThemeTokens
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.sin

@Composable
fun RemoteAppShell(
    state: RemoteUiState,
    onEstopDown: () -> Boolean,
    onBeginDrive: (linear: Double, angular: Double) -> Boolean,
    onReleaseDrive: (reason: HoldReleaseReason, fingerLifted: Boolean) -> Unit,
    onRequestMode: (ControlMode) -> Unit,
    onRequestClearStop: (Long) -> Unit,
    onSaveAndConnectPairing: (String, String, String, String) -> Boolean,
    onClearPairingError: () -> Unit,
    onForgetPairing: () -> Unit,
    onToggleTheme: () -> Unit,
    onSetVideoEnabled: (Boolean) -> Unit,
    onNavigate: (RemoteDestination) -> Unit,
    onDialogOpenChange: (Boolean) -> Unit,
    onAppForeground: () -> Unit,
    onAppBackground: () -> Unit,
    onWindowFocusLost: () -> Unit,
    onRotation: () -> Unit,
) {
    val palette = RemoteThemeTokens.palette
    val motionOff = RemoteThemeTokens.reducedMotion || RemoteThemeTokens.motionPaused

    val currentState by rememberUpdatedState(state)
    val currentOnReleaseDrive by rememberUpdatedState(onReleaseDrive)
    val currentOnAppForeground by rememberUpdatedState(onAppForeground)
    val currentOnAppBackground by rememberUpdatedState(onAppBackground)
    val currentOnWindowFocusLost by rememberUpdatedState(onWindowFocusLost)
    val currentOnRotation by rememberUpdatedState(onRotation)

    val view = LocalView.current
    val context = LocalContext.current
    SideEffect {
        val window = context.findActivity()?.window ?: return@SideEffect
        val controller = WindowCompat.getInsetsController(window, view)
        controller.isAppearanceLightStatusBars = !palette.isDark
        controller.isAppearanceLightNavigationBars = !palette.isDark
    }

    // Keep screen on only while the drive screen is shown and the link is up.
    val keepScreenOn = state.destination == RemoteDestination.DRIVE &&
        state.snapshot.linkPhase == LinkPhase.CONNECTED
    DisposableEffect(context, keepScreenOn) {
        val window = context.findActivity()?.window
        if (keepScreenOn) {
            window?.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        } else {
            window?.clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        }
        onDispose {
            window?.clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        }
    }

    // Lifecycle safety observer.
    val lifecycleOwner = LocalLifecycleOwner.current
    DisposableEffect(lifecycleOwner) {
        val observer = LifecycleEventObserver { _, event ->
            when (event) {
                Lifecycle.Event.ON_START, Lifecycle.Event.ON_RESUME -> currentOnAppForeground()
                Lifecycle.Event.ON_PAUSE, Lifecycle.Event.ON_STOP -> currentOnAppBackground()
                else -> Unit
            }
        }
        lifecycleOwner.lifecycle.addObserver(observer)
        onDispose { lifecycleOwner.lifecycle.removeObserver(observer) }
    }

    // Window focus loss (dialogs, split-screen switch, system sheets).
    val isWindowFocused = LocalWindowInfo.current.isWindowFocused
    LaunchedEffect(isWindowFocused) {
        if (!isWindowFocused) {
            currentOnWindowFocusLost()
        }
    }

    // Rotation safety release.
    val orientation = LocalConfiguration.current.orientation
    var lastOrientation by remember { mutableIntStateOf(orientation) }
    LaunchedEffect(orientation) {
        if (orientation != lastOrientation) {
            lastOrientation = orientation
            currentOnRotation()
        }
    }

    val backgroundBrush = Brush.verticalGradient(
        0.0f to palette.stage,
        0.62f to palette.stage,
        1.0f to palette.floor,
    )

    val snapshot = state.snapshot
    val fresh = snapshot.isStatusFresh(state.nowMs)
    val status = snapshot.latestStatus?.status
    val isFreshStopped = fresh && status?.isStopped == true
    val freshStopId = if (fresh) status?.stopId else null
    val mood = resolveRoverMood(snapshot, state.nowMs)
    val driveHeadline = resolveDriveHeadline(snapshot, fresh, mood)
    val hopCount = rememberDriveHopCount(snapshot, fresh)
    val fontScale = LocalDensity.current.fontScale
    val largeFont = fontScale > DRIVE_LARGE_FONT_SCALE_THRESHOLD

    Box(
        modifier = Modifier
            .fillMaxSize()
            .background(backgroundBrush)
            // Observe second finger anywhere on screen without consuming events so E-STOP still fires immediately.
            .pointerInput(Unit) {
                awaitPointerEventScope {
                    while (true) {
                        val event = awaitPointerEvent(PointerEventPass.Initial)
                        val pressedCount = event.changes.count { it.pressed }
                        if (pressedCount > 1 && currentState.snapshot.driveHeld) {
                            currentOnReleaseDrive(HoldReleaseReason.SECOND_FINGER, false)
                        }
                    }
                }
            },
    ) {
        BoxWithConstraints(
            modifier = Modifier
                .fillMaxSize()
                .statusBarsPadding()
                .navigationBarsPadding()
                .imePadding(),
        ) {
            val layoutPlan = computeDriveLayout(
                DriveLayoutInput(
                    viewportWidthDp = maxWidth.value,
                    viewportHeightDp = maxHeight.value,
                    fontScale = fontScale,
                    linkConnected = snapshot.linkPhase == LinkPhase.CONNECTED,
                    statusFresh = fresh,
                    isStopped = isFreshStopped,
                    estopPending = snapshot.estopPending,
                    isAutonomous = fresh && status?.mode == ControlMode.AUTONOMOUS,
                ),
            )
            val isLandscape = layoutPlan.orientation == DriveOrientation.LANDSCAPE

            val renderEstop: @Composable () -> Unit = {
                EstopButton(
                    linkPhase = snapshot.linkPhase,
                    estopDelivery = snapshot.estopDelivery,
                    isFreshStopped = isFreshStopped,
                    stopId = freshStopId,
                    estopMessage = snapshot.estopMessage,
                    onEstopDown = onEstopDown,
                    minHeight = layoutPlan.estopHeightDp.dp,
                    compact = layoutPlan.estopCompact,
                )
            }

            if (isLandscape && state.destination == RemoteDestination.DRIVE) {
                // Landscape Drive: compact merged header on top; DriveScreen places E-STOP strictly
                // below the left 4:3 picture and left of the right-thumb pad (zero overlap).
                Column(modifier = Modifier.fillMaxSize()) {
                    DriveCompactHeader(
                        mood = mood,
                        headline = driveHeadline,
                        subline = state.roverAddress.ifBlank { snapshot.linkPhase.plainLabel() },
                        hopKey = if (hopCount > 0) hopCount else null,
                        compact = true,
                        largeFont = largeFont,
                        darkMode = state.darkMode,
                        horizontalPaddingDp = layoutPlan.outerPaddingHDp,
                        onToggleTheme = onToggleTheme,
                        onOpenSettings = { onNavigate(RemoteDestination.SETTINGS) },
                    )
                    Box(
                        modifier = Modifier
                            .weight(1f)
                            .fillMaxWidth(),
                    ) {
                        DriveScreen(
                            state = state,
                            layoutPlan = layoutPlan,
                            onBeginDrive = onBeginDrive,
                            onReleaseDrive = onReleaseDrive,
                            onRequestMode = onRequestMode,
                            onRequestClearStop = onRequestClearStop,
                            onEditPairing = { onNavigate(RemoteDestination.PAIRING) },
                            estopSlot = renderEstop,
                        )
                    }
                }
            } else {
                // Portrait (all pages) and Landscape Pairing/Settings:
                // Weighted top region ensures the pinned E-STOP is always measured first
                // and stays visible above the keyboard in landscape and at font scale 1.5.
                Column(modifier = Modifier.fillMaxSize()) {
                    Column(
                        modifier = Modifier
                            .weight(1f)
                            .fillMaxWidth(),
                    ) {
                        if (state.destination == RemoteDestination.DRIVE) {
                            DriveCompactHeader(
                                mood = mood,
                                headline = driveHeadline,
                                subline = state.roverAddress.ifBlank { snapshot.linkPhase.plainLabel() },
                                hopKey = if (hopCount > 0) hopCount else null,
                                compact = false,
                                largeFont = largeFont,
                                darkMode = state.darkMode,
                                horizontalPaddingDp = layoutPlan.outerPaddingHDp,
                                onToggleTheme = onToggleTheme,
                                onOpenSettings = { onNavigate(RemoteDestination.SETTINGS) },
                            )
                        } else {
                            RemoteHeader(
                                destination = state.destination,
                                darkMode = state.darkMode,
                                hasSavedPairing = state.hasSavedPairing,
                                onBrandClick = {
                                    if (state.hasSavedPairing) onNavigate(RemoteDestination.DRIVE)
                                    else onNavigate(RemoteDestination.PAIRING)
                                },
                                onToggleTheme = onToggleTheme,
                                onNavigate = onNavigate,
                            )
                        }

                        AnimatedContent(
                            targetState = state.destination,
                            contentKey = { it },
                            transitionSpec = {
                                if (motionOff) {
                                    EnterTransition.None togetherWith ExitTransition.None
                                } else {
                                    fadeIn(tween(180)) togetherWith fadeOut(tween(140))
                                }
                            },
                            modifier = Modifier
                                .weight(1f)
                                .fillMaxWidth(),
                            label = "remoteDestination",
                        ) { targetDestination ->
                            when (targetDestination) {
                                RemoteDestination.PAIRING -> PairingScreen(
                                    savedAddress = state.roverAddress,
                                    savedControlPort = state.controlPort,
                                    savedVideoPort = state.videoPort,
                                    hasSavedPairing = state.hasSavedPairing,
                                    linkPhase = state.snapshot.linkPhase,
                                    linkDetail = state.snapshot.linkDetail,
                                    pairingError = state.pairingError,
                                    onClearError = onClearPairingError,
                                    onSaveAndConnect = onSaveAndConnectPairing,
                                    onForgetPairing = onForgetPairing,
                                    onDialogOpenChange = onDialogOpenChange,
                                    onBackToDrive = { onNavigate(RemoteDestination.DRIVE) },
                                )

                                RemoteDestination.DRIVE -> DriveScreen(
                                    state = state,
                                    layoutPlan = layoutPlan,
                                    onBeginDrive = onBeginDrive,
                                    onReleaseDrive = onReleaseDrive,
                                    onRequestMode = onRequestMode,
                                    onRequestClearStop = onRequestClearStop,
                                    onEditPairing = { onNavigate(RemoteDestination.PAIRING) },
                                )

                                RemoteDestination.SETTINGS -> SettingsScreen(
                                    state = state,
                                    onToggleTheme = onToggleTheme,
                                    onSetVideoEnabled = onSetVideoEnabled,
                                    onOpenPairing = { onNavigate(RemoteDestination.PAIRING) },
                                    onForgetPairing = onForgetPairing,
                                    onDialogOpenChange = onDialogOpenChange,
                                    onBackToDrive = { onNavigate(RemoteDestination.DRIVE) },
                                )
                            }
                        }
                    }

                    if (isLandscape) {
                        // Exact same bottom-left coordinates and size as Landscape Drive E-STOP.
                        Row(
                            modifier = Modifier
                                .fillMaxWidth()
                                .padding(
                                    start = layoutPlan.outerPaddingHDp.dp,
                                    end = layoutPlan.outerPaddingHDp.dp,
                                    top = layoutPlan.estopTopGapDp.dp,
                                    bottom = layoutPlan.estopBottomGapDp.dp,
                                ),
                        ) {
                            Box(modifier = Modifier.width(layoutPlan.estopWidthDp.dp)) {
                                renderEstop()
                            }
                        }
                    } else {
                        Box(
                            modifier = Modifier
                                .fillMaxWidth()
                                .padding(
                                    start = layoutPlan.outerPaddingHDp.dp,
                                    end = layoutPlan.outerPaddingHDp.dp,
                                    top = layoutPlan.estopTopGapDp.dp,
                                    bottom = layoutPlan.estopBottomGapDp.dp,
                                ),
                        ) {
                            renderEstop()
                        }
                    }
                }
            }
        }
    }
}

@Composable
private fun DriveCompactHeader(
    mood: RoverMood,
    headline: String,
    subline: String,
    hopKey: Any?,
    compact: Boolean,
    largeFont: Boolean,
    darkMode: Boolean,
    horizontalPaddingDp: Float,
    onToggleTheme: () -> Unit,
    onOpenSettings: () -> Unit,
) {
    val palette = RemoteThemeTokens.palette
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .padding(
                horizontal = horizontalPaddingDp.dp,
                vertical = if (compact) 2.dp else 4.dp,
            ),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        RoverCharacter(
            mood = mood,
            size = if (compact) 36.dp else 42.dp,
            hopKey = hopKey,
        )
        if (compact) {
            Row(
                modifier = Modifier.weight(1f),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                Text(
                    text = headline,
                    color = palette.ink,
                    style = MaterialTheme.typography.titleMedium.copy(fontWeight = FontWeight.ExtraBold),
                    maxLines = if (largeFont) 2 else 1,
                    overflow = TextOverflow.Ellipsis,
                )
                if (subline.isNotBlank() && !largeFont) {
                    Text(
                        text = subline,
                        color = palette.soft,
                        style = MaterialTheme.typography.bodySmall.copy(fontWeight = FontWeight.Bold),
                        maxLines = 1,
                        overflow = TextOverflow.Ellipsis,
                        modifier = Modifier.weight(1f, fill = false),
                    )
                }
            }
        } else {
            Column(
                modifier = Modifier.weight(1f),
                verticalArrangement = Arrangement.Center,
            ) {
                Text(
                    text = headline,
                    color = palette.ink,
                    style = MaterialTheme.typography.titleMedium.copy(fontWeight = FontWeight.ExtraBold),
                    maxLines = if (largeFont) 2 else 1,
                    overflow = TextOverflow.Ellipsis,
                )
                if (subline.isNotBlank()) {
                    Text(
                        text = subline,
                        color = palette.soft,
                        style = MaterialTheme.typography.bodySmall.copy(fontWeight = FontWeight.Bold),
                        maxLines = 1,
                        overflow = TextOverflow.Ellipsis,
                    )
                }
            }
        }

        ThemeToggleButton(darkMode = darkMode, onToggleTheme = onToggleTheme)

        Box(
            modifier = Modifier
                .size(48.dp)
                .clip(CircleShape)
                .background(palette.headerButtonBg)
                .semantics {
                    role = Role.Button
                    contentDescription = "Open settings"
                }
                .clickable(onClick = onOpenSettings),
            contentAlignment = Alignment.Center,
        ) {
            ClayIcon(
                resId = R.drawable.icon_settings,
                contentDescription = null,
                size = 28.dp,
            )
        }
    }
}

@Composable
private fun RemoteHeader(
    destination: RemoteDestination,
    darkMode: Boolean,
    hasSavedPairing: Boolean,
    onBrandClick: () -> Unit,
    onToggleTheme: () -> Unit,
    onNavigate: (RemoteDestination) -> Unit,
) {
    val palette = RemoteThemeTokens.palette
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .padding(horizontal = 14.dp, vertical = 8.dp),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        Row(
            modifier = Modifier
                .weight(1f)
                .defaultMinSize(minHeight = 48.dp)
                .clip(RoundedCornerShape(RemoteRadii.Pill))
                .clickable(onClick = onBrandClick)
                .padding(horizontal = 6.dp, vertical = 4.dp),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Image(
                painter = painterResource(R.drawable.rover_waiting),
                contentDescription = null,
                contentScale = ContentScale.Fit,
                modifier = Modifier.size(36.dp),
            )
            Text(
                text = "AndroPi Remote",
                color = palette.ink,
                style = MaterialTheme.typography.titleLarge.copy(fontWeight = FontWeight.ExtraBold),
                maxLines = 1,
                overflow = TextOverflow.Ellipsis,
            )
        }

        ThemeToggleButton(darkMode = darkMode, onToggleTheme = onToggleTheme)

        if (hasSavedPairing || destination == RemoteDestination.SETTINGS) {
            Box(
                modifier = Modifier
                    .defaultMinSize(minWidth = 48.dp, minHeight = 48.dp)
                    .clip(RoundedCornerShape(RemoteRadii.Pill))
                    .background(palette.headerButtonBg)
                    .semantics { role = Role.Button }
                    .clickable { onNavigate(RemoteDestination.DRIVE) }
                    .padding(horizontal = 14.dp),
                contentAlignment = Alignment.Center,
            ) {
                Text(
                    text = "Drive",
                    color = palette.ink,
                    style = MaterialTheme.typography.labelMedium,
                )
            }
        }
    }
}

@Composable
private fun ThemeToggleButton(
    darkMode: Boolean,
    onToggleTheme: () -> Unit,
) {
    val palette = RemoteThemeTokens.palette
    Box(
        modifier = Modifier
            .size(48.dp)
            .clip(CircleShape)
            .background(palette.headerButtonBg)
            .semantics {
                role = Role.Button
                contentDescription = if (darkMode) "Switch to day peach theme" else "Switch to night navy theme"
            }
            .clickable(onClick = onToggleTheme),
        contentAlignment = Alignment.Center,
    ) {
        ThemeGlyph(isDark = darkMode, color = palette.ink)
    }
}

@Composable
private fun ThemeGlyph(
    isDark: Boolean,
    color: Color,
) {
    Canvas(
        modifier = Modifier
            .size(22.dp)
            .graphicsLayer { compositingStrategy = CompositingStrategy.Offscreen },
    ) {
        val center = Offset(size.width / 2f, size.height / 2f)
        if (isDark) {
            // Sun icon indicating tap returns to Day theme.
            val radius = size.minDimension * 0.22f
            drawCircle(color = color, radius = radius, center = center)
            val inner = size.minDimension * 0.34f
            val outer = size.minDimension * 0.46f
            for (i in 0 until 8) {
                val angle = i * (PI / 4.0)
                val dx = cos(angle).toFloat()
                val dy = sin(angle).toFloat()
                drawLine(
                    color = color,
                    start = Offset(center.x + dx * inner, center.y + dy * inner),
                    end = Offset(center.x + dx * outer, center.y + dy * outer),
                    strokeWidth = 2.dp.toPx(),
                    cap = StrokeCap.Round,
                )
            }
        } else {
            // Crescent moon icon indicating tap switches to Night theme.
            val moonRadius = size.minDimension * 0.38f
            drawCircle(color = color, radius = moonRadius, center = center)
            drawCircle(
                color = Color.Transparent,
                radius = moonRadius * 0.85f,
                center = Offset(center.x + moonRadius * 0.42f, center.y - moonRadius * 0.30f),
                blendMode = BlendMode.Clear,
            )
        }
    }
}

internal tailrec fun Context.findActivity(): Activity? = when (this) {
    is Activity -> this
    is ContextWrapper -> baseContext.findActivity()
    else -> null
}
