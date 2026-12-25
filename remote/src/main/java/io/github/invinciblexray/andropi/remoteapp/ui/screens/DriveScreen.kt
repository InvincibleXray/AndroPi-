package io.github.invinciblexray.andropi.remoteapp.ui.screens

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.defaultMinSize
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import io.github.invinciblexray.andropi.link.ControlMode
import io.github.invinciblexray.andropi.remoteapp.R
import io.github.invinciblexray.andropi.remoteapp.client.HoldReleaseReason
import io.github.invinciblexray.andropi.remoteapp.client.LinkPhase
import io.github.invinciblexray.andropi.remoteapp.client.RemoteClientSnapshot
import io.github.invinciblexray.andropi.remoteapp.client.canDriveNow
import io.github.invinciblexray.andropi.remoteapp.client.driveBlockReason
import io.github.invinciblexray.andropi.remoteapp.client.isStatusFresh
import io.github.invinciblexray.andropi.remoteapp.client.statusAgeMs
import io.github.invinciblexray.andropi.remoteapp.data.RemoteUiState
import io.github.invinciblexray.andropi.remoteapp.ui.components.ChipTone
import io.github.invinciblexray.andropi.remoteapp.ui.components.ClayChip
import io.github.invinciblexray.andropi.remoteapp.ui.components.ClayIcon
import io.github.invinciblexray.andropi.remoteapp.ui.components.ClaySlab
import io.github.invinciblexray.andropi.remoteapp.ui.components.ClaySlabButton
import io.github.invinciblexray.andropi.remoteapp.ui.components.DriveSpeed
import io.github.invinciblexray.andropi.remoteapp.ui.components.HoldDrivePad
import io.github.invinciblexray.andropi.remoteapp.ui.components.LivePictureSlab
import io.github.invinciblexray.andropi.remoteapp.ui.components.RoverMood
import io.github.invinciblexray.andropi.remoteapp.ui.components.StatusWordsSlab
import io.github.invinciblexray.andropi.remoteapp.ui.layout.DRIVE_LARGE_FONT_SCALE_THRESHOLD
import io.github.invinciblexray.andropi.remoteapp.ui.layout.DriveLayoutPlan
import io.github.invinciblexray.andropi.remoteapp.ui.layout.DriveOrientation
import io.github.invinciblexray.andropi.remoteapp.ui.layout.PadSlotContent
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteRadii
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteThemeTokens
import io.github.invinciblexray.andropi.remoteapp.ui.theme.TabularNumberStyle
import java.util.Locale
import kotlinx.coroutines.delay

internal fun resolveDriveHeadline(
    snapshot: RemoteClientSnapshot,
    fresh: Boolean,
    mood: RoverMood,
): String {
    val status = snapshot.latestStatus?.status
    return when {
        snapshot.linkPhase == LinkPhase.REFUSED -> "Link refused"
        snapshot.linkPhase == LinkPhase.CONNECTING -> "Connecting to rover"
        snapshot.linkPhase != LinkPhase.CONNECTED -> "No link"
        !fresh -> "No fresh status"
        snapshot.estopPending && status?.isStopped != true -> "Stop asked"
        status?.isStopped == true && status.stopId >= 1L -> "Stopped - #${status.stopId}"
        status?.isStopped == true -> "Stopped"
        mood == RoverMood.TURNING -> "Turning"
        mood == RoverMood.DRIVING -> "Driving"
        snapshot.mustLiftBeforeDrive -> "Lift finger to drive again"
        status?.mode == ControlMode.AUTONOMOUS -> "Autonomous mode"
        else -> "Ready in Manual"
    }
}

@Composable
internal fun rememberDriveHopCount(
    snapshot: RemoteClientSnapshot,
    fresh: Boolean,
): Int {
    val status = snapshot.latestStatus?.status
    var hopCount by remember { mutableIntStateOf(0) }
    var prevPendingMode by remember { mutableStateOf(snapshot.pendingMode) }
    var prevPendingClear by remember { mutableStateOf(snapshot.pendingClear) }
    LaunchedEffect(snapshot.pendingMode, snapshot.pendingClear, status?.mode, status?.isStopped, fresh) {
        if (prevPendingMode != null && snapshot.pendingMode == null && fresh && status?.mode == prevPendingMode?.mode) {
            hopCount++
        }
        if (prevPendingClear != null && snapshot.pendingClear == null && fresh && status?.isStopped == false) {
            hopCount++
        }
        prevPendingMode = snapshot.pendingMode
        prevPendingClear = snapshot.pendingClear
    }
    return hopCount
}

@Composable
fun DriveScreen(
    state: RemoteUiState,
    layoutPlan: DriveLayoutPlan,
    onBeginDrive: (linear: Double, angular: Double) -> Boolean,
    onReleaseDrive: (reason: HoldReleaseReason, fingerLifted: Boolean) -> Unit,
    onRequestMode: (ControlMode) -> Unit,
    onRequestClearStop: (Long) -> Unit,
    onEditPairing: () -> Unit,
    estopSlot: (@Composable () -> Unit)? = null,
) {
    val snapshot = state.snapshot
    val nowMs = state.nowMs
    val fresh = snapshot.isStatusFresh(nowMs)
    val status = snapshot.latestStatus?.status
    val videoAgeMs = state.shownVideoAgeMs(nowMs)
    val canDriveNow = snapshot.canDriveNow(nowMs)
    val blockReason = snapshot.driveBlockReason(nowMs)
    val largeFont = LocalDensity.current.fontScale > DRIVE_LARGE_FONT_SCALE_THRESHOLD
    val freshBattery = if (fresh) status?.battery else null
    val freshSpeed = if (fresh) status?.speed else null
    val scrollState = rememberScrollState()

    if (layoutPlan.orientation == DriveOrientation.LANDSCAPE) {
        Row(
            modifier = Modifier
                .fillMaxSize()
                .padding(horizontal = layoutPlan.outerPaddingHDp.dp),
            horizontalArrangement = Arrangement.spacedBy(layoutPlan.columnGapDp.dp),
        ) {
            // Left column: 4:3 picture weighted above the unweighted E-STOP slot (zero overlap).
            Column(
                modifier = Modifier
                    .width(layoutPlan.leftColumnWidthDp.dp)
                    .fillMaxHeight(),
            ) {
                Box(
                    modifier = Modifier
                        .weight(1f)
                        .fillMaxWidth()
                        .padding(top = layoutPlan.bodyPaddingVDp.dp),
                    contentAlignment = Alignment.Center,
                ) {
                    LivePictureSlab(
                        bitmap = state.videoBitmap,
                        videoAgeMs = videoAgeMs,
                        videoFrameId = state.videoFrameId,
                        videoPhase = snapshot.videoPhase,
                        videoEnabled = state.videoEnabled,
                        droppedVideoFrames = snapshot.droppedVideoFrames,
                        batteryPercent = freshBattery,
                        speedMps = freshSpeed,
                        showTelemetryChips = true,
                        matchHeightFirst = true,
                        edgeHeight = layoutPlan.pictureEdgeHeightDp.dp,
                        padHorizontal = (layoutPlan.pictureChromeHDp / 2f).dp,
                        padVertical = ((layoutPlan.pictureChromeVDp - layoutPlan.pictureEdgeHeightDp) / 2f).dp,
                    )
                }
                if (estopSlot != null) {
                    Box(
                        modifier = Modifier
                            .fillMaxWidth()
                            .padding(
                                top = layoutPlan.estopTopGapDp.dp,
                                bottom = layoutPlan.estopBottomGapDp.dp,
                            ),
                    ) {
                        estopSlot()
                    }
                }
            }

            // Right column: mode switch + pad slot under the right thumb; full status below the fold.
            // Scrolling is disabled while a pad button is held so a drag never steals the hold.
            Column(
                modifier = Modifier
                    .weight(1f)
                    .fillMaxHeight()
                    .verticalScroll(state = scrollState, enabled = !snapshot.driveHeld)
                    .padding(vertical = layoutPlan.bodyPaddingVDp.dp),
            ) {
                SlimModeSwitch(
                    snapshot = snapshot,
                    fresh = fresh,
                    largeFont = largeFont,
                    buttonMinHeightDp = layoutPlan.modeButtonMinHeightDp,
                    buttonEdgeHeightDp = layoutPlan.modeButtonEdgeHeightDp,
                    onRequestMode = onRequestMode,
                )
                Spacer(modifier = Modifier.height(layoutPlan.sectionGapDp.dp))
                PadSlot(
                    state = state,
                    layoutPlan = layoutPlan,
                    fresh = fresh,
                    canDriveNow = canDriveNow,
                    blockReason = blockReason,
                    onBeginDrive = onBeginDrive,
                    onReleaseDrive = onReleaseDrive,
                    onRequestClearStop = onRequestClearStop,
                    onEditPairing = onEditPairing,
                )
                Spacer(modifier = Modifier.height(12.dp))
                StatusWordsSlab(snapshot = snapshot, nowMs = nowMs)
                LinkLossFooter()
            }
        }
    } else {
        Column(
            modifier = Modifier
                .fillMaxSize()
                .verticalScroll(state = scrollState, enabled = !snapshot.driveHeld)
                .padding(
                    horizontal = layoutPlan.outerPaddingHDp.dp,
                    vertical = layoutPlan.bodyPaddingVDp.dp,
                ),
            horizontalAlignment = Alignment.CenterHorizontally,
        ) {
            LivePictureSlab(
                bitmap = state.videoBitmap,
                videoAgeMs = videoAgeMs,
                videoFrameId = state.videoFrameId,
                videoPhase = snapshot.videoPhase,
                videoEnabled = state.videoEnabled,
                droppedVideoFrames = snapshot.droppedVideoFrames,
                batteryPercent = freshBattery,
                speedMps = freshSpeed,
                showTelemetryChips = true,
                matchHeightFirst = false,
                edgeHeight = layoutPlan.pictureEdgeHeightDp.dp,
                padHorizontal = (layoutPlan.pictureChromeHDp / 2f).dp,
                padVertical = ((layoutPlan.pictureChromeVDp - layoutPlan.pictureEdgeHeightDp) / 2f).dp,
                modifier = Modifier.width(layoutPlan.pictureSlabWidthDp.dp),
            )
            Spacer(modifier = Modifier.height(layoutPlan.sectionGapDp.dp))
            SlimModeSwitch(
                snapshot = snapshot,
                fresh = fresh,
                largeFont = largeFont,
                buttonMinHeightDp = layoutPlan.modeButtonMinHeightDp,
                buttonEdgeHeightDp = layoutPlan.modeButtonEdgeHeightDp,
                onRequestMode = onRequestMode,
            )
            Spacer(modifier = Modifier.height(layoutPlan.sectionGapDp.dp))
            PadSlot(
                state = state,
                layoutPlan = layoutPlan,
                fresh = fresh,
                canDriveNow = canDriveNow,
                blockReason = blockReason,
                onBeginDrive = onBeginDrive,
                onReleaseDrive = onReleaseDrive,
                onRequestClearStop = onRequestClearStop,
                onEditPairing = onEditPairing,
            )
            Spacer(modifier = Modifier.height(12.dp))
            StatusWordsSlab(snapshot = snapshot, nowMs = nowMs)
            LinkLossFooter()
        }
    }
}

@Composable
private fun SlimModeSwitch(
    snapshot: RemoteClientSnapshot,
    fresh: Boolean,
    largeFont: Boolean,
    buttonMinHeightDp: Float,
    buttonEdgeHeightDp: Float,
    onRequestMode: (ControlMode) -> Unit,
) {
    val palette = RemoteThemeTokens.palette
    val status = snapshot.latestStatus?.status
    val reportedMode = if (fresh) status?.mode else null
    val controlsEnabled = snapshot.linkPhase == LinkPhase.CONNECTED && snapshot.canDrive && fresh
    val labelStyle = if (largeFont) {
        MaterialTheme.typography.labelMedium
    } else {
        MaterialTheme.typography.labelLarge
    }

    Column(
        modifier = Modifier.fillMaxWidth(),
        verticalArrangement = Arrangement.spacedBy(4.dp),
    ) {
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            ClaySlabButton(
                onClick = { onRequestMode(ControlMode.MANUAL) },
                enabled = controlsEnabled,
                selected = reportedMode == ControlMode.MANUAL,
                cornerRadius = RemoteRadii.Chip,
                edgeHeight = buttonEdgeHeightDp.dp,
                minHeight = buttonMinHeightDp.dp,
                modifier = Modifier.weight(1f),
            ) {
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                    modifier = Modifier.padding(horizontal = 8.dp),
                ) {
                    ClayIcon(
                        resId = R.drawable.icon_manual,
                        contentDescription = null,
                        size = 22.dp,
                        lifted = reportedMode == ControlMode.MANUAL,
                    )
                    Text(
                        text = "Manual",
                        style = labelStyle,
                        maxLines = if (largeFont) 2 else 1,
                        overflow = TextOverflow.Ellipsis,
                    )
                }
            }
            ClaySlabButton(
                onClick = { onRequestMode(ControlMode.AUTONOMOUS) },
                enabled = controlsEnabled,
                selected = reportedMode == ControlMode.AUTONOMOUS,
                cornerRadius = RemoteRadii.Chip,
                edgeHeight = buttonEdgeHeightDp.dp,
                minHeight = buttonMinHeightDp.dp,
                modifier = Modifier.weight(1f),
            ) {
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                    modifier = Modifier.padding(horizontal = 8.dp),
                ) {
                    ClayIcon(
                        resId = R.drawable.icon_autonomous,
                        contentDescription = null,
                        size = 22.dp,
                        lifted = reportedMode == ControlMode.AUTONOMOUS,
                    )
                    Text(
                        text = "Autonomous",
                        style = labelStyle,
                        maxLines = if (largeFont) 2 else 1,
                        overflow = TextOverflow.Ellipsis,
                    )
                }
            }
        }
        snapshot.pendingMode?.let { pending ->
            val targetName = if (pending.mode == ControlMode.MANUAL) "Manual" else "Autonomous"
            Text(
                text = if (pending.timedOut) {
                    "Asked: $targetName - no reply from rover yet"
                } else {
                    "Asked: $targetName - waiting for rover status"
                },
                color = palette.soft,
                style = MaterialTheme.typography.bodySmall.copy(fontWeight = FontWeight.Bold),
                maxLines = 2,
                overflow = TextOverflow.Ellipsis,
                modifier = Modifier.padding(horizontal = 4.dp),
            )
        }
    }
}

@Composable
private fun PadSlot(
    state: RemoteUiState,
    layoutPlan: DriveLayoutPlan,
    fresh: Boolean,
    canDriveNow: Boolean,
    blockReason: String?,
    onBeginDrive: (linear: Double, angular: Double) -> Boolean,
    onReleaseDrive: (reason: HoldReleaseReason, fingerLifted: Boolean) -> Unit,
    onRequestClearStop: (Long) -> Unit,
    onEditPairing: () -> Unit,
) {
    val snapshot = state.snapshot
    // Starts slow every time the app is opened; kept over a stop and a turn of the phone.
    var speed by rememberSaveable { mutableStateOf(DriveSpeed.SLOW) }
    when (layoutPlan.padSlot) {
        PadSlotContent.DRIVE_PAD -> {
            // The second tap of a double tap on Start must not land on Reverse.
            val padArmed = rememberArmedAfter(PAD_ARM_MS)
            HoldDrivePad(
                canDriveNow = canDriveNow && padArmed,
                driveHeld = snapshot.driveHeld,
                heldLinear = snapshot.heldLinear,
                heldAngular = snapshot.heldAngular,
                blockReason = blockReason,
                speed = speed,
                onNextSpeed = { speed = speed.next() },
                onBeginDrive = { linear, angular -> padArmed && onBeginDrive(linear, angular) },
                onReleaseDrive = onReleaseDrive,
                slabEdgeHeight = layoutPlan.padSlabEdgeHeightDp.dp,
                slabPaddingH = layoutPlan.padPaddingHDp.dp,
                slabPaddingV = layoutPlan.padPaddingVDp.dp,
                chipRowHeight = layoutPlan.padChipRowHeightDp.dp,
                rowGap = layoutPlan.padRowGapDp.dp,
                keyFaceHeight = layoutPlan.padKeyFaceHeightDp.dp,
                keyEdgeHeight = layoutPlan.padKeyEdgeHeightDp.dp,
                keyMinWidth = layoutPlan.padKeyMinWidthDp.dp,
            )
        }

        PadSlotContent.CLEAR_STOP -> ClearStopPadSlab(
            snapshot = snapshot,
            fresh = fresh,
            layoutPlan = layoutPlan,
            onRequestClearStop = onRequestClearStop,
        )

        PadSlotContent.STATE_WORDS -> StateWordsPadSlab(
            snapshot = snapshot,
            nowMs = state.nowMs,
            roverAddress = state.roverAddress,
            fresh = fresh,
            layoutPlan = layoutPlan,
            onEditPairing = onEditPairing,
        )
    }
}

/**
 * Deliberate Start/Clear slab shown in the pad slot when stopped or awaiting E-STOP confirm.
 * The non-clickable message zone strictly covers where the Forward button stood so a finger
 * still holding Forward cannot press Start.
 */
@Composable
private fun ClearStopPadSlab(
    snapshot: RemoteClientSnapshot,
    fresh: Boolean,
    layoutPlan: DriveLayoutPlan,
    onRequestClearStop: (Long) -> Unit,
) {
    val palette = RemoteThemeTokens.palette
    val status = snapshot.latestStatus?.status
    val controlsEnabled = snapshot.linkPhase == LinkPhase.CONNECTED && snapshot.canDrive && fresh
    val stopId = status?.stopId ?: 0L
    // Start stands where Reverse was: a tap meant for Reverse must not clear a stop that has only just come up.
    val armed = rememberArmedAfter(START_ARM_MS, stopId, snapshot.estopPending)
    val canClearStop = armed &&
        controlsEnabled &&
        status?.isStopped == true &&
        stopId >= 1L &&
        !snapshot.estopPending

    val topChipText = when {
        snapshot.linkPhase != LinkPhase.CONNECTED -> "No link"
        snapshot.estopPending && status?.isStopped != true -> "Stop asked"
        fresh && status?.isStopped == true && stopId >= 1L -> "Stopped - #$stopId"
        fresh && status?.isStopped == true -> "Stopped"
        else -> "No fresh status"
    }
    val topChipTone = when {
        snapshot.linkPhase != LinkPhase.CONNECTED -> ChipTone.NEUTRAL
        snapshot.estopPending || status?.isStopped == true -> ChipTone.DANGER
        else -> ChipTone.WARN
    }

    val pendingClear = snapshot.pendingClear
    val startNote = when {
        pendingClear != null -> {
            if (pendingClear.timedOut) {
                "Still stopped. Rover says: ${status?.text?.takeIf { fresh && it.isNotBlank() } ?: "nothing yet"}"
            } else {
                "Asked: Start (#${pendingClear.stopId}) - waiting for rover status"
            }
        }
        snapshot.linkPhase != LinkPhase.CONNECTED ->
            "NOT SENT: no link. Rover cannot confirm or clear stop without a link."
        !fresh -> "Start unlocks once fresh rover status arrives."
        !snapshot.canDrive -> "Watcher only - this remote cannot clear stops or drive."
        snapshot.estopPending -> "Wait for rover to confirm E-STOP before clearing."
        status?.isStopped == true && stopId >= 1L ->
            "One deliberate press clears stop #$stopId. Rover waits for a new command."
        else -> "No active stop to clear."
    }

    val topZoneMinHeightDp = (layoutPlan.clearButtonTopDp - layoutPlan.padPaddingVDp - layoutPlan.padRowGapDp)
        .coerceAtLeast(layoutPlan.forwardButtonBottomDp - layoutPlan.padPaddingVDp)

    ClaySlab(
        modifier = Modifier.fillMaxWidth(),
        cornerRadius = RemoteRadii.Slab,
        edgeHeight = layoutPlan.padSlabEdgeHeightDp.dp,
    ) {
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .defaultMinSize(minHeight = (layoutPlan.padSlotHeightDp - layoutPlan.padSlabEdgeHeightDp).dp)
                .padding(
                    horizontal = layoutPlan.padPaddingHDp.dp,
                    vertical = layoutPlan.padPaddingVDp.dp,
                ),
            verticalArrangement = Arrangement.SpaceBetween,
        ) {
            // Non-clickable zone occupying the upper portion where Forward sat.
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .defaultMinSize(minHeight = topZoneMinHeightDp.dp),
                verticalArrangement = Arrangement.spacedBy(8.dp, Alignment.CenterVertically),
                horizontalAlignment = Alignment.CenterHorizontally,
            ) {
                ClayChip(text = topChipText, tone = topChipTone)
                Text(
                    text = startNote,
                    color = palette.soft,
                    style = MaterialTheme.typography.bodyMedium.copy(fontWeight = FontWeight.Bold),
                    textAlign = TextAlign.Center,
                    modifier = Modifier.padding(horizontal = 6.dp),
                )
            }

            Spacer(modifier = Modifier.height(layoutPlan.padRowGapDp.dp))

            // Start button sits strictly below the Forward button zone (never red).
            ClaySlabButton(
                onClick = { if (canClearStop) onRequestClearStop(stopId) },
                enabled = canClearStop,
                selected = canClearStop,
                cornerRadius = RemoteRadii.Chip,
                edgeHeight = layoutPlan.padKeyEdgeHeightDp.dp,
                minHeight = layoutPlan.padKeyFaceHeightDp.dp,
                modifier = Modifier.fillMaxWidth(),
            ) {
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(10.dp),
                    modifier = Modifier.padding(horizontal = 12.dp),
                ) {
                    ClayIcon(
                        resId = R.drawable.icon_start,
                        contentDescription = null,
                        size = 24.dp,
                        lifted = canClearStop,
                    )
                    Text(
                        text = if (fresh && status?.isStopped == true && stopId >= 1L) {
                            "Start (clear stop #$stopId)"
                        } else {
                            "Start"
                        },
                        style = MaterialTheme.typography.titleMedium.copy(fontWeight = FontWeight.ExtraBold),
                        maxLines = 2,
                        overflow = TextOverflow.Ellipsis,
                    )
                }
            }
        }
    }
}

@Composable
private fun StateWordsPadSlab(
    snapshot: RemoteClientSnapshot,
    nowMs: Long,
    roverAddress: String,
    fresh: Boolean,
    layoutPlan: DriveLayoutPlan,
    onEditPairing: () -> Unit,
) {
    val palette = RemoteThemeTokens.palette
    val status = snapshot.latestStatus?.status
    val ageMs = snapshot.statusAgeMs(nowMs)

    ClaySlab(
        modifier = Modifier.fillMaxWidth(),
        cornerRadius = RemoteRadii.Slab,
        edgeHeight = layoutPlan.padSlabEdgeHeightDp.dp,
    ) {
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .defaultMinSize(minHeight = (layoutPlan.padSlotHeightDp - layoutPlan.padSlabEdgeHeightDp).dp)
                .padding(horizontal = 14.dp, vertical = 12.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp, Alignment.CenterVertically),
            horizontalAlignment = Alignment.CenterHorizontally,
        ) {
            when {
                snapshot.linkPhase != LinkPhase.CONNECTED -> {
                    ClayIcon(
                        resId = R.drawable.icon_connection,
                        contentDescription = null,
                        size = 34.dp,
                    )
                    val title = when (snapshot.linkPhase) {
                        LinkPhase.REFUSED -> "Link refused"
                        LinkPhase.CONNECTING -> "Connecting to rover"
                        else -> "No link"
                    }
                    Text(
                        text = title,
                        color = palette.ink,
                        style = MaterialTheme.typography.titleLarge,
                        textAlign = TextAlign.Center,
                    )
                    val detail = snapshot.linkDetail.ifBlank { roverAddress.ifBlank { "Check rover address and pairing." } }
                    Text(
                        text = detail,
                        color = palette.soft,
                        style = MaterialTheme.typography.bodyMedium,
                        textAlign = TextAlign.Center,
                    )
                    if (snapshot.linkPhase == LinkPhase.REFUSED || snapshot.linkPhase == LinkPhase.DISCONNECTED) {
                        ClaySlabButton(
                            onClick = onEditPairing,
                            cornerRadius = RemoteRadii.Chip,
                            minHeight = 48.dp,
                            edgeHeight = 5.dp,
                        ) {
                            Text(
                                text = "Edit pairing",
                                style = MaterialTheme.typography.labelLarge,
                                modifier = Modifier.padding(horizontal = 16.dp),
                            )
                        }
                    }
                }

                !fresh -> {
                    ClayIcon(
                        resId = R.drawable.icon_connection,
                        contentDescription = null,
                        size = 34.dp,
                    )
                    val staleText = if (ageMs != null) {
                        String.format(Locale.US, "No fresh status (%.1f s old)", ageMs / 1000.0)
                    } else {
                        "No fresh status"
                    }
                    ClayChip(text = staleText, tone = ChipTone.WARN)
                    Text(
                        text = if (status?.isStopped == true && status.stopId >= 1L) {
                            "Last known: Stopped - #${status.stopId}. Drive controls wait for fresh status."
                        } else if (status?.isStopped == true) {
                            "Last known: Stopped. Drive controls wait for fresh status."
                        } else {
                            "Drive controls wait for fresh rover status."
                        },
                        color = palette.soft,
                        style = MaterialTheme.typography.bodyMedium,
                        textAlign = TextAlign.Center,
                    )
                }

                else -> {
                    // Autonomous mode
                    ClayIcon(
                        resId = R.drawable.icon_autonomous,
                        contentDescription = null,
                        size = 34.dp,
                    )
                    Text(
                        text = "Autonomous mode",
                        color = palette.ink,
                        style = MaterialTheme.typography.titleLarge,
                        textAlign = TextAlign.Center,
                    )
                    Row(
                        horizontalArrangement = Arrangement.spacedBy(8.dp),
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        ClayChip(
                            text = if (status?.hasGoal == true) "Has goal" else "No goal",
                            tone = if (status?.hasGoal == true) ChipTone.OK else ChipTone.NEUTRAL,
                            compact = true,
                        )
                        if (status != null) {
                            ClayChip(
                                text = String.format(Locale.US, "%.2f m/s", status.speed),
                                tone = ChipTone.NEUTRAL,
                                compact = true,
                                tabular = true,
                            )
                        }
                    }
                    status?.text?.takeIf { it.isNotBlank() }?.let { roverText ->
                        Text(
                            text = roverText,
                            color = palette.soft,
                            style = MaterialTheme.typography.bodyMedium.copy(fontWeight = FontWeight.Bold),
                            textAlign = TextAlign.Center,
                            maxLines = 3,
                            overflow = TextOverflow.Ellipsis,
                        )
                    }
                    if (status?.battery != null) {
                        Text(
                            text = "Battery: ${status.battery}%",
                            color = palette.mute,
                            style = TabularNumberStyle.copy(
                                fontSize = MaterialTheme.typography.bodySmall.fontSize,
                                lineHeight = MaterialTheme.typography.bodySmall.lineHeight,
                            ),
                        )
                    }
                    Text(
                        text = "Switch to Manual to hold and drive.",
                        color = palette.mute,
                        style = MaterialTheme.typography.bodySmall,
                        textAlign = TextAlign.Center,
                    )
                }
            }
        }
    }
}

@Composable
private fun LinkLossFooter() {
    val palette = RemoteThemeTokens.palette
    Text(
        text = "If link is lost: set on the rover",
        color = palette.soft,
        style = MaterialTheme.typography.bodySmall.copy(fontWeight = FontWeight.Bold),
        textAlign = TextAlign.Center,
        modifier = Modifier
            .fillMaxWidth()
            .padding(vertical = 8.dp),
    )
}

private const val START_ARM_MS = 1_000L
private const val PAD_ARM_MS = 600L

/** False for [delayMs] after this control came up or one of [keys] changed, then true. */
@Composable
private fun rememberArmedAfter(delayMs: Long, vararg keys: Any?): Boolean {
    var armed by remember(*keys) { mutableStateOf(false) }
    LaunchedEffect(*keys) {
        delay(delayMs)
        armed = true
    }
    return armed
}
