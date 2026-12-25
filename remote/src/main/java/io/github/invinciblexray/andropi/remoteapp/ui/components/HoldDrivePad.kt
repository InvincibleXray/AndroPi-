package io.github.invinciblexray.andropi.remoteapp.ui.components

import androidx.compose.animation.core.animateFloatAsState
import androidx.compose.animation.core.snap
import androidx.compose.animation.core.tween
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.defaultMinSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.draw.drawBehind
import androidx.compose.ui.geometry.CornerRadius
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.StrokeJoin
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.drawscope.rotate
import androidx.compose.ui.graphics.graphicsLayer
import androidx.compose.ui.input.pointer.PointerEventPass
import androidx.compose.ui.input.pointer.PointerEventType
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.role
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import io.github.invinciblexray.andropi.remoteapp.client.HoldReleaseReason
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteRadii
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteThemeTokens

private enum class PadArrowDirection(val rotationDegrees: Float) {
    UP(0f),
    RIGHT(90f),
    DOWN(180f),
    LEFT(-90f),
}

/** How fast the pad drives, as parts of the rover's highest manual speed: the same three steps as in AndroPi. */
enum class DriveSpeed(val label: String, val linear: Double, val angular: Double) {
    SLOW("Slow", 64.0 / 255.0, 0.35 / 0.70),
    NORMAL("Normal", 128.0 / 255.0, 0.50 / 0.70),
    FAST("Fast", 1.0, 1.0),
    ;

    fun next(): DriveSpeed = entries[(ordinal + 1) % entries.size]
}

/**
 * Hold-to-drive pad using ink on white/slate slabs (never red — red means E-STOP only).
 * Sends zero on release, cancel, second finger, leaving button bounds, or coroutine cancellation.
 */
@Composable
fun HoldDrivePad(
    canDriveNow: Boolean,
    driveHeld: Boolean,
    heldLinear: Double,
    heldAngular: Double,
    blockReason: String?,
    speed: DriveSpeed,
    onNextSpeed: () -> Unit,
    onBeginDrive: (linear: Double, angular: Double) -> Boolean,
    onReleaseDrive: (reason: HoldReleaseReason, fingerLifted: Boolean) -> Unit,
    modifier: Modifier = Modifier,
    slabEdgeHeight: Dp = 6.dp,
    slabPaddingH: Dp = 10.dp,
    slabPaddingV: Dp = 5.dp,
    chipRowHeight: Dp = 22.dp,
    rowGap: Dp = 5.dp,
    keyFaceHeight: Dp = 56.dp,
    keyEdgeHeight: Dp = 6.dp,
    keyMinWidth: Dp = 56.dp,
) {
    val palette = RemoteThemeTokens.palette
    val activeDirection = when {
        !driveHeld -> "Hold"
        heldLinear > 0.1 -> "Forward"
        heldLinear < -0.1 -> "Reverse"
        heldAngular > 0.1 -> "Left"
        heldAngular < -0.1 -> "Right"
        else -> "Zero"
    }
    val keyTotalHeight = keyFaceHeight + keyEdgeHeight

    ClaySlab(
        modifier = modifier.fillMaxWidth(),
        cornerRadius = RemoteRadii.Slab,
        edgeHeight = slabEdgeHeight,
    ) {
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .padding(horizontal = slabPaddingH, vertical = slabPaddingV),
            verticalArrangement = Arrangement.spacedBy(rowGap),
            horizontalAlignment = Alignment.CenterHorizontally,
        ) {
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .height(chipRowHeight),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(
                    text = blockReason ?: "Hold to drive, release stops",
                    color = if (blockReason != null) palette.soft else palette.mute,
                    style = MaterialTheme.typography.bodySmall.copy(
                        fontWeight = if (blockReason != null) FontWeight.Bold else FontWeight.Medium,
                    ),
                    maxLines = 1,
                    overflow = TextOverflow.Ellipsis,
                    modifier = Modifier
                        .weight(1f)
                        .padding(end = 8.dp),
                )
                ClayChip(
                    text = when {
                        driveHeld -> activeDirection
                        canDriveNow -> "Ready"
                        else -> "Locked"
                    },
                    tone = when {
                        driveHeld -> ChipTone.SELECTED
                        canDriveNow -> ChipTone.OK
                        else -> ChipTone.NEUTRAL
                    },
                    compact = true,
                )
            }

            // Top row: Forward
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                Spacer(modifier = Modifier.weight(1f))
                DrivePadKey(
                    label = "Forward",
                    arrowDirection = PadArrowDirection.UP,
                    linear = speed.linear,
                    angular = 0.0,
                    canDriveNow = canDriveNow,
                    faceHeight = keyFaceHeight,
                    edgeHeight = keyEdgeHeight,
                    minWidth = keyMinWidth,
                    onBeginDrive = onBeginDrive,
                    onReleaseDrive = onReleaseDrive,
                    modifier = Modifier.weight(1.25f),
                )
                Spacer(modifier = Modifier.weight(1f))
            }

            // Middle row: Left | neutral indicator | Right
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(8.dp),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                DrivePadKey(
                    label = "Left",
                    arrowDirection = PadArrowDirection.LEFT,
                    linear = 0.0,
                    angular = speed.angular,
                    canDriveNow = canDriveNow,
                    faceHeight = keyFaceHeight,
                    edgeHeight = keyEdgeHeight,
                    minWidth = keyMinWidth,
                    onBeginDrive = onBeginDrive,
                    onReleaseDrive = onReleaseDrive,
                    modifier = Modifier.weight(1f),
                )
                Box(
                    modifier = Modifier
                        .weight(0.82f)
                        .defaultMinSize(minHeight = keyTotalHeight)
                        .clip(RoundedCornerShape(20.dp))
                        .clickable(
                            enabled = !driveHeld,
                            role = Role.Button,
                            onClickLabel = "Change speed",
                            onClick = onNextSpeed,
                        )
                        .drawBehind {
                            drawRoundRect(
                                color = palette.inlay,
                                cornerRadius = CornerRadius(20.dp.toPx(), 20.dp.toPx()),
                            )
                        },
                    contentAlignment = Alignment.Center,
                ) {
                    Column(
                        horizontalAlignment = Alignment.CenterHorizontally,
                        modifier = Modifier.padding(horizontal = 4.dp),
                    ) {
                        Text(
                            text = speed.label,
                            color = palette.ink,
                            style = MaterialTheme.typography.titleSmall.copy(fontWeight = FontWeight.ExtraBold),
                            maxLines = 1,
                            overflow = TextOverflow.Ellipsis,
                        )
                        Text(
                            text = if (driveHeld) "Lift stops" else "Speed",
                            color = palette.mute,
                            style = MaterialTheme.typography.bodySmall,
                            textAlign = TextAlign.Center,
                            maxLines = 1,
                            overflow = TextOverflow.Ellipsis,
                        )
                    }
                }
                DrivePadKey(
                    label = "Right",
                    arrowDirection = PadArrowDirection.RIGHT,
                    linear = 0.0,
                    angular = -speed.angular,
                    canDriveNow = canDriveNow,
                    faceHeight = keyFaceHeight,
                    edgeHeight = keyEdgeHeight,
                    minWidth = keyMinWidth,
                    onBeginDrive = onBeginDrive,
                    onReleaseDrive = onReleaseDrive,
                    modifier = Modifier.weight(1f),
                )
            }

            // Bottom row: Reverse
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                Spacer(modifier = Modifier.weight(1f))
                DrivePadKey(
                    label = "Reverse",
                    arrowDirection = PadArrowDirection.DOWN,
                    linear = -speed.linear,
                    angular = 0.0,
                    canDriveNow = canDriveNow,
                    faceHeight = keyFaceHeight,
                    edgeHeight = keyEdgeHeight,
                    minWidth = keyMinWidth,
                    onBeginDrive = onBeginDrive,
                    onReleaseDrive = onReleaseDrive,
                    modifier = Modifier.weight(1.25f),
                )
                Spacer(modifier = Modifier.weight(1f))
            }
        }
    }
}

@Composable
private fun DrivePadArrow(
    direction: PadArrowDirection,
    color: Color,
    size: Dp = 22.dp,
) {
    val headPath = remember { Path() }
    Canvas(modifier = Modifier.size(size)) {
        val w = this.size.width
        val h = this.size.height
        val strokeWidth = (this.size.minDimension * 0.20f).coerceAtLeast(3.dp.toPx())
        headPath.reset()
        headPath.moveTo(w * 0.20f, h * 0.56f)
        headPath.lineTo(w * 0.50f, h * 0.24f)
        headPath.lineTo(w * 0.80f, h * 0.56f)

        rotate(degrees = direction.rotationDegrees) {
            drawLine(
                color = color,
                start = Offset(w * 0.50f, h * 0.28f),
                end = Offset(w * 0.50f, h * 0.80f),
                strokeWidth = strokeWidth,
                cap = StrokeCap.Round,
            )
            drawPath(
                path = headPath,
                color = color,
                style = Stroke(
                    width = strokeWidth,
                    cap = StrokeCap.Round,
                    join = StrokeJoin.Round,
                ),
            )
        }
    }
}

@Composable
private fun DrivePadKey(
    label: String,
    arrowDirection: PadArrowDirection,
    linear: Double,
    angular: Double,
    canDriveNow: Boolean,
    faceHeight: Dp,
    edgeHeight: Dp,
    minWidth: Dp,
    onBeginDrive: (linear: Double, angular: Double) -> Boolean,
    onReleaseDrive: (reason: HoldReleaseReason, fingerLifted: Boolean) -> Unit,
    modifier: Modifier = Modifier,
) {
    val palette = RemoteThemeTokens.palette
    val reducedMotion = RemoteThemeTokens.reducedMotion
    val currentOnBeginDrive by rememberUpdatedState(onBeginDrive)
    val currentOnReleaseDrive by rememberUpdatedState(onReleaseDrive)
    var pressed by remember { mutableStateOf(false) }

    val pressFraction = animateFloatAsState(
        targetValue = if (pressed) 1f else 0f,
        animationSpec = if (reducedMotion) snap() else tween(durationMillis = 120),
        label = "padKeyPress",
    )

    val faceColor = when {
        pressed && canDriveNow -> palette.ink
        canDriveNow -> palette.inlay
        else -> palette.inlay.copy(alpha = 0.65f)
    }
    val edgeColor = when {
        pressed && canDriveNow -> if (palette.isDark) Color(0xFFB5C4E0) else Color(0xFF2D313D)
        else -> palette.slabEdge
    }
    val textColor = when {
        pressed && canDriveNow -> palette.slab
        canDriveNow -> palette.ink
        else -> palette.mute
    }
    val sinkRange = (edgeHeight - 1.dp).coerceAtLeast(0.dp)
    val cornerRadius = 22.dp

    Box(
        modifier = modifier
            .defaultMinSize(minWidth = minWidth, minHeight = faceHeight + edgeHeight)
            .semantics {
                role = Role.Button
                contentDescription = "Hold to drive $label"
            }
            .pointerInput(linear, angular) {
                awaitEachGesture {
                    val down = awaitFirstDown(
                        requireUnconsumed = false,
                        pass = PointerEventPass.Initial,
                    )
                    if (currentEvent.changes.count { it.pressed } > 1) {
                        pressed = false
                        currentOnReleaseDrive(HoldReleaseReason.SECOND_FINGER, false)
                        do {
                            val waitEvent = awaitPointerEvent(PointerEventPass.Initial)
                        } while (waitEvent.changes.any { it.pressed })
                        currentOnReleaseDrive(HoldReleaseReason.SECOND_FINGER, true)
                        return@awaitEachGesture
                    }

                    down.consume()
                    pressed = true
                    var releasedReason: HoldReleaseReason? = null
                    var liftedAfterNonNormal = false
                    try {
                        currentOnBeginDrive(linear, angular)
                        val pointerId = down.id
                        while (true) {
                            val event = awaitPointerEvent(PointerEventPass.Initial)
                            if (event.changes.count { it.pressed } > 1) {
                                pressed = false
                                releasedReason = HoldReleaseReason.SECOND_FINGER
                                currentOnReleaseDrive(HoldReleaseReason.SECOND_FINGER, false)
                                do {
                                    val waitEvent = awaitPointerEvent(PointerEventPass.Initial)
                                } while (waitEvent.changes.any { it.pressed })
                                liftedAfterNonNormal = true
                                currentOnReleaseDrive(HoldReleaseReason.SECOND_FINGER, true)
                                break
                            }
                            val tracked = event.changes.firstOrNull { it.id == pointerId }
                            if (tracked == null || !tracked.pressed) {
                                pressed = false
                                releasedReason = HoldReleaseReason.FINGER_UP
                                currentOnReleaseDrive(HoldReleaseReason.FINGER_UP, true)
                                break
                            }
                            tracked.consume()
                            val outside = tracked.position.x < 0f ||
                                tracked.position.x > size.width.toFloat() ||
                                tracked.position.y < 0f ||
                                tracked.position.y > size.height.toFloat()
                            if (outside || event.type == PointerEventType.Exit) {
                                pressed = false
                                releasedReason = HoldReleaseReason.LEFT_SCREEN
                                currentOnReleaseDrive(HoldReleaseReason.LEFT_SCREEN, false)
                                if (event.changes.any { it.pressed }) {
                                    do {
                                        val waitEvent = awaitPointerEvent(PointerEventPass.Initial)
                                    } while (waitEvent.changes.any { it.pressed })
                                }
                                liftedAfterNonNormal = true
                                currentOnReleaseDrive(HoldReleaseReason.FINGER_UP, true)
                                break
                            }
                        }
                    } finally {
                        pressed = false
                        if (releasedReason == null) {
                            currentOnReleaseDrive(HoldReleaseReason.TOUCH_CANCELLED, false)
                        } else if (releasedReason != HoldReleaseReason.FINGER_UP && !liftedAfterNonNormal) {
                            currentOnReleaseDrive(releasedReason, false)
                        }
                    }
                }
            }
            .drawBehind {
                val p = pressFraction.value
                val radiusPx = cornerRadius.toPx()
                val edgePx = edgeHeight.toPx()
                val sinkPx = sinkRange.toPx() * p
                val faceHeightPx = (size.height - edgePx).coerceAtLeast(0f)
                val cr = CornerRadius(radiusPx, radiusPx)
                drawRoundRect(
                    color = edgeColor,
                    topLeft = Offset(0f, edgePx),
                    size = Size(size.width, faceHeightPx),
                    cornerRadius = cr,
                )
                drawRoundRect(
                    color = faceColor,
                    topLeft = Offset(0f, sinkPx),
                    size = Size(size.width, faceHeightPx),
                    cornerRadius = cr,
                )
            }
            .graphicsLayer {
                translationY = sinkRange.toPx() * pressFraction.value
            }
            .padding(horizontal = 6.dp, vertical = 4.dp)
            .padding(bottom = edgeHeight),
        contentAlignment = Alignment.Center,
    ) {
        Column(
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(1.dp),
        ) {
            DrivePadArrow(
                direction = arrowDirection,
                color = textColor,
                size = 22.dp,
            )
            Text(
                text = label,
                color = textColor,
                style = MaterialTheme.typography.labelSmall,
                maxLines = 1,
                overflow = TextOverflow.Ellipsis,
            )
        }
    }
}
