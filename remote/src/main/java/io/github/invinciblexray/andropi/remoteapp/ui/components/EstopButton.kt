package io.github.invinciblexray.andropi.remoteapp.ui.components

import androidx.compose.animation.core.animateFloatAsState
import androidx.compose.animation.core.snap
import androidx.compose.animation.core.tween
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.defaultMinSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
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
import androidx.compose.ui.draw.drawBehind
import androidx.compose.ui.geometry.CornerRadius
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.graphicsLayer
import androidx.compose.ui.input.pointer.PointerEventPass
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.onClick
import androidx.compose.ui.semantics.role
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import io.github.invinciblexray.andropi.remoteapp.client.EstopDelivery
import io.github.invinciblexray.andropi.remoteapp.client.LinkPhase
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteRadii
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteThemeTokens

/**
 * Always-on emergency stop slab pinned in the exact same bottom slot on every screen.
 *
 * Touch down fires [onEstopDown] synchronously on the UI thread via [PointerEventPass.Initial]
 * before any visual state change or animation runs.
 */
@Composable
fun EstopButton(
    linkPhase: LinkPhase,
    estopDelivery: EstopDelivery,
    isFreshStopped: Boolean,
    stopId: Long?,
    estopMessage: String?,
    onEstopDown: () -> Boolean,
    modifier: Modifier = Modifier,
    minHeight: Dp = 92.dp,
    compact: Boolean = false,
) {
    val palette = RemoteThemeTokens.palette
    val reducedMotion = RemoteThemeTokens.reducedMotion
    val currentOnEstopDown by rememberUpdatedState(onEstopDown)
    var pressed by remember { mutableStateOf(false) }

    val pressFraction = animateFloatAsState(
        targetValue = if (pressed) 1f else 0f,
        animationSpec = if (reducedMotion) snap() else tween(durationMillis = 120),
        label = "estopPress",
    )

    val subLabel = when {
        estopDelivery == EstopDelivery.NOT_SENT_NO_LINK -> "NOT SENT: no link"
        estopDelivery == EstopDelivery.ASKED -> estopMessage?.takeIf { it.isNotBlank() } ?: "Asked - sending stop..."
        isFreshStopped -> {
            if (stopId != null && stopId >= 1L) "Rover stopped - #$stopId" else "Rover stopped"
        }
        linkPhase == LinkPhase.CONNECTED -> "Touch to stop immediately"
        else -> "No link - tap shows NOT SENT"
    }

    val edgeHeight = if (compact) 6.dp else 10.dp
    val sinkRange = if (compact) 5.dp else 8.dp
    val cornerRadius = if (compact) RemoteRadii.PadButton else RemoteRadii.BigButton
    val redFace = palette.red
    val redEdge = palette.redEdge
    val shadowColor = palette.shadow

    Box(
        modifier = modifier
            .fillMaxWidth()
            .defaultMinSize(minHeight = minHeight)
            .semantics {
                role = Role.Button
                contentDescription = "Emergency stop. $subLabel"
                onClick(label = "Send emergency stop") {
                    currentOnEstopDown()
                    true
                }
            }
            .pointerInput(Unit) {
                awaitEachGesture {
                    val down = awaitFirstDown(
                        requireUnconsumed = false,
                        pass = PointerEventPass.Initial,
                    )
                    // Fire E-STOP synchronously BEFORE any state write or animation.
                    currentOnEstopDown()
                    down.consume()
                    pressed = true
                    try {
                        val pointerId = down.id
                        while (true) {
                            val event = awaitPointerEvent(PointerEventPass.Initial)
                            val tracked = event.changes.firstOrNull { it.id == pointerId }
                            if (tracked == null || !tracked.pressed) {
                                break
                            }
                            tracked.consume()
                        }
                    } finally {
                        pressed = false
                    }
                }
            }
            .drawBehind {
                val p = pressFraction.value
                val radiusPx = cornerRadius.toPx()
                val edgePx = edgeHeight.toPx()
                val sinkPx = sinkRange.toPx() * p
                val faceHeight = (size.height - edgePx).coerceAtLeast(0f)
                val cr = CornerRadius(radiusPx, radiusPx)
                val shadowAlpha = 0.75f * (1f - 0.55f * p)

                drawRoundRect(
                    color = shadowColor.copy(alpha = shadowColor.alpha * shadowAlpha),
                    topLeft = Offset(0f, edgePx + 5.dp.toPx() * (1f - p)),
                    size = Size(size.width, faceHeight),
                    cornerRadius = cr,
                )
                drawRoundRect(
                    color = redEdge,
                    topLeft = Offset(0f, edgePx),
                    size = Size(size.width, faceHeight),
                    cornerRadius = cr,
                )
                drawRoundRect(
                    color = redFace,
                    topLeft = Offset(0f, sinkPx),
                    size = Size(size.width, faceHeight),
                    cornerRadius = cr,
                )
            }
            .graphicsLayer {
                translationY = sinkRange.toPx() * pressFraction.value
            }
            .padding(
                start = if (compact) 14.dp else 20.dp,
                end = if (compact) 14.dp else 20.dp,
                top = if (compact) 6.dp else 10.dp,
                bottom = (if (compact) 6.dp else 10.dp) + edgeHeight,
            ),
        contentAlignment = Alignment.Center,
    ) {
        Column(
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(if (compact) 1.dp else 2.dp),
        ) {
            Text(
                text = "E-STOP",
                color = Color.White,
                style = MaterialTheme.typography.headlineMedium.copy(
                    fontSize = if (compact) 24.sp else 28.sp,
                    lineHeight = if (compact) 26.sp else 30.sp,
                    fontWeight = FontWeight.ExtraBold,
                ),
                textAlign = TextAlign.Center,
            )
            Text(
                text = subLabel,
                color = Color.White,
                style = (if (compact) MaterialTheme.typography.labelSmall else MaterialTheme.typography.labelMedium).copy(
                    fontWeight = FontWeight.Bold,
                ),
                textAlign = TextAlign.Center,
                maxLines = 3,
            )
        }
    }
}
