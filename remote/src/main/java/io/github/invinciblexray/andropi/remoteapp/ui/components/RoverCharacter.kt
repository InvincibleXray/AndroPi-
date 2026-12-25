package io.github.invinciblexray.andropi.remoteapp.ui.components

import androidx.annotation.DrawableRes
import androidx.compose.animation.core.Animatable
import androidx.compose.animation.core.FastOutSlowInEasing
import androidx.compose.animation.core.RepeatMode
import androidx.compose.animation.core.animateFloat
import androidx.compose.animation.core.infiniteRepeatable
import androidx.compose.animation.core.rememberInfiniteTransition
import androidx.compose.animation.core.tween
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.Image
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.size
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.State
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.remember
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.TransformOrigin
import androidx.compose.ui.graphics.graphicsLayer
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.res.painterResource
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import io.github.invinciblexray.andropi.remoteapp.R
import io.github.invinciblexray.andropi.remoteapp.client.EstopDelivery
import io.github.invinciblexray.andropi.remoteapp.client.LinkPhase
import io.github.invinciblexray.andropi.remoteapp.client.RemoteClientSnapshot
import io.github.invinciblexray.andropi.remoteapp.client.isStatusFresh
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteThemeTokens
import kotlin.math.abs

enum class RoverMood(
    @DrawableRes val drawableRes: Int,
    val contentDescription: String,
) {
    WAITING(R.drawable.rover_waiting, "Rover waiting"),
    DRIVING(R.drawable.rover_driving, "Rover driving"),
    TURNING(R.drawable.rover_turning, "Rover turning"),
    HELD(R.drawable.rover_held, "Rover held until finger is lifted"),
    ESTOP(R.drawable.rover_estop, "Rover stopped by E-STOP"),
    DISCONNECTED(R.drawable.rover_disconnected, "Rover disconnected"),
}

fun resolveRoverMood(snapshot: RemoteClientSnapshot, nowMs: Long): RoverMood {
    if (snapshot.linkPhase != LinkPhase.CONNECTED) return RoverMood.DISCONNECTED
    val fresh = snapshot.isStatusFresh(nowMs)
    val stopped = fresh && snapshot.latestStatus?.status?.isStopped == true
    if (snapshot.estopPending || snapshot.estopDelivery == EstopDelivery.ASKED || stopped) {
        return RoverMood.ESTOP
    }
    if (!fresh) return RoverMood.WAITING
    if (snapshot.driveHeld) {
        return if (abs(snapshot.heldAngular) > abs(snapshot.heldLinear) * 0.5 && abs(snapshot.heldAngular) > 0.05) {
            RoverMood.TURNING
        } else {
            RoverMood.DRIVING
        }
    }
    if (snapshot.mustLiftBeforeDrive) return RoverMood.HELD
    return RoverMood.WAITING
}

/**
 * Cute two-wheeled rover clay character with a phone face.
 * All decorative animation stops immediately when system reduced motion is enabled
 * or when the camera picture is late (> 500 ms).
 */
@Composable
fun RoverCharacter(
    mood: RoverMood,
    size: Dp = 112.dp,
    hopKey: Any? = null,
    modifier: Modifier = Modifier,
) {
    val palette = RemoteThemeTokens.palette
    val motionOff = RemoteThemeTokens.reducedMotion || RemoteThemeTokens.motionPaused

    val dropProgress = remember { Animatable(if (motionOff) 1f else 0f) }
    val hopProgress = remember { Animatable(0f) }

    LaunchedEffect(motionOff) {
        if (motionOff) {
            dropProgress.snapTo(1f)
            hopProgress.snapTo(0f)
        } else if (dropProgress.value < 1f) {
            dropProgress.animateTo(
                targetValue = 1f,
                animationSpec = tween(durationMillis = 800, easing = FastOutSlowInEasing),
            )
        }
    }

    LaunchedEffect(hopKey, motionOff) {
        if (hopKey != null && !motionOff) {
            hopProgress.snapTo(0f)
            hopProgress.animateTo(
                targetValue = 1f,
                animationSpec = tween(durationMillis = 550, easing = FastOutSlowInEasing),
            )
            hopProgress.snapTo(0f)
        }
    }

    val breathePhase: State<Float> = if (motionOff) {
        remember { mutableFloatStateOf(0f) }
    } else {
        val infinite = rememberInfiniteTransition(label = "roverBreathe")
        infinite.animateFloat(
            initialValue = 0f,
            targetValue = 1f,
            animationSpec = infiniteRepeatable(
                animation = tween(durationMillis = 2400, easing = FastOutSlowInEasing),
                repeatMode = RepeatMode.Reverse,
            ),
            label = "roverBreathePhase",
        )
    }

    val shadowCenterColor = if (palette.isDark) Color(0x88040814) else Color(0x595A0D10)

    Box(
        modifier = modifier.size(size),
        contentAlignment = Alignment.BottomCenter,
    ) {
        Canvas(
            modifier = Modifier
                .fillMaxWidth(0.62f)
                .height(size * 0.12f),
        ) {
            drawOval(
                brush = Brush.radialGradient(
                    colors = listOf(shadowCenterColor, Color.Transparent),
                    center = Offset(this.size.width / 2f, this.size.height / 2f),
                    radius = this.size.width / 2f,
                ),
                topLeft = Offset.Zero,
                size = Size(this.size.width, this.size.height),
            )
        }

        Image(
            painter = painterResource(mood.drawableRes),
            contentDescription = mood.contentDescription,
            contentScale = ContentScale.Fit,
            modifier = Modifier
                .fillMaxSize()
                .graphicsLayer {
                    transformOrigin = TransformOrigin(0.5f, 1f)
                    if (motionOff) {
                        translationY = 0f
                        scaleX = 1f
                        scaleY = 1f
                        alpha = 1f
                        return@graphicsLayer
                    }
                    // Drop with squash on enter.
                    val d = dropProgress.value
                    val dropY = when {
                        d < 0.55f -> -48.dp.toPx() * (1f - d / 0.55f)
                        else -> 0f
                    }
                    val (dropScaleX, dropScaleY) = when {
                        d < 0.55f -> lerp(0.94f, 1f, d / 0.55f) to lerp(1.08f, 1f, d / 0.55f)
                        d < 0.72f -> {
                            val t = (d - 0.55f) / 0.17f
                            lerp(1f, 1.08f, t) to lerp(1f, 0.90f, t)
                        }
                        else -> {
                            val t = (d - 0.72f) / 0.28f
                            lerp(1.08f, 1f, t) to lerp(0.90f, 1f, t)
                        }
                    }

                    // Hop on confirmation.
                    val h = hopProgress.value
                    val hopY = when {
                        h <= 0f -> 0f
                        h < 0.4f -> -28.dp.toPx() * (h / 0.4f)
                        h < 0.78f -> -28.dp.toPx() * (1f - (h - 0.4f) / 0.38f)
                        else -> 0f
                    }
                    val (hopScaleX, hopScaleY) = when {
                        h <= 0f -> 1f to 1f
                        h < 0.15f -> lerp(1f, 1.07f, h / 0.15f) to lerp(1f, 0.90f, h / 0.15f)
                        h < 0.45f -> lerp(1.07f, 0.95f, (h - 0.15f) / 0.30f) to lerp(0.90f, 1.06f, (h - 0.15f) / 0.30f)
                        h < 0.78f -> lerp(0.95f, 1.06f, (h - 0.45f) / 0.33f) to lerp(1.06f, 0.92f, (h - 0.45f) / 0.33f)
                        else -> lerp(1.06f, 1f, (h - 0.78f) / 0.22f) to lerp(0.92f, 1f, (h - 0.78f) / 0.22f)
                    }

                    // Slow 2.4 s breathing (~1 %).
                    val b = breathePhase.value
                    val breatheScaleX = 1f + 0.008f * b
                    val breatheScaleY = 1f - 0.012f * b

                    translationY = dropY + hopY
                    scaleX = dropScaleX * hopScaleX * breatheScaleX
                    scaleY = dropScaleY * hopScaleY * breatheScaleY
                    alpha = if (d < 0.35f) d / 0.35f else 1f
                },
        )
    }
}

private fun lerp(start: Float, stop: Float, fraction: Float): Float =
    start + (stop - start) * fraction.coerceIn(0f, 1f)
