package io.github.invinciblexray.andropi.remoteapp.ui.components

import androidx.annotation.DrawableRes
import androidx.compose.animation.core.animateFloatAsState
import androidx.compose.animation.core.snap
import androidx.compose.animation.core.tween
import androidx.compose.foundation.Image
import androidx.compose.foundation.layout.size
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.graphicsLayer
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.res.painterResource
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteThemeTokens

/**
 * Clay family icon that lifts and tilts slightly when touched or active.
 * Motion stops immediately when system reduced motion is enabled or video is late.
 */
@Composable
fun ClayIcon(
    @DrawableRes resId: Int,
    contentDescription: String?,
    modifier: Modifier = Modifier,
    size: Dp = 32.dp,
    lifted: Boolean = false,
) {
    val motionOff = RemoteThemeTokens.reducedMotion || RemoteThemeTokens.motionPaused
    val progress = animateFloatAsState(
        targetValue = if (lifted && !motionOff) 1f else 0f,
        animationSpec = if (motionOff) snap() else tween(durationMillis = 220),
        label = "clayIconLift",
    )

    Image(
        painter = painterResource(resId),
        contentDescription = contentDescription,
        contentScale = ContentScale.Fit,
        modifier = modifier
            .size(size)
            .graphicsLayer {
                if (motionOff) {
                    translationY = 0f
                    scaleX = 1f
                    scaleY = 1f
                    rotationZ = 0f
                } else {
                    val p = progress.value
                    translationY = -4.dp.toPx() * p
                    val scale = 1f + 0.08f * p
                    scaleX = scale
                    scaleY = scale
                    rotationZ = -3f * p
                }
            },
    )
}
