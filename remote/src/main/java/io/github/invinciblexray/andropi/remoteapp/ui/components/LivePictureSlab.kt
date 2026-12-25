package io.github.invinciblexray.andropi.remoteapp.ui.components

import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.remember
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.ColorFilter
import androidx.compose.ui.graphics.ColorMatrix
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import io.github.invinciblexray.andropi.remoteapp.R
import io.github.invinciblexray.andropi.remoteapp.client.LinkPhase
import io.github.invinciblexray.andropi.remoteapp.client.VIDEO_LATE_MS
import io.github.invinciblexray.andropi.remoteapp.client.VIDEO_STALE_MS
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteRadii
import io.github.invinciblexray.andropi.remoteapp.ui.theme.RemoteThemeTokens
import java.util.Locale

/**
 * Live 4:3 rover camera slab. Never crops the incoming frame ([ContentScale.Fit]).
 * Picture age, greying, and frame id belong strictly to the bitmap currently shown on screen:
 * - > 0.5 s: shows age pill ("Picture X.X s old").
 * - > 1.0 s: greyscale + dim overlay + age pill.
 */
@Composable
fun LivePictureSlab(
    bitmap: ImageBitmap?,
    videoAgeMs: Long?,
    videoPhase: LinkPhase,
    videoEnabled: Boolean,
    droppedVideoFrames: Long,
    videoFrameId: Long = -1L,
    batteryPercent: Int? = null,
    speedMps: Double? = null,
    showTelemetryChips: Boolean = true,
    matchHeightFirst: Boolean = false,
    edgeHeight: Dp = 6.dp,
    padHorizontal: Dp = 8.dp,
    padVertical: Dp = 6.dp,
    modifier: Modifier = Modifier,
) {
    val palette = RemoteThemeTokens.palette
    val isLate = videoAgeMs != null && videoAgeMs > VIDEO_LATE_MS
    val isStale = videoAgeMs != null && videoAgeMs > VIDEO_STALE_MS

    val greyscaleFilter = remember {
        ColorFilter.colorMatrix(ColorMatrix().apply { setToSaturation(0f) })
    }

    val ageBadgeText = when {
        !videoEnabled -> "Video off"
        videoAgeMs == null && videoPhase == LinkPhase.CONNECTING -> "Connecting"
        videoAgeMs == null -> "No picture"
        isLate -> String.format(Locale.US, "Picture %.1f s old", videoAgeMs / 1000.0)
        else -> "Live"
    }
    val ageBadgeTone = when {
        !videoEnabled -> ChipTone.NEUTRAL
        videoAgeMs == null -> ChipTone.NEUTRAL
        isStale -> ChipTone.DANGER
        isLate -> ChipTone.WARN
        else -> ChipTone.OK
    }
    val showFrameId = bitmap != null && videoEnabled && videoFrameId >= 0L

    ClaySlab(
        modifier = modifier,
        cornerRadius = RemoteRadii.Slab,
        edgeHeight = edgeHeight,
    ) {
        Box(
            modifier = Modifier
                .padding(horizontal = padHorizontal, vertical = padVertical)
                .aspectRatio(
                    ratio = 4f / 3f,
                    matchHeightConstraintsFirst = matchHeightFirst,
                )
                .clip(RoundedCornerShape(RemoteRadii.Inlay))
                .background(palette.inlay),
            contentAlignment = Alignment.Center,
        ) {
            if (bitmap != null && videoEnabled) {
                Image(
                    bitmap = bitmap,
                    contentDescription = if (isLate) ageBadgeText else "Live rover camera picture",
                    contentScale = ContentScale.Fit,
                    colorFilter = if (isStale) greyscaleFilter else null,
                    modifier = Modifier.fillMaxSize(),
                )
                if (isStale) {
                    Box(
                        modifier = Modifier
                            .fillMaxSize()
                            .background(Color(0x52101217)),
                    )
                }
            } else {
                Column(
                    horizontalAlignment = Alignment.CenterHorizontally,
                    verticalArrangement = Arrangement.spacedBy(6.dp),
                    modifier = Modifier.padding(horizontal = 14.dp, vertical = 28.dp),
                ) {
                    ClayIcon(
                        resId = R.drawable.icon_camera,
                        contentDescription = null,
                        size = 40.dp,
                    )
                    Text(
                        text = when {
                            !videoEnabled -> "Camera video is off"
                            videoPhase == LinkPhase.CONNECTING -> "Waiting for video..."
                            else -> "No picture yet"
                        },
                        color = palette.ink,
                        style = MaterialTheme.typography.titleSmall,
                        textAlign = TextAlign.Center,
                        maxLines = 2,
                        overflow = TextOverflow.Ellipsis,
                    )
                }
            }

            // Four-corner overlay chips keep the center clear and avoid overlap on narrow pictures.
            Column(
                modifier = Modifier
                    .align(Alignment.TopStart)
                    .padding(6.dp),
                verticalArrangement = Arrangement.spacedBy(4.dp),
                horizontalAlignment = Alignment.Start,
            ) {
                ClayChip(
                    text = ageBadgeText,
                    tone = ageBadgeTone,
                    compact = true,
                )
                if (droppedVideoFrames > 0L) {
                    ClayChip(
                        text = "Dropped: $droppedVideoFrames",
                        tone = ChipTone.WARN,
                        compact = true,
                        tabular = true,
                    )
                }
            }

            if (showTelemetryChips && batteryPercent != null) {
                val batteryTone = when {
                    batteryPercent <= 15 -> ChipTone.DANGER
                    batteryPercent <= 30 -> ChipTone.WARN
                    else -> ChipTone.NEUTRAL
                }
                ClayChip(
                    text = "Bat $batteryPercent%",
                    tone = batteryTone,
                    compact = true,
                    tabular = true,
                    modifier = Modifier
                        .align(Alignment.TopEnd)
                        .padding(6.dp),
                )
            }

            if (showFrameId) {
                ClayChip(
                    text = "Frame #$videoFrameId",
                    tone = ChipTone.NEUTRAL,
                    compact = true,
                    tabular = true,
                    modifier = Modifier
                        .align(Alignment.BottomStart)
                        .padding(6.dp),
                )
            }
            if (showTelemetryChips && speedMps != null) {
                ClayChip(
                    text = String.format(Locale.US, "%.2f m/s", speedMps),
                    tone = ChipTone.NEUTRAL,
                    compact = true,
                    tabular = true,
                    modifier = Modifier
                        .align(Alignment.BottomEnd)
                        .padding(6.dp),
                )
            }
        }
    }
}
