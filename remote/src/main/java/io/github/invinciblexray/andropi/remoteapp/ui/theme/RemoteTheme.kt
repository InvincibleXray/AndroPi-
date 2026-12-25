package io.github.invinciblexray.andropi.remoteapp.ui.theme

import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.material3.lightColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.runtime.ReadOnlyComposable
import androidx.compose.runtime.staticCompositionLocalOf
import androidx.compose.ui.graphics.Color

val LocalRemotePalette = staticCompositionLocalOf { DayRemotePalette }
val LocalReducedMotion = staticCompositionLocalOf { false }
val LocalMotionPaused = staticCompositionLocalOf { false }

private fun buildDayColorScheme() = lightColorScheme(
    primary = DayRemotePalette.ink,
    onPrimary = DayRemotePalette.slab,
    secondary = DayRemotePalette.soft,
    onSecondary = DayRemotePalette.slab,
    error = DayRemotePalette.red,
    onError = Color.White,
    background = DayRemotePalette.stage,
    onBackground = DayRemotePalette.ink,
    surface = DayRemotePalette.slab,
    onSurface = DayRemotePalette.ink,
    surfaceVariant = DayRemotePalette.inlay,
    onSurfaceVariant = DayRemotePalette.mute,
    outline = DayRemotePalette.line,
)

private fun buildNightColorScheme() = darkColorScheme(
    primary = NightRemotePalette.ink,
    onPrimary = NightRemotePalette.slab,
    secondary = NightRemotePalette.soft,
    onSecondary = NightRemotePalette.paper,
    error = NightRemotePalette.red,
    onError = Color.White,
    background = NightRemotePalette.stage,
    onBackground = NightRemotePalette.ink,
    surface = NightRemotePalette.slab,
    onSurface = NightRemotePalette.ink,
    surfaceVariant = NightRemotePalette.inlay,
    onSurfaceVariant = NightRemotePalette.mute,
    outline = NightRemotePalette.line,
)

@Composable
fun RemoteTheme(
    darkTheme: Boolean,
    reducedMotion: Boolean = false,
    motionPaused: Boolean = false,
    content: @Composable () -> Unit,
) {
    val palette = if (darkTheme) NightRemotePalette else DayRemotePalette
    val colorScheme = if (darkTheme) buildNightColorScheme() else buildDayColorScheme()

    CompositionLocalProvider(
        LocalRemotePalette provides palette,
        LocalReducedMotion provides reducedMotion,
        LocalMotionPaused provides motionPaused,
    ) {
        MaterialTheme(
            colorScheme = colorScheme,
            typography = RemoteTypography,
            shapes = RemoteShapes,
            content = content,
        )
    }
}

object RemoteThemeTokens {
    val palette: RemotePalette
        @Composable
        @ReadOnlyComposable
        get() = LocalRemotePalette.current

    val reducedMotion: Boolean
        @Composable
        @ReadOnlyComposable
        get() = LocalReducedMotion.current

    val motionPaused: Boolean
        @Composable
        @ReadOnlyComposable
        get() = LocalMotionPaused.current
}
