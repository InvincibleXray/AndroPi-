package io.github.invinciblexray.andropi.remoteapp.ui.theme

import androidx.compose.material3.Typography
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.em
import androidx.compose.ui.unit.sp

/**
 * Uses platform sans-serif with zero new dependencies.
 *
 * Note: `design/site/jakarta.woff` is WOFF1, which Android `res/font/` cannot load directly.
 * To use Plus Jakarta Sans (SIL OFL 1.1), drop its static `.ttf` weight files (500, 700, 800)
 * into `remote/src/main/res/font/` and swap [RemoteFontFamily] to a `FontFamily(Font(...))`.
 */
val RemoteFontFamily: FontFamily = FontFamily.SansSerif

val RemoteTypography: Typography = Typography(
    displaySmall = TextStyle(
        fontFamily = RemoteFontFamily,
        fontWeight = FontWeight.ExtraBold,
        fontSize = 32.sp,
        lineHeight = 34.sp,
        letterSpacing = (-0.035).em,
    ),
    headlineMedium = TextStyle(
        fontFamily = RemoteFontFamily,
        fontWeight = FontWeight.ExtraBold,
        fontSize = 26.sp,
        lineHeight = 29.sp,
        letterSpacing = (-0.035).em,
    ),
    headlineSmall = TextStyle(
        fontFamily = RemoteFontFamily,
        fontWeight = FontWeight.ExtraBold,
        fontSize = 22.sp,
        lineHeight = 25.sp,
        letterSpacing = (-0.03).em,
    ),
    titleLarge = TextStyle(
        fontFamily = RemoteFontFamily,
        fontWeight = FontWeight.ExtraBold,
        fontSize = 20.sp,
        lineHeight = 24.sp,
        letterSpacing = (-0.03).em,
    ),
    titleMedium = TextStyle(
        fontFamily = RemoteFontFamily,
        fontWeight = FontWeight.Bold,
        fontSize = 17.sp,
        lineHeight = 22.sp,
        letterSpacing = (-0.02).em,
    ),
    titleSmall = TextStyle(
        fontFamily = RemoteFontFamily,
        fontWeight = FontWeight.Bold,
        fontSize = 15.sp,
        lineHeight = 20.sp,
        letterSpacing = (-0.015).em,
    ),
    bodyLarge = TextStyle(
        fontFamily = RemoteFontFamily,
        fontWeight = FontWeight.Medium,
        fontSize = 16.sp,
        lineHeight = 22.sp,
    ),
    bodyMedium = TextStyle(
        fontFamily = RemoteFontFamily,
        fontWeight = FontWeight.Medium,
        fontSize = 14.sp,
        lineHeight = 20.sp,
    ),
    bodySmall = TextStyle(
        fontFamily = RemoteFontFamily,
        fontWeight = FontWeight.Medium,
        fontSize = 12.sp,
        lineHeight = 16.sp,
    ),
    labelLarge = TextStyle(
        fontFamily = RemoteFontFamily,
        fontWeight = FontWeight.Bold,
        fontSize = 16.sp,
        lineHeight = 20.sp,
        letterSpacing = (-0.01).em,
    ),
    labelMedium = TextStyle(
        fontFamily = RemoteFontFamily,
        fontWeight = FontWeight.Bold,
        fontSize = 14.sp,
        lineHeight = 18.sp,
    ),
    labelSmall = TextStyle(
        fontFamily = RemoteFontFamily,
        fontWeight = FontWeight.Bold,
        fontSize = 12.sp,
        lineHeight = 16.sp,
    ),
)

/**
 * Tabular numeral text style helper for speed, age, battery, and stop ID readouts.
 */
val TabularNumberStyle: TextStyle = TextStyle(
    fontFamily = RemoteFontFamily,
    fontWeight = FontWeight.ExtraBold,
    fontSize = 16.sp,
    lineHeight = 20.sp,
    fontFeatureSettings = "tnum",
)
