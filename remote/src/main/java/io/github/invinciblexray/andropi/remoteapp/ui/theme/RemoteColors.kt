package io.github.invinciblexray.andropi.remoteapp.ui.theme

import androidx.compose.runtime.Immutable
import androidx.compose.ui.graphics.Color

/**
 * Color tokens matching `TASK3_LOOK.md` and `design/site/site.css`.
 *
 * Contrast rule (>= 4.5:1): never place [mute] on [stage] or [floor] grounds;
 * use [ink] or [soft] on peach/navy grounds, and reserve [mute] for [slab] / [inlay].
 */
@Immutable
data class RemotePalette(
    val isDark: Boolean,
    val stage: Color,
    val floor: Color,
    val paper: Color,
    val slab: Color,
    val inlay: Color,
    val slabEdge: Color,
    val ink: Color,
    val soft: Color,
    val mute: Color,
    val red: Color,
    val redEdge: Color,
    val shadow: Color,
    val line: Color,
    val tint: Color,
    val headerButtonBg: Color,
    val okBg: Color,
    val okFg: Color,
    val warnBg: Color,
    val warnFg: Color,
    val dangerBg: Color,
    val dangerFg: Color,
    val neutralBg: Color,
    val neutralFg: Color,
)

val DayRemotePalette = RemotePalette(
    isDark = false,
    stage = Color(0xFFEEAB91),
    floor = Color(0xFFF9C6B2),
    paper = Color(0xFFFCF5F1),
    slab = Color(0xFFFFFFFF),
    inlay = Color(0xFFFCF0EA),
    slabEdge = Color(0xFFEAD7CD),
    ink = Color(0xFF101217),
    soft = Color(0xFF55342A),
    mute = Color(0xFF6B5850),
    red = Color(0xFFE02B2C),
    redEdge = Color(0xFFA5191C),
    shadow = Color(0x4D5A1410),
    line = Color(0xFFEAD7CD),
    tint = Color(0xFFFDEAE2),
    headerButtonBg = Color(0x99FFFFFF),
    okBg = Color(0xFFD7F2DD),
    okFg = Color(0xFF14532D),
    warnBg = Color(0xFFFFE7B8),
    warnFg = Color(0xFF6B3D00),
    dangerBg = Color(0xFFFFD9D6),
    dangerFg = Color(0xFF8B1115),
    neutralBg = Color(0xFFF4E6DF),
    neutralFg = Color(0xFF3E2720),
)

val NightRemotePalette = RemotePalette(
    isDark = true,
    stage = Color(0xFF12275A),
    floor = Color(0xFF1F3D7C),
    paper = Color(0xFF0A1430),
    slab = Color(0xFF1B2F63),
    inlay = Color(0xFF28407D),
    slabEdge = Color(0xFF081026),
    ink = Color(0xFFF7EFEB),
    soft = Color(0xFFC9D6F3),
    mute = Color(0xFFA9B8DA),
    red = Color(0xFFE02B2C),
    redEdge = Color(0xFFA5191C),
    shadow = Color(0x73040814),
    line = Color(0xFF2C4078),
    tint = Color(0xFF28407D),
    headerButtonBg = Color(0x26FFFFFF),
    okBg = Color(0xFF164430),
    okFg = Color(0xFFB6F5CC),
    warnBg = Color(0xFF54380A),
    warnFg = Color(0xFFFFE199),
    dangerBg = Color(0xFF5C181F),
    dangerFg = Color(0xFFFFD1CE),
    neutralBg = Color(0xFF28407D),
    neutralFg = Color(0xFFE3EBFC),
)
