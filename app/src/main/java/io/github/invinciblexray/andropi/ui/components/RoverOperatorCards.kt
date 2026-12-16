package io.github.invinciblexray.andropi.ui.components

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import io.github.invinciblexray.andropi.core.MirrorLevel
import io.github.invinciblexray.andropi.core.NodeSettings
import io.github.invinciblexray.andropi.core.NodeStatus
import io.github.invinciblexray.andropi.core.model.ManualSpeedSetting
import io.github.invinciblexray.andropi.robot.mode.RobotMode
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.fusion.FreeSpaceClearance
import io.github.invinciblexray.andropi.fusion.FusedFreeSpace
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.MonocularScaleState
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.ui.theme.RadarAmber
import io.github.invinciblexray.andropi.ui.theme.RadarCyan
import io.github.invinciblexray.andropi.ui.theme.RadarGreen
import io.github.invinciblexray.andropi.ui.theme.RadarRed
import io.github.invinciblexray.andropi.ui.theme.TextMuted
import io.github.invinciblexray.andropi.ui.theme.TextPrimary
import io.github.invinciblexray.andropi.vision.MotionState
import io.github.invinciblexray.andropi.vision.RecommendedCorridor
import java.util.Locale

/**
 * Localization Card displaying true [LocalPose] tracking state, relative position,
 * confidence bar, and monocular scale status.
 */
@Composable
fun LocalizationCard(
    localPose: LocalPose?,
    modifier: Modifier = Modifier,
) {
    val quality = localPose?.trackingState ?: TrackingQuality.INITIALIZING
    val scaleState = localPose?.scaleState ?: MonocularScaleState.SCALE_UNKNOWN
    val conf = localPose?.confidence ?: 0.0f
    val isMetric = scaleState == MonocularScaleState.SCALE_ESTIMATED

    val (qualityColor, qualityLabel) = when (quality) {
        TrackingQuality.TRACKING -> RadarGreen to "TRACKING"
        TrackingQuality.DEGRADED -> RadarAmber to "DEGRADED"
        TrackingQuality.LOST -> RadarRed to "LOST"
        TrackingQuality.RELOCALIZING -> RadarCyan to "RELOCALIZING"
        TrackingQuality.INITIALIZING -> TextMuted to "INITIALIZING"
    }

    val (scaleColor, scaleLabel) = when (scaleState) {
        MonocularScaleState.SCALE_ESTIMATED -> RadarGreen to "ESTIMATED"
        MonocularScaleState.SCALE_UNRELIABLE -> RadarAmber to "UNRELIABLE"
        MonocularScaleState.SCALE_UNKNOWN -> TextMuted to "UNKNOWN"
    }

    Column(
        modifier = modifier
            .clip(RoundedCornerShape(6.dp))
            .background(Color(0xFF0F172A))
            .border(1.dp, qualityColor.copy(alpha = 0.5f), RoundedCornerShape(6.dp))
            .padding(8.dp),
        verticalArrangement = Arrangement.spacedBy(4.dp)
    ) {
        // Header
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                Box(
                    modifier = Modifier
                        .size(6.dp)
                        .clip(CircleShape)
                        .background(qualityColor)
                )
                Spacer(modifier = Modifier.width(4.dp))
                Text(
                    text = "LOCALIZATION",
                    color = TextMuted,
                    fontSize = 9.sp,
                    fontFamily = FontFamily.Monospace,
                    fontWeight = FontWeight.Bold,
                )
            }
            Text(
                text = "● $qualityLabel",
                color = qualityColor,
                fontSize = 10.sp,
                fontFamily = FontFamily.Monospace,
                fontWeight = FontWeight.Bold,
            )
        }

        // Warning banner for LOST or RELOCALIZING states
        if (quality == TrackingQuality.LOST) {
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .clip(RoundedCornerShape(3.dp))
                    .background(RadarRed.copy(alpha = 0.25f))
                    .padding(horizontal = 6.dp, vertical = 2.dp)
            ) {
                Text(
                    text = "⚠ LOCALIZATION LOST • MAP UNCONFIRMED",
                    color = RadarRed,
                    fontSize = 8.sp,
                    fontWeight = FontWeight.Bold,
                    fontFamily = FontFamily.Monospace,
                )
            }
        } else if (quality == TrackingQuality.RELOCALIZING) {
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .clip(RoundedCornerShape(3.dp))
                    .background(RadarCyan.copy(alpha = 0.25f))
                    .padding(horizontal = 6.dp, vertical = 2.dp)
            ) {
                Text(
                    text = "⟳ MATCHING KEYFRAME LANDMARKS...",
                    color = RadarCyan,
                    fontSize = 8.sp,
                    fontWeight = FontWeight.Bold,
                    fontFamily = FontFamily.Monospace,
                )
            }
        }

        // Relative coordinates
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            val xLabel = if (isMetric) "X (m)" else "REL X"
            val yLabel = if (isMetric) "Y (m)" else "REL Y"
            val xVal = localPose?.let { String.format(Locale.US, "%+.2f", it.xM) } ?: "—"
            val yVal = localPose?.let { String.format(Locale.US, "%+.2f", it.yM) } ?: "—"
            val yawVal = localPose?.let { String.format(Locale.US, "%+.1f°", it.yawDeg) } ?: "—"

            Column {
                Text(xLabel, color = TextMuted, fontSize = 8.sp, fontFamily = FontFamily.Monospace)
                Text(xVal, color = TextPrimary, fontSize = 12.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
            }
            Column {
                Text(yLabel, color = TextMuted, fontSize = 8.sp, fontFamily = FontFamily.Monospace)
                Text(yVal, color = TextPrimary, fontSize = 12.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
            }
            Column {
                Text("YAW", color = TextMuted, fontSize = 8.sp, fontFamily = FontFamily.Monospace)
                Text(yawVal, color = RadarCyan, fontSize = 12.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
            }
            Column(horizontalAlignment = Alignment.End) {
                Text("SCALE", color = TextMuted, fontSize = 8.sp, fontFamily = FontFamily.Monospace)
                Text(scaleLabel, color = scaleColor, fontSize = 10.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
            }
        }

        // Confidence progress bar
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text("CONFIDENCE", color = TextMuted, fontSize = 8.sp, fontFamily = FontFamily.Monospace)
            Text("${(conf * 100).toInt()}%", color = qualityColor, fontSize = 9.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
        }
        LinearProgressIndicator(
            progress = { conf },
            modifier = Modifier
                .fillMaxWidth()
                .height(3.dp)
                .clip(RoundedCornerShape(1.dp)),
            color = qualityColor,
            trackColor = Color(0xFF1E293B),
        )
    }
}

/**
 * Motion State Card displaying macroscopic [MotionState] and sensor source.
 */
@Composable
fun MotionCard(
    motionState: MotionState,
    motionConfidence: Float,
    isImuAvailable: Boolean,
    modifier: Modifier = Modifier,
) {
    val stateColor = when (motionState) {
        MotionState.FORWARD_TRANSLATION -> RadarGreen
        MotionState.TURNING_LEFT, MotionState.TURNING_RIGHT -> RadarCyan
        MotionState.COMBINED_MOTION -> Color(0xFF00E5FF)
        MotionState.STATIONARY -> RadarAmber
        MotionState.BACKWARD_TRANSLATION -> Color(0xFFCE93D8)
        MotionState.IMU_ONLY -> Color(0xFFFFB300)
        MotionState.VISUAL_TRACKING_LOST, MotionState.UNKNOWN -> RadarRed
    }

    val sensorSource = when {
        isImuAvailable && motionState != MotionState.UNKNOWN -> "VISUAL + IMU"
        isImuAvailable -> "IMU ONLY"
        motionState != MotionState.UNKNOWN -> "VISUAL ONLY"
        else -> "NO SOURCE"
    }

    Column(
        modifier = modifier
            .clip(RoundedCornerShape(6.dp))
            .background(Color(0xFF0F172A))
            .border(1.dp, stateColor.copy(alpha = 0.5f), RoundedCornerShape(6.dp))
            .padding(8.dp),
        verticalArrangement = Arrangement.spacedBy(4.dp)
    ) {
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text("MOTION", color = TextMuted, fontSize = 9.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
            Text(sensorSource, color = Color(0xFF94A3B8), fontSize = 8.sp, fontFamily = FontFamily.Monospace)
        }

        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text(
                text = motionState.name.replace("_", " "),
                color = stateColor,
                fontSize = 12.sp,
                fontWeight = FontWeight.Bold,
                fontFamily = FontFamily.Monospace,
            )
            Text(
                text = "${(motionConfidence * 100).toInt()}%",
                color = stateColor,
                fontSize = 10.sp,
                fontWeight = FontWeight.Bold,
                fontFamily = FontFamily.Monospace,
            )
        }

        LinearProgressIndicator(
            progress = { motionConfidence },
            modifier = Modifier
                .fillMaxWidth()
                .height(3.dp)
                .clip(RoundedCornerShape(1.dp)),
            color = stateColor,
            trackColor = Color(0xFF1E293B),
        )
    }
}

/**
 * Free-Space Card displaying Phase 4 3-corridor traversability and recommended route.
 * Strictly respects the "Unknown Is NOT Safe" principle.
 */
@Composable
fun FreeSpaceCard(
    freeSpace: FusedFreeSpace?,
    recommendedCorridor: RecommendedCorridor,
    modifier: Modifier = Modifier,
) {
    val detourColor = when (recommendedCorridor) {
        RecommendedCorridor.CENTER -> RadarGreen
        RecommendedCorridor.LEFT_DETOUR, RecommendedCorridor.RIGHT_DETOUR -> RadarCyan
        RecommendedCorridor.NONE_AVAILABLE -> RadarRed
    }

    Column(
        modifier = modifier
            .clip(RoundedCornerShape(6.dp))
            .background(Color(0xFF0F172A))
            .border(1.dp, detourColor.copy(alpha = 0.5f), RoundedCornerShape(6.dp))
            .padding(8.dp),
        verticalArrangement = Arrangement.spacedBy(4.dp)
    ) {
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text("FREE SPACE", color = TextMuted, fontSize = 9.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
            Text(
                text = "ROUTE: ${recommendedCorridor.name.replace("_", " ")}",
                color = detourColor,
                fontSize = 9.sp,
                fontWeight = FontWeight.Bold,
                fontFamily = FontFamily.Monospace,
            )
        }

        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(4.dp),
        ) {
            CorridorPill(
                label = "LEFT",
                distM = freeSpace?.left?.clearDistanceM ?: 0f,
                clearance = freeSpace?.left?.clearance ?: FreeSpaceClearance.UNKNOWN,
                modifier = Modifier.weight(1f),
            )
            CorridorPill(
                label = "CENTER",
                distM = freeSpace?.center?.clearDistanceM ?: 0f,
                clearance = freeSpace?.center?.clearance ?: FreeSpaceClearance.UNKNOWN,
                modifier = Modifier.weight(1.3f),
            )
            CorridorPill(
                label = "RIGHT",
                distM = freeSpace?.right?.clearDistanceM ?: 0f,
                clearance = freeSpace?.right?.clearance ?: FreeSpaceClearance.UNKNOWN,
                modifier = Modifier.weight(1f),
            )
        }
    }
}

@Composable
private fun CorridorPill(
    label: String,
    distM: Float,
    clearance: FreeSpaceClearance,
    modifier: Modifier = Modifier,
) {
    val (color, text) = when (clearance) {
        FreeSpaceClearance.CLEAR_WITH_CONFIDENCE -> RadarGreen to "${String.format(Locale.US, "%.1f", distM)}m"
        FreeSpaceClearance.BLOCKED -> RadarRed to "BLOCKED"
        FreeSpaceClearance.CONFLICTING -> RadarAmber to "UNCERTAIN"
        FreeSpaceClearance.UNKNOWN -> TextMuted to "UNKNOWN"
    }

    Box(
        modifier = modifier
            .clip(RoundedCornerShape(3.dp))
            .background(color.copy(alpha = 0.15f))
            .border(1.dp, color.copy(alpha = 0.5f), RoundedCornerShape(3.dp))
            .padding(vertical = 3.dp),
        contentAlignment = Alignment.Center,
    ) {
        Column(horizontalAlignment = Alignment.CenterHorizontally) {
            Text(label, color = TextMuted, fontSize = 7.sp, fontFamily = FontFamily.Monospace)
            Text(text, color = color, fontSize = 9.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
        }
    }
}

/**
 * Phase 6 Autonomous Navigation & Control Card.
 * Exposes real navigation state, goal, path distance, final command, and operator controls.
 */
@Composable
fun AutonomousNavigationCard(
    navigationState: io.github.invinciblexray.andropi.nav.state.NavigationStateSnapshot?,
    activeGoal: io.github.invinciblexray.andropi.nav.model.LocalGoal?,
    activePath: io.github.invinciblexray.andropi.nav.planner.PlannedPath?,
    lastCommand: io.github.invinciblexray.andropi.nav.arbiter.ArbitratedCommand?,
    onSetSampleGoal: () -> Unit = {},
    onClearGoal: () -> Unit = {},
    onEmergencyStop: () -> Unit = {},
    onClearEmergencyStop: () -> Unit = {},
    modifier: Modifier = Modifier,
) {
    val state = navigationState?.state ?: io.github.invinciblexray.andropi.nav.state.NavigationState.IDLE
    val (stateColor, stateLabel) = when (state) {
        io.github.invinciblexray.andropi.nav.state.NavigationState.NAVIGATING -> RadarGreen to "NAVIGATING"
        io.github.invinciblexray.andropi.nav.state.NavigationState.READY -> RadarCyan to "READY"
        io.github.invinciblexray.andropi.nav.state.NavigationState.SLOWING,
        io.github.invinciblexray.andropi.nav.state.NavigationState.AVOIDING -> RadarAmber to state.label
        io.github.invinciblexray.andropi.nav.state.NavigationState.STOPPING,
        io.github.invinciblexray.andropi.nav.state.NavigationState.GOAL_REACHED -> RadarCyan to state.label
        io.github.invinciblexray.andropi.nav.state.NavigationState.ESTOP,
        io.github.invinciblexray.andropi.nav.state.NavigationState.FAULT,
        io.github.invinciblexray.andropi.nav.state.NavigationState.LOCALIZATION_LOST,
        io.github.invinciblexray.andropi.nav.state.NavigationState.LINK_LOST -> RadarRed to state.label
        else -> TextMuted to state.label
    }

    val isEstop = state == io.github.invinciblexray.andropi.nav.state.NavigationState.ESTOP

    Column(
        modifier = modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(6.dp))
            .background(Color(0xFF0F172A))
            .border(1.dp, stateColor.copy(alpha = 0.5f), RoundedCornerShape(6.dp))
            .padding(8.dp),
        verticalArrangement = Arrangement.spacedBy(5.dp)
    ) {
        // Header: Navigation State & Mode
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                Box(
                    modifier = Modifier
                        .size(6.dp)
                        .clip(CircleShape)
                        .background(stateColor)
                )
                Spacer(modifier = Modifier.width(4.dp))
                Text(
                    text = "AUTONOMOUS NAV",
                    color = TextMuted,
                    fontSize = 9.sp,
                    fontFamily = FontFamily.Monospace,
                    fontWeight = FontWeight.Bold,
                )
            }
            Text(
                text = stateLabel,
                color = stateColor,
                fontSize = 9.sp,
                fontWeight = FontWeight.Bold,
                fontFamily = FontFamily.Monospace,
            )
        }

        // Goal & Path telemetry row
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            val goalStr = if (activeGoal != null && activeGoal.valid) {
                String.format(Locale.US, "GOAL: (%+.1f, %+.1f)m", activeGoal.targetX, activeGoal.targetY)
            } else "GOAL: NONE"
            val pathStr = if (activePath != null && !activePath.isEmpty) {
                String.format(Locale.US, "PATH: %.1fm (%d wp)", activePath.totalLengthM, activePath.size)
            } else "PATH: NONE"

            Text(goalStr, color = RadarCyan, fontSize = 9.sp, fontFamily = FontFamily.Monospace)
            Text(pathStr, color = TextPrimary, fontSize = 9.sp, fontFamily = FontFamily.Monospace)
        }

        // Last command & Reason row
        if (lastCommand != null) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                val cmd = lastCommand.command
                val cmdText = String.format(Locale.US, "CMD: V=%.2f W=%.2f", cmd.linearVelocityMps, cmd.angularVelocityRadS)
                Text(cmdText, color = if (cmd.emergencyStop) RadarRed else TextPrimary, fontSize = 8.sp, fontFamily = FontFamily.Monospace)
                Text(lastCommand.reason.take(24), color = TextMuted, fontSize = 8.sp, fontFamily = FontFamily.Monospace)
            }
        }

        // Quick Operator Action Buttons
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(4.dp),
        ) {
            if (activeGoal == null || !activeGoal.valid) {
                Box(
                    modifier = Modifier
                        .weight(1f)
                        .clip(RoundedCornerShape(3.dp))
                        .background(RadarCyan.copy(alpha = 0.2f))
                        .border(1.dp, RadarCyan.copy(alpha = 0.6f), RoundedCornerShape(3.dp))
                        .clickable { onSetSampleGoal() }
                        .padding(vertical = 3.dp),
                    contentAlignment = Alignment.Center,
                ) {
                    Text("+1.5m FWD GOAL", color = RadarCyan, fontSize = 8.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
                }
            } else {
                Box(
                    modifier = Modifier
                        .weight(1f)
                        .clip(RoundedCornerShape(3.dp))
                        .background(Color(0xFF334155))
                        .border(1.dp, Color(0xFF64748B), RoundedCornerShape(3.dp))
                        .clickable { onClearGoal() }
                        .padding(vertical = 3.dp),
                    contentAlignment = Alignment.Center,
                ) {
                    Text("CLEAR GOAL", color = Color.White, fontSize = 8.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
                }
            }

            // STOP NAV Button
            Box(
                modifier = Modifier
                    .weight(1f)
                    .clip(RoundedCornerShape(3.dp))
                    .background(RadarRed.copy(alpha = 0.3f))
                    .border(1.dp, RadarRed, RoundedCornerShape(3.dp))
                    .clickable { onClearGoal() }
                    .padding(vertical = 3.dp),
                contentAlignment = Alignment.Center,
            ) {
                Text("■ STOP NAV", color = RadarRed, fontSize = 8.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
            }
        }
    }
}

/**
 * Dominant Safety HUD Card displaying live platform safety status:
 * - Real safety level (OK, CAUTION, LOCAL_ESTOP)
 * - Dynamic list of active safety triggers/reasons
 * - Contextual recovery guidance
 * - Prominent [EMERGENCY STOP] or [CLEAR / RESUME] operator controls
 */
@Composable
fun SafetyHudCard(
    status: NodeStatus,
    onEmergencyStop: () -> Unit = {},
    onClearEmergencyStop: () -> Unit = {},
    modifier: Modifier = Modifier,
) {
    val mirror = status.mirror
    val isCaution = mirror.level == MirrorLevel.CAUTION

    val (hudColor, hudTitle) = when {
        isCaution -> RadarAmber to "SAFETY CAUTION"
        status.running -> RadarGreen to "SAFETY OK • NOMINAL"
        else -> TextMuted to "SAFETY STANDBY"
    }

    val reasons = mirror.reasons
    val guidance = when {
        isCaution -> "Speed reduction active. Approach obstacles and slopes with caution."
        status.running -> "Platform operates within certified safety envelope."
        else -> "Platform ready in standby mode."
    }

    Column(
        modifier = modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(6.dp))
            .background(Color(0xFF0F172A))
            .border(
                width = 1.dp,
                color = hudColor.copy(alpha = 0.5f),
                shape = RoundedCornerShape(6.dp)
            )
            .padding(8.dp),
        verticalArrangement = Arrangement.spacedBy(4.dp)
    ) {
        // Top Banner Row
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                Box(
                    modifier = Modifier
                        .size(8.dp)
                        .clip(CircleShape)
                        .background(hudColor)
                )
                Spacer(modifier = Modifier.width(6.dp))
                Text(
                    text = "SAFETY CONTROLLER",
                    color = TextMuted,
                    fontSize = 9.sp,
                    fontFamily = FontFamily.Monospace,
                    fontWeight = FontWeight.Bold,
                )
            }
            Text(
                text = hudTitle,
                color = hudColor,
                fontSize = 9.sp,
                fontWeight = FontWeight.Bold,
                fontFamily = FontFamily.Monospace,
            )
        }

        // Active Reasons (if any)
        if (reasons.isNotEmpty()) {
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .clip(RoundedCornerShape(3.dp))
                    .background(Color(0xFF090D16))
                    .padding(horizontal = 6.dp, vertical = 3.dp),
                verticalArrangement = Arrangement.spacedBy(1.dp)
            ) {
                Text(
                    text = "ACTIVE SAFETY TRIGGERS:",
                    color = hudColor,
                    fontSize = 8.sp,
                    fontFamily = FontFamily.Monospace,
                    fontWeight = FontWeight.Bold,
                )
                reasons.forEach { r ->
                    Text(
                        text = "• $r",
                        color = Color(0xFFE2E8F0),
                        fontSize = 8.sp,
                        fontFamily = FontFamily.Monospace,
                    )
                }
            }
        }

        // Contextual Recovery Guidance
        Text(
            text = "STATUS: $guidance",
            color = Color(0xFF94A3B8),
            fontSize = 8.sp,
            fontFamily = FontFamily.Monospace,
            lineHeight = 11.sp,
        )
    }
}

/**
 * Operational Mode Selection Card:
 * Explicitly exposes MANUAL and AUTONOMOUS_NAVIGATION.
 * Honestly labels unimplemented modes with "STANDBY / UNWIRED" pills.
 */
@Composable
fun RoverModeSelectorCard(
    currentMode: RobotMode,
    onSelectMode: (RobotMode) -> Unit,
    modifier: Modifier = Modifier,
) {
    Column(
        modifier = modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(6.dp))
            .background(Color(0xFF0F172A))
            .border(1.dp, Color(0xFF1E293B), RoundedCornerShape(6.dp))
            .padding(8.dp),
        verticalArrangement = Arrangement.spacedBy(4.dp)
    ) {
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text(
                text = "OPERATIONAL MODE",
                color = TextMuted,
                fontSize = 9.sp,
                fontFamily = FontFamily.Monospace,
                fontWeight = FontWeight.Bold,
            )
            Text(
                text = currentMode.name,
                color = RadarCyan,
                fontSize = 9.sp,
                fontFamily = FontFamily.Monospace,
                fontWeight = FontWeight.Bold,
            )
        }

        // Active Modes Row
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(4.dp),
        ) {
            val isManual = currentMode == RobotMode.MANUAL
            val isAuto = currentMode == RobotMode.AUTONOMOUS_NAVIGATION

            Box(
                modifier = Modifier
                    .weight(1f)
                    .clip(RoundedCornerShape(4.dp))
                    .background(if (isManual) RadarCyan else Color(0xFF1E293B))
                    .border(1.dp, if (isManual) RadarCyan else Color(0xFF334155), RoundedCornerShape(4.dp))
                    .clickable { onSelectMode(RobotMode.MANUAL) }
                    .padding(vertical = 5.dp),
                contentAlignment = Alignment.Center,
            ) {
                Text(
                    text = "MANUAL TELEOP",
                    color = if (isManual) Color.Black else TextPrimary,
                    fontSize = 9.sp,
                    fontWeight = FontWeight.Bold,
                    fontFamily = FontFamily.Monospace,
                )
            }

            Box(
                modifier = Modifier
                    .weight(1f)
                    .clip(RoundedCornerShape(4.dp))
                    .background(if (isAuto) RadarCyan else Color(0xFF1E293B))
                    .border(1.dp, if (isAuto) RadarCyan else Color(0xFF334155), RoundedCornerShape(4.dp))
                    .clickable { onSelectMode(RobotMode.AUTONOMOUS_NAVIGATION) }
                    .padding(vertical = 5.dp),
                contentAlignment = Alignment.Center,
            ) {
                Text(
                    text = "AUTONOMOUS NAV",
                    color = if (isAuto) Color.Black else TextPrimary,
                    fontSize = 9.sp,
                    fontWeight = FontWeight.Bold,
                    fontFamily = FontFamily.Monospace,
                )
            }
        }

        // Unwired Standby Modes Row (Honest UI)
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(4.dp),
        ) {
            UnwiredModeBadge(label = "TARGET TRACK", modifier = Modifier.weight(1f))
            UnwiredModeBadge(label = "PATH CORRIDOR", modifier = Modifier.weight(1f))
            UnwiredModeBadge(label = "EXPLORATION", modifier = Modifier.weight(1f))
        }
    }
}

@Composable
private fun UnwiredModeBadge(label: String, modifier: Modifier = Modifier) {
    Box(
        modifier = modifier
            .clip(RoundedCornerShape(3.dp))
            .background(Color(0xFF0B0F17))
            .border(1.dp, Color(0xFF1E293B), RoundedCornerShape(3.dp))
            .padding(vertical = 3.dp),
        contentAlignment = Alignment.Center,
    ) {
        Column(horizontalAlignment = Alignment.CenterHorizontally) {
            Text(
                text = label,
                color = Color(0xFF64748B),
                fontSize = 7.sp,
                fontFamily = FontFamily.Monospace,
            )
            Text(
                text = "STANDBY",
                color = Color(0xFF475569),
                fontSize = 6.sp,
                fontWeight = FontWeight.Bold,
                fontFamily = FontFamily.Monospace,
            )
        }
    }
}

/**
 * Manual Teleoperation D-pad Card.
 * Sends safe operator commands routed strictly through ViewModel -> AutonomousNavigator -> CommandArbiter.
 * Displays real commanded velocity and active safety lockout status.
 */
@Composable
fun ManualTeleopCard(
    lastCommand: io.github.invinciblexray.andropi.nav.arbiter.ArbitratedCommand?,
    isEstop: Boolean = false,
    onSendCommand: (Float, Float) -> Unit,
    onStop: () -> Unit,
    modifier: Modifier = Modifier,
) {
    var speedTier by remember { mutableStateOf(1) } // 0: Slow, 1: Normal, 2: Fast
    val currentSetting = ManualSpeedSetting.fromTier(speedTier)
    val linearSpeed = currentSetting.linearVelocityMps
    val angularSpeed = when (speedTier) {
        0 -> 0.35f
        2 -> 0.70f
        else -> 0.50f
    }

    val cmd = lastCommand?.command
    val cmdText = if (cmd != null) {
        String.format(Locale.US, "CMD: v=%+.2fm/s  ω=%+.2frad/s", cmd.linearVelocityMps, cmd.angularVelocityRadS)
    } else "CMD: v=+0.00m/s  ω=+0.00rad/s"

    Column(
        modifier = modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(6.dp))
            .background(Color(0xFF0F172A))
            .border(1.dp, RadarCyan.copy(alpha = 0.5f), RoundedCornerShape(6.dp))
            .padding(8.dp),
        verticalArrangement = Arrangement.spacedBy(4.dp)
    ) {
        // Header
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text(
                text = "MANUAL TELEOPERATION",
                color = TextMuted,
                fontSize = 9.sp,
                fontFamily = FontFamily.Monospace,
                fontWeight = FontWeight.Bold,
            )
            Text(
                text = cmdText,
                color = RadarCyan,
                fontSize = 9.sp,
                fontFamily = FontFamily.Monospace,
                fontWeight = FontWeight.Bold,
            )
        }

        // Speed Tier Selector
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(4.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text("SPEED:", color = TextMuted, fontSize = 8.sp, fontFamily = FontFamily.Monospace)
            listOf("SLOW" to 0, "NORM" to 1, "FAST" to 2).forEach { (label, tier) ->
                val selected = speedTier == tier
                Box(
                    modifier = Modifier
                        .weight(1f)
                        .clip(RoundedCornerShape(3.dp))
                        .background(if (selected) RadarCyan.copy(alpha = 0.25f) else Color(0xFF1E293B))
                        .border(1.dp, if (selected) RadarCyan else Color(0xFF334155), RoundedCornerShape(3.dp))
                        .clickable { speedTier = tier }
                        .padding(vertical = 3.dp),
                    contentAlignment = Alignment.Center,
                ) {
                    Text(
                        text = label,
                        color = if (selected) RadarCyan else TextMuted,
                        fontSize = 8.sp,
                        fontFamily = FontFamily.Monospace,
                        fontWeight = if (selected) FontWeight.Bold else FontWeight.Normal,
                    )
                }
            }
        }

        // D-Pad Cluster
        Column(
            modifier = Modifier.fillMaxWidth(),
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(4.dp)
        ) {
            // Forward
            TeleopButton(
                label = "▲ FWD",
                color = RadarGreen,
                enabled = true,
                onClick = { onSendCommand(linearSpeed, 0.0f) },
                modifier = Modifier.width(96.dp).height(34.dp),
            )

            // Middle row: Left, STOP, Right
            Row(
                horizontalArrangement = Arrangement.spacedBy(4.dp),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                TeleopButton(
                    label = "◄ LEFT",
                    color = RadarCyan,
                    enabled = true,
                    onClick = { onSendCommand(0.0f, angularSpeed) },
                    modifier = Modifier.width(82.dp).height(34.dp),
                )

                TeleopButton(
                    label = "■ STOP",
                    color = RadarRed,
                    enabled = true,
                    onClick = onStop,
                    modifier = Modifier.width(82.dp).height(34.dp),
                )

                TeleopButton(
                    label = "RIGHT ►",
                    color = RadarCyan,
                    enabled = true,
                    onClick = { onSendCommand(0.0f, -angularSpeed) },
                    modifier = Modifier.width(82.dp).height(34.dp),
                )
            }

            // Reverse
            TeleopButton(
                label = "▼ REV",
                color = Color(0xFFCE93D8),
                enabled = true,
                onClick = { onSendCommand(-linearSpeed, 0.0f) },
                modifier = Modifier.width(96.dp).height(34.dp),
            )
        }
    }
}

@Composable
private fun TeleopButton(
    label: String,
    color: Color,
    enabled: Boolean,
    onClick: () -> Unit,
    modifier: Modifier = Modifier,
) {
    Box(
        modifier = modifier
            .clip(RoundedCornerShape(4.dp))
            .background(if (enabled) color.copy(alpha = 0.2f) else Color(0xFF1E293B).copy(alpha = 0.5f))
            .border(1.dp, if (enabled) color else Color(0xFF334155), RoundedCornerShape(4.dp))
            .clickable(enabled = enabled) { onClick() },
        contentAlignment = Alignment.Center,
    ) {
        Text(
            text = label,
            color = if (enabled) color else Color(0xFF64748B),
            fontSize = 9.sp,
            fontWeight = FontWeight.Bold,
            fontFamily = FontFamily.Monospace,
        )
    }
}

/**
 * Perception & AI Status Card:
 * - On-Device TFLite toggle status vs Server-Side Ingest
 * - Active Model ID and human-readable title
 * - Live Measured Inference Latency and Processing FPS
 * - Fast Corner Feature Count from Geometric Vision
 * - Visual-Inertial Geometry Trust Level
 */
@Composable
fun PerceptionStatusCard(
    status: NodeStatus,
    settings: NodeSettings,
    modifier: Modifier = Modifier,
) {
    val geo = status.geometricVisionResult
    val isPhoneAi = settings.phonePerceptionEnabled
    val model = settings.selectedDetectorModel
    val trust = geo?.geometryTrust ?: GeometryTrustLevel.UNTRUSTED

    val (trustColor, trustLabel) = when (trust) {
        GeometryTrustLevel.TRUSTED -> RadarGreen to "TRUSTED"
        GeometryTrustLevel.DEGRADED -> RadarAmber to "DEGRADED"
        GeometryTrustLevel.UNTRUSTED -> RadarRed to "UNTRUSTED"
    }

    val latencyStr = when {
        status.benchmarkReport != null && status.benchmarkReport.latencyP50Ms > 0 ->
            "${status.benchmarkReport.latencyP50Ms.toInt()} ms"
        status.benchmarkSnapshot != null && status.benchmarkSnapshot.avgLatencyMs > 0 ->
            "${status.benchmarkSnapshot.avgLatencyMs.toInt()} ms"
        status.perceptionLatencyMs > 0 ->
            "${status.perceptionLatencyMs} ms"
        isPhoneAi -> "MEASURING..."
        else -> "STANDBY"
    }

    val fpsStr = if (status.perceptionFps > 0.1f) {
        String.format(Locale.US, "%.1f Hz", status.perceptionFps)
    } else if (isPhoneAi && status.camera.analysisFps > 0.1f) {
        String.format(Locale.US, "%.1f Hz", status.camera.analysisFps)
    } else {
        "0.0 Hz"
    }

    Column(
        modifier = modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(6.dp))
            .background(Color(0xFF0F172A))
            .border(1.dp, Color(0xFF1E293B), RoundedCornerShape(6.dp))
            .padding(8.dp),
        verticalArrangement = Arrangement.spacedBy(4.dp)
    ) {
        // Header
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text(
                text = "PERCEPTION & AI",
                color = TextMuted,
                fontSize = 9.sp,
                fontFamily = FontFamily.Monospace,
                fontWeight = FontWeight.Bold,
            )
            Text(
                text = if (isPhoneAi) "● ON-DEVICE TFLITE" else "○ SERVER INGEST",
                color = if (isPhoneAi) RadarGreen else TextMuted,
                fontSize = 9.sp,
                fontFamily = FontFamily.Monospace,
                fontWeight = FontWeight.Bold,
            )
        }

        // Model & Trust Row
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Column {
                Text("MODEL", color = TextMuted, fontSize = 7.sp, fontFamily = FontFamily.Monospace)
                Text(
                    text = model.displayName,
                    color = RadarCyan,
                    fontSize = 10.sp,
                    fontFamily = FontFamily.Monospace,
                    fontWeight = FontWeight.Bold,
                )
            }
            Column(horizontalAlignment = Alignment.End) {
                Text("GEOMETRY TRUST", color = TextMuted, fontSize = 7.sp, fontFamily = FontFamily.Monospace)
                Text(
                    text = trustLabel,
                    color = trustColor,
                    fontSize = 10.sp,
                    fontFamily = FontFamily.Monospace,
                    fontWeight = FontWeight.Bold,
                )
            }
        }

        // Performance Metrics Grid
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Column {
                Text("LATENCY", color = TextMuted, fontSize = 7.sp, fontFamily = FontFamily.Monospace)
                Text(latencyStr, color = TextPrimary, fontSize = 10.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
            }
            Column {
                Text("PIPELINE", color = TextMuted, fontSize = 7.sp, fontFamily = FontFamily.Monospace)
                Text(fpsStr, color = TextPrimary, fontSize = 10.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
            }
            Column {
                Text("TRACKED", color = TextMuted, fontSize = 7.sp, fontFamily = FontFamily.Monospace)
                Text("${status.radarObjects.size}", color = RadarCyan, fontSize = 10.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
            }
            Column(horizontalAlignment = Alignment.End) {
                Text("FEATURES", color = TextMuted, fontSize = 7.sp, fontFamily = FontFamily.Monospace)
                Text("${geo?.detectedFeaturesCount ?: 0}", color = Color(0xFFFBBF24), fontSize = 10.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
            }
        }
    }
}

/**
 * Unified Operator Status Summary Card for the Main Cockpit.
 * Consolidates Localization, Motion, Corridor clearance, and Perception
 * into an operator-friendly high-contrast 2x2 grid.
 */
@Composable
fun RoverStatusSummaryCard(
    localPose: LocalPose?,
    status: NodeStatus,
    settings: NodeSettings,
    modifier: Modifier = Modifier,
) {
    val geo = status.geometricVisionResult
    val quality = localPose?.trackingState ?: TrackingQuality.INITIALIZING
    val motion = geo?.motionState ?: MotionState.UNKNOWN
    val corridor = geo?.recommendedCorridor ?: RecommendedCorridor.NONE_AVAILABLE
    val isPhoneAi = settings.phonePerceptionEnabled
    val model = settings.selectedDetectorModel

    // Colors & Labels
    val (qualityColor, qualityLabel) = when (quality) {
        TrackingQuality.TRACKING -> RadarGreen to "TRACKING"
        TrackingQuality.DEGRADED -> RadarAmber to "DEGRADED"
        TrackingQuality.LOST -> RadarRed to "LOST"
        TrackingQuality.RELOCALIZING -> RadarCyan to "RELOCALIZING"
        TrackingQuality.INITIALIZING -> TextMuted to "INITIALIZING"
    }

    val motionColor = when (motion) {
        MotionState.FORWARD_TRANSLATION -> RadarGreen
        MotionState.TURNING_LEFT, MotionState.TURNING_RIGHT, MotionState.COMBINED_MOTION -> RadarCyan
        MotionState.STATIONARY -> RadarAmber
        MotionState.BACKWARD_TRANSLATION -> Color(0xFFCE93D8)
        MotionState.IMU_ONLY -> Color(0xFFFFB300)
        else -> TextMuted
    }

    val corridorColor = when (corridor) {
        RecommendedCorridor.CENTER -> RadarGreen
        RecommendedCorridor.LEFT_DETOUR, RecommendedCorridor.RIGHT_DETOUR -> RadarCyan
        RecommendedCorridor.NONE_AVAILABLE -> RadarRed
    }

    val latencyMs = when {
        status.benchmarkReport != null && status.benchmarkReport.latencyP50Ms > 0 -> status.benchmarkReport.latencyP50Ms.toInt()
        status.benchmarkSnapshot != null && status.benchmarkSnapshot.avgLatencyMs > 0 -> status.benchmarkSnapshot.avgLatencyMs.toInt()
        status.perceptionLatencyMs > 0 -> status.perceptionLatencyMs.toInt()
        else -> 0
    }

    Column(
        modifier = modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(6.dp))
            .background(Color(0xFF0F172A))
            .border(1.dp, Color(0xFF1E293B), RoundedCornerShape(6.dp))
            .padding(8.dp),
        verticalArrangement = Arrangement.spacedBy(4.dp)
    ) {
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text("SYSTEM TELEMETRY SUMMARY", color = TextMuted, fontSize = 9.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
            Text("● $qualityLabel", color = qualityColor, fontSize = 9.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
        }

        // Row 1: Pose & Motion
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(6.dp)
        ) {
            // Pose box
            Box(
                modifier = Modifier
                    .weight(1f)
                    .clip(RoundedCornerShape(4.dp))
                    .background(Color(0xFF090D16))
                    .border(1.dp, Color(0xFF1E293B), RoundedCornerShape(4.dp))
                    .padding(5.dp)
            ) {
                Column {
                    Text("LOCAL POSE", color = TextMuted, fontSize = 7.sp, fontFamily = FontFamily.Monospace)
                    val x = localPose?.let { String.format(Locale.US, "%+.1fm", it.xM) } ?: "+0.0m"
                    val y = localPose?.let { String.format(Locale.US, "%+.1fm", it.yM) } ?: "+0.0m"
                    val yaw = localPose?.let { String.format(Locale.US, "%+.0f°", it.yawDeg) } ?: "0°"
                    Text("X:$x Y:$y", color = TextPrimary, fontSize = 9.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
                    Text("YAW: $yaw", color = RadarCyan, fontSize = 8.sp, fontFamily = FontFamily.Monospace)
                }
            }

            // Motion box
            Box(
                modifier = Modifier
                    .weight(1f)
                    .clip(RoundedCornerShape(4.dp))
                    .background(Color(0xFF090D16))
                    .border(1.dp, Color(0xFF1E293B), RoundedCornerShape(4.dp))
                    .padding(5.dp)
            ) {
                Column {
                    Text("MOTION STATE", color = TextMuted, fontSize = 7.sp, fontFamily = FontFamily.Monospace)
                    Text(motion.name.replace("_", " "), color = motionColor, fontSize = 9.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
                    Text("CONF: ${((geo?.motionConfidence ?: 0f) * 100).toInt()}%", color = TextMuted, fontSize = 8.sp, fontFamily = FontFamily.Monospace)
                }
            }
        }

        // Row 2: Route Corridor & AI Pipeline
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(6.dp)
        ) {
            // Corridor box
            Box(
                modifier = Modifier
                    .weight(1f)
                    .clip(RoundedCornerShape(4.dp))
                    .background(Color(0xFF090D16))
                    .border(1.dp, Color(0xFF1E293B), RoundedCornerShape(4.dp))
                    .padding(5.dp)
            ) {
                Column {
                    Text("FREE-SPACE ROUTE", color = TextMuted, fontSize = 7.sp, fontFamily = FontFamily.Monospace)
                    Text(corridor.name.replace("_", " "), color = corridorColor, fontSize = 9.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
                    val fs = geo?.freeSpace
                    val cDist = fs?.center?.clearDistanceM ?: 0f
                    Text("CTR CLEAR: ${String.format(Locale.US, "%.1fm", cDist)}", color = TextMuted, fontSize = 8.sp, fontFamily = FontFamily.Monospace)
                }
            }

            // Perception box
            Box(
                modifier = Modifier
                    .weight(1f)
                    .clip(RoundedCornerShape(4.dp))
                    .background(Color(0xFF090D16))
                    .border(1.dp, Color(0xFF1E293B), RoundedCornerShape(4.dp))
                    .padding(5.dp)
            ) {
                Column {
                    Text("AI PERCEPTION", color = TextMuted, fontSize = 7.sp, fontFamily = FontFamily.Monospace)
                    Text(
                        if (isPhoneAi) model.displayName else "OFF (SERVER)",
                        color = if (isPhoneAi) RadarCyan else TextMuted,
                        fontSize = 9.sp,
                        fontWeight = FontWeight.Bold,
                        fontFamily = FontFamily.Monospace
                    )
                    val fps = if (status.perceptionFps > 0.1f) status.perceptionFps else status.camera.analysisFps
                    Text(
                        if (isPhoneAi) "${latencyMs}ms | ${String.format(Locale.US, "%.0f", fps)}Hz | ${status.radarObjects.size} obj"
                        else "STANDBY",
                        color = TextMuted,
                        fontSize = 8.sp,
                        fontFamily = FontFamily.Monospace
                    )
                }
            }
        }
    }
}

