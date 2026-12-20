package io.github.invinciblexray.andropi.ui.components

import io.github.invinciblexray.andropi.ui.theme.*
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.fusion.FreeSpaceClearance
import io.github.invinciblexray.andropi.ui.theme.AppWarning
import io.github.invinciblexray.andropi.ui.theme.AppPrimary
import io.github.invinciblexray.andropi.ui.theme.AppSuccess
import io.github.invinciblexray.andropi.ui.theme.RadarGridColor
import io.github.invinciblexray.andropi.ui.theme.AppDanger
import io.github.invinciblexray.andropi.ui.theme.TextMuted
import io.github.invinciblexray.andropi.nav.model.DistanceCertainty
import io.github.invinciblexray.andropi.nav.model.WorldObject
import io.github.invinciblexray.andropi.vision.GeometricVisionResult
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.MotionState
import io.github.invinciblexray.andropi.vision.RecommendedCorridor
import io.github.invinciblexray.andropi.vision.SectorRisk
import io.github.invinciblexray.andropi.vision.VisualImuConsistency
import java.util.Locale

/**
 * Real-time Camera + Phone IMU Visual-Inertial Motion & Geometric Free-Space Panel.
 *
 * Directly replaces legacy synthetic PPI radar. All displayed metrics are derived
 * from real physical IMU telemetry and on-device geometric optical flow tracking:
 * - Deterministic macroscopic Motion State classification
 * - Cross-sensor Visual / IMU Consistency
 * - Kinematic rates: Gyro yaw rate, tilt (pitch/roll), linear acceleration
 * - Sparse feature tracking & RANSAC geometric consensus inliers
 * - Geometric Free-Space 3-Corridor traversability & detour recommendations
 * - Scene Geometry Trustworthiness level
 * - Contextual Semantic Radar layer (Phase 6C)
 */
@Composable
fun VisualInertialMotionView(
    result: GeometricVisionResult?,
    imuReading: ImuReading?,
    fps: Float,
    latencyMs: Long,
    semanticObjects: List<WorldObject> = emptyList(),
    modifier: Modifier = Modifier,
) {
    val state = result?.motionState ?: MotionState.UNKNOWN
    val consistency = result?.consistency ?: VisualImuConsistency.INSUFFICIENT_DATA
    val confidence = result?.motionConfidence ?: 0.0f
    val inlierCount = result?.inlierCount ?: 0
    val detectedCount = result?.detectedFeaturesCount ?: 0
    val trackedCount = result?.trackedFeaturesCount ?: 0
    val yawRate = result?.rotationalDps ?: (imuReading?.yawRateDps ?: 0.0f)
    val pitch = imuReading?.pitchDeg ?: 0.0f
    val roll = imuReading?.rollDeg ?: 0.0f
    val freeSpace = result?.freeSpace
    val geometryTrust = result?.geometryTrust ?: GeometryTrustLevel.UNTRUSTED
    val recommendedCorridor = result?.recommendedCorridor ?: RecommendedCorridor.NONE_AVAILABLE

    val stateColor = when (state) {
        MotionState.FORWARD_TRANSLATION -> AppSuccess
        MotionState.TURNING_LEFT, MotionState.TURNING_RIGHT -> AppPrimary
        MotionState.COMBINED_MOTION -> AppPrimary
        MotionState.STATIONARY -> AppWarning
        MotionState.IMU_ONLY -> AppWarning
        MotionState.VISUAL_TRACKING_LOST, MotionState.UNKNOWN -> AppDanger
        MotionState.BACKWARD_TRANSLATION -> AppAccent
    }

    val consistencyColor = when (consistency) {
        VisualImuConsistency.CONSISTENT -> AppSuccess
        VisualImuConsistency.PARTIALLY_CONSISTENT -> AppWarning
        VisualImuConsistency.CONFLICTING -> AppDanger
        VisualImuConsistency.INSUFFICIENT_DATA -> TextMuted
    }

    val trustColor = when (geometryTrust) {
        GeometryTrustLevel.TRUSTED -> AppSuccess
        GeometryTrustLevel.DEGRADED -> AppWarning
        GeometryTrustLevel.UNTRUSTED -> AppDanger
    }

    Box(
        modifier = modifier
            .background(AppBackground)
            .border(1.dp, RadarGridColor.copy(alpha = 0.5f))
            .padding(10.dp)
    ) {
        Column(
            modifier = Modifier
                .fillMaxSize()
                .verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(8.dp)
        ) {
            // 1. Header Bar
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
                            .background(if (result != null) AppSuccess else AppDanger)
                    )
                    Spacer(modifier = Modifier.width(6.dp))
                    Text(
                        text = "ENGINEERING DIAGNOSTICS",
                        color = Color.White,
                        fontSize = TextSize.Small,
                        fontWeight = FontWeight.Bold,
                        fontFamily = FontFamily.Monospace,
                        letterSpacing = 1.sp,
                    )
                }
                Text(
                    text = "${String.format(Locale.US, "%.1f", fps)} FPS | ${latencyMs}ms",
                    color = TextMuted,
                    fontSize = TextSize.Small,
                    fontFamily = FontFamily.Monospace,
                )
            }

            // 2. Hero Motion State Card
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .clip(RoundedCornerShape(6.dp))
                    .background(AppSurface)
                    .border(1.dp, stateColor.copy(alpha = 0.7f), RoundedCornerShape(6.dp))
                    .padding(8.dp)
            ) {
                Column {
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.SpaceBetween,
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        Text(
                            text = "ESTIMATED STATE",
                            color = TextMuted,
                            fontSize = TextSize.Caption,
                            fontFamily = FontFamily.Monospace,
                        )
                        Text(
                            text = "${(confidence * 100).toInt()}% CONFIDENCE",
                            color = stateColor,
                            fontSize = TextSize.Small,
                            fontWeight = FontWeight.Bold,
                            fontFamily = FontFamily.Monospace,
                        )
                    }
                    Spacer(modifier = Modifier.height(4.dp))
                    Text(
                        text = state.name.replace("_", " "),
                        color = stateColor,
                        fontSize = TextSize.Title,
                        fontWeight = FontWeight.Black,
                        fontFamily = FontFamily.Monospace,
                    )
                    Spacer(modifier = Modifier.height(4.dp))
                    LinearProgressIndicator(
                        progress = { confidence },
                        modifier = Modifier
                            .fillMaxWidth()
                            .height(4.dp)
                            .clip(RoundedCornerShape(2.dp)),
                        color = stateColor,
                        trackColor = AppSurfaceHigh,
                    )
                }
            }

            // 3. Sensor Consistency & Geometry Trust Chips
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                Box(
                    modifier = Modifier
                        .weight(1f)
                        .clip(RoundedCornerShape(4.dp))
                        .background(AppSurface)
                        .border(1.dp, consistencyColor.copy(alpha = 0.4f), RoundedCornerShape(4.dp))
                        .padding(6.dp)
                ) {
                    Column {
                        Text(
                            text = "CAM/IMU SYNC",
                            color = TextMuted,
                            fontSize = TextSize.Caption,
                            fontFamily = FontFamily.Monospace,
                        )
                        Spacer(modifier = Modifier.height(2.dp))
                        Text(
                            text = consistency.name.replace("_", " "),
                            color = consistencyColor,
                            fontSize = TextSize.Small,
                            fontWeight = FontWeight.Bold,
                            fontFamily = FontFamily.Monospace,
                        )
                    }
                }

                Box(
                    modifier = Modifier
                        .weight(1f)
                        .clip(RoundedCornerShape(4.dp))
                        .background(AppSurface)
                        .border(1.dp, trustColor.copy(alpha = 0.4f), RoundedCornerShape(4.dp))
                        .padding(6.dp)
                ) {
                    Column {
                        Text(
                            text = "GEOMETRY TRUST",
                            color = TextMuted,
                            fontSize = TextSize.Caption,
                            fontFamily = FontFamily.Monospace,
                        )
                        Spacer(modifier = Modifier.height(2.dp))
                        Text(
                            text = geometryTrust.name,
                            color = trustColor,
                            fontSize = TextSize.Small,
                            fontWeight = FontWeight.Bold,
                            fontFamily = FontFamily.Monospace,
                        )
                    }
                }
            }

            // 4. Kinematics Grid (Gyro & Feature Inliers)
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                Box(
                    modifier = Modifier
                        .weight(1f)
                        .clip(RoundedCornerShape(4.dp))
                        .background(AppSurface)
                        .padding(6.dp)
                ) {
                    Column {
                        Text(
                            text = "GYRO / TILT",
                            color = TextMuted,
                            fontSize = TextSize.Caption,
                            fontFamily = FontFamily.Monospace,
                        )
                        Spacer(modifier = Modifier.height(2.dp))
                        Text(
                            text = "${String.format(Locale.US, "%+.0f", yawRate)}°/s | ${pitch.toInt()}°",
                            color = Color.White,
                            fontSize = TextSize.Small,
                            fontWeight = FontWeight.SemiBold,
                            fontFamily = FontFamily.Monospace,
                        )
                    }
                }

                Box(
                    modifier = Modifier
                        .weight(1f)
                        .clip(RoundedCornerShape(4.dp))
                        .background(AppSurface)
                        .padding(6.dp)
                ) {
                    Column {
                        Text(
                            text = "RANSAC INLIERS",
                            color = TextMuted,
                            fontSize = TextSize.Caption,
                            fontFamily = FontFamily.Monospace,
                        )
                        Spacer(modifier = Modifier.height(2.dp))
                        Text(
                            text = "$inlierCount / $trackedCount ($detectedCount)",
                            color = if (inlierCount >= 10) AppSuccess else AppDanger,
                            fontSize = TextSize.Small,
                            fontWeight = FontWeight.SemiBold,
                            fontFamily = FontFamily.Monospace,
                        )
                    }
                }
            }

            // 5. Phase 4: Free-Space Traversability & Recommended Route
            if (freeSpace != null) {
                val detourColor = when (recommendedCorridor) {
                    RecommendedCorridor.CENTER -> AppSuccess
                    RecommendedCorridor.LEFT_DETOUR, RecommendedCorridor.RIGHT_DETOUR -> AppPrimary
                    RecommendedCorridor.CENTER_CREEP -> AppWarning
                    RecommendedCorridor.NONE_AVAILABLE -> AppDanger
                }

                Column(
                    modifier = Modifier
                        .fillMaxWidth()
                        .clip(RoundedCornerShape(4.dp))
                        .background(AppSurface)
                        .border(1.dp, detourColor.copy(alpha = 0.5f), RoundedCornerShape(4.dp))
                        .padding(6.dp)
                ) {
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.SpaceBetween,
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        Text(
                            text = "TRAVERSABLE ROUTE",
                            color = TextMuted,
                            fontSize = TextSize.Caption,
                            fontFamily = FontFamily.Monospace,
                        )
                        Text(
                            text = recommendedCorridor.name.replace("_", " "),
                            color = detourColor,
                            fontSize = TextSize.Caption,
                            fontWeight = FontWeight.Bold,
                            fontFamily = FontFamily.Monospace,
                        )
                    }
                    Spacer(modifier = Modifier.height(4.dp))
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.spacedBy(4.dp),
                    ) {
                        CorridorClearanceBar(
                            label = "L",
                            distM = freeSpace.left.clearDistanceM,
                            clearance = freeSpace.left.clearance,
                            modifier = Modifier.weight(1f),
                        )
                        CorridorClearanceBar(
                            label = "CTR",
                            distM = freeSpace.center.clearDistanceM,
                            clearance = freeSpace.center.clearance,
                            modifier = Modifier.weight(1.4f),
                        )
                        CorridorClearanceBar(
                            label = "R",
                            distM = freeSpace.right.clearDistanceM,
                            clearance = freeSpace.right.clearance,
                            modifier = Modifier.weight(1f),
                        )
                    }
                }
            }

            // 6. Regional Time-To-Collision
            val ttc = result?.ttcResult
            if (ttc != null) {
                Column(
                    modifier = Modifier
                        .fillMaxWidth()
                        .clip(RoundedCornerShape(4.dp))
                        .background(AppSurface)
                        .padding(6.dp)
                ) {
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.SpaceBetween,
                    ) {
                        Text(
                            text = "COLLISION CORRIDORS (TTC)",
                            color = TextMuted,
                            fontSize = TextSize.Caption,
                            fontFamily = FontFamily.Monospace,
                        )
                        val minTtc = ttc.minTtcSec
                        Text(
                            text = if (minTtc != null) "${String.format(Locale.US, "%.1f", minTtc)}s" else "CLEAR",
                            color = if (ttc.overallRisk == SectorRisk.CRITICAL) AppDanger else AppSuccess,
                            fontSize = TextSize.Caption,
                            fontWeight = FontWeight.Bold,
                            fontFamily = FontFamily.Monospace,
                        )
                    }
                    Spacer(modifier = Modifier.height(4.dp))
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.spacedBy(4.dp),
                    ) {
                        SectorRiskBar(label = "L", risk = ttc.left.risk, modifier = Modifier.weight(1f))
                        SectorRiskBar(label = "CTR", risk = ttc.center.risk, modifier = Modifier.weight(1.5f))
                        SectorRiskBar(label = "R", risk = ttc.right.risk, modifier = Modifier.weight(1f))
                    }
                }
            }

            // 6. Phase 5: Visual-Inertial Localization & Local Mapping HUD
            val localPose = result?.localPose
            val mapState = result?.mapState
            if (localPose != null) {
                val trackingColor = when (localPose.trackingState) {
                    io.github.invinciblexray.andropi.localization.TrackingQuality.TRACKING -> AppSuccess
                    io.github.invinciblexray.andropi.localization.TrackingQuality.DEGRADED -> AppWarning
                    io.github.invinciblexray.andropi.localization.TrackingQuality.LOST -> AppDanger
                    io.github.invinciblexray.andropi.localization.TrackingQuality.RELOCALIZING -> AppPrimary
                    io.github.invinciblexray.andropi.localization.TrackingQuality.INITIALIZING -> TextMuted
                }

                Column(
                    modifier = Modifier
                        .fillMaxWidth()
                        .clip(RoundedCornerShape(6.dp))
                        .background(AppSurface)
                        .border(1.dp, trackingColor.copy(alpha = 0.5f), RoundedCornerShape(6.dp))
                        .padding(8.dp)
                ) {
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.SpaceBetween,
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        Text(
                            text = "LOCAL POSE (START ORIGIN)",
                            color = TextMuted,
                            fontSize = TextSize.Caption,
                            fontWeight = FontWeight.Bold,
                            fontFamily = FontFamily.Monospace,
                        )
                        Text(
                            text = "[${localPose.trackingState.name}]",
                            color = trackingColor,
                            fontSize = TextSize.Caption,
                            fontWeight = FontWeight.Bold,
                            fontFamily = FontFamily.Monospace,
                        )
                    }
                    Spacer(modifier = Modifier.height(4.dp))
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.SpaceBetween,
                    ) {
                        Text(
                            text = "X: ${String.format(Locale.US, "%+.2f", localPose.xM)}m",
                            color = Color.White,
                            fontSize = TextSize.Small,
                            fontWeight = FontWeight.SemiBold,
                            fontFamily = FontFamily.Monospace,
                        )
                        Text(
                            text = "Y: ${String.format(Locale.US, "%+.2f", localPose.yM)}m",
                            color = Color.White,
                            fontSize = TextSize.Small,
                            fontWeight = FontWeight.SemiBold,
                            fontFamily = FontFamily.Monospace,
                        )
                        Text(
                            text = "HDG: ${String.format(Locale.US, "%+.1f", localPose.yawDeg)}°",
                            color = AppPrimary,
                            fontSize = TextSize.Small,
                            fontWeight = FontWeight.SemiBold,
                            fontFamily = FontFamily.Monospace,
                        )
                    }
                    if (mapState != null) {
                        Spacer(modifier = Modifier.height(4.dp))
                        Row(
                            modifier = Modifier.fillMaxWidth(),
                            horizontalArrangement = Arrangement.SpaceBetween,
                        ) {
                            Text(
                                text = "MAP: ${mapState.keyframesCount} KF | ${mapState.activeLandmarksCount} LM",
                                color = TextMuted,
                                fontSize = TextSize.Caption,
                                fontFamily = FontFamily.Monospace,
                            )
                            Text(
                                text = "OCC: ${mapState.occupiedCellsCount} | FREE: ${mapState.freeCellsCount}",
                                color = TextMuted,
                                fontSize = TextSize.Caption,
                                fontFamily = FontFamily.Monospace,
                            )
                        }
                    }
                }
            }

            // 7. Semantic Object Radar Card (Phase 6C)
            SemanticRadarCard(semanticObjects = semanticObjects)

            // 8. Diagnostics Footer
            if (result != null) {
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.SpaceBetween,
                ) {
                    Text(
                        text = "FOE: (${result.foeX.toInt()}, ${result.foeY.toInt()})",
                        color = TextMuted,
                        fontSize = TextSize.Caption,
                        fontFamily = FontFamily.Monospace,
                    )
                    Text(
                        text = if (result.isDivergent) "RADIAL EXPANSION" else "FLOW CONTRACTION",
                        color = if (result.isDivergent) AppSuccess else TextMuted,
                        fontSize = TextSize.Caption,
                        fontFamily = FontFamily.Monospace,
                    )
                }
            }
        }
    }
}

@Composable
private fun CorridorClearanceBar(
    label: String,
    distM: Float,
    clearance: FreeSpaceClearance,
    modifier: Modifier = Modifier,
) {
    val (color, text) = when (clearance) {
        FreeSpaceClearance.CLEAR_WITH_CONFIDENCE -> AppSuccess to String.format(Locale.US, "%.1fm", distM)
        FreeSpaceClearance.BLOCKED -> AppDanger to "BLOCKED"
        FreeSpaceClearance.CONFLICTING -> AppWarning to "CONF"
        FreeSpaceClearance.UNKNOWN -> TextMuted to "UNK"
    }

    Box(
        modifier = modifier
            .clip(RoundedCornerShape(3.dp))
            .background(color.copy(alpha = 0.2f))
            .border(1.dp, color.copy(alpha = 0.6f), RoundedCornerShape(3.dp))
            .padding(vertical = 3.dp),
        contentAlignment = Alignment.Center,
    ) {
        Text(
            text = "$label: $text",
            color = color,
            fontSize = TextSize.Caption,
            fontWeight = FontWeight.Bold,
            fontFamily = FontFamily.Monospace,
        )
    }
}

/**
 * Renders contextual tracked semantic objects from [NavigationWorldModel.semanticObjects].
 * Displays active target count, IDs, labels, distance certainty, bearing, coordinates, and threat level.
 */
@Composable
fun SemanticRadarCard(
    semanticObjects: List<WorldObject>,
    modifier: Modifier = Modifier,
) {
    Box(
        modifier = modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(6.dp))
            .background(AppSurface)
            .border(1.dp, AppSurfaceHigh, RoundedCornerShape(6.dp))
            .padding(8.dp)
    ) {
        Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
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
                            .background(if (semanticObjects.isNotEmpty()) AppAccent else TextMuted)
                    )
                    Spacer(modifier = Modifier.width(6.dp))
                    Text(
                        text = "SEMANTIC RADAR",
                        color = Color.White,
                        fontSize = TextSize.Small,
                        fontWeight = FontWeight.Bold,
                        fontFamily = FontFamily.Monospace,
                        letterSpacing = 0.5.sp,
                    )
                }
                Text(
                    text = "${semanticObjects.size} TARGETS",
                    color = if (semanticObjects.isNotEmpty()) AppAccent else TextMuted,
                    fontSize = TextSize.Caption,
                    fontWeight = FontWeight.Bold,
                    fontFamily = FontFamily.Monospace,
                )
            }

            if (semanticObjects.isEmpty()) {
                Box(
                    modifier = Modifier
                        .fillMaxWidth()
                        .padding(vertical = 8.dp),
                    contentAlignment = Alignment.Center,
                ) {
                    Text(
                        text = "NO SEMANTIC OBJECTS DETECTED",
                        color = TextMuted,
                        fontSize = TextSize.Caption,
                        fontFamily = FontFamily.Monospace,
                    )
                }
            } else {
                semanticObjects.forEach { obj ->
                    SemanticObjectPill(obj = obj)
                }
            }
        }
    }
}

@Composable
private fun SemanticObjectPill(obj: WorldObject) {
    val threatColor = when {
        obj.threatScore >= 0.7f -> AppDanger
        obj.threatScore >= 0.35f -> AppWarning
        else -> AppPrimary
    }

    Box(
        modifier = Modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(4.dp))
            .background(AppSurface)
            .border(1.dp, threatColor.copy(alpha = 0.4f), RoundedCornerShape(4.dp))
            .padding(6.dp)
    ) {
        Column(verticalArrangement = Arrangement.spacedBy(3.dp)) {
            // Line 1: ID, Label, Coasting Badge, Threat
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Row(verticalAlignment = Alignment.CenterVertically) {
                    Text(
                        text = "#${obj.trackId} ${obj.label.uppercase(Locale.US)}",
                        color = Color.White,
                        fontSize = TextSize.Small,
                        fontWeight = FontWeight.Bold,
                        fontFamily = FontFamily.Monospace,
                    )
                    if (obj.isCoasting) {
                        Spacer(modifier = Modifier.width(4.dp))
                        Box(
                            modifier = Modifier
                                .clip(RoundedCornerShape(2.dp))
                                .background(AppWarning.copy(alpha = 0.2f))
                                .border(1.dp, AppWarning.copy(alpha = 0.5f), RoundedCornerShape(2.dp))
                                .padding(horizontal = 4.dp, vertical = 1.dp)
                        ) {
                            Text(
                                text = "COASTING",
                                color = AppWarning,
                                fontSize = TextSize.Caption,
                                fontWeight = FontWeight.Bold,
                                fontFamily = FontFamily.Monospace,
                            )
                        }
                    }
                }

                Text(
                    text = "${(obj.threatScore * 100).toInt()}% THREAT",
                    color = threatColor,
                    fontSize = TextSize.Caption,
                    fontWeight = FontWeight.Bold,
                    fontFamily = FontFamily.Monospace,
                )
            }

            // Line 2: Distance Certainty & Bearing
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                val distanceText = if (obj.distanceCertainty == DistanceCertainty.ESTIMATED_PRIOR &&
                    obj.roverDistanceM != null && obj.roverDistanceM.isFinite() && obj.roverDistanceM > 0f) {
                    "Estimated ${String.format(Locale.US, "%.1fm", obj.roverDistanceM)}"
                } else {
                    "Distance: Unknown"
                }

                val distanceColor = if (obj.distanceCertainty == DistanceCertainty.ESTIMATED_PRIOR) {
                    AppSuccess
                } else {
                    TextMuted
                }

                Text(
                    text = distanceText,
                    color = distanceColor,
                    fontSize = TextSize.Caption,
                    fontWeight = FontWeight.SemiBold,
                    fontFamily = FontFamily.Monospace,
                )

                val bearingSign = if (obj.roverBearingDeg >= 0) "+" else ""
                Text(
                    text = "BRG: $bearingSign${String.format(Locale.US, "%.1f°", obj.roverBearingDeg)}",
                    color = AppPrimary,
                    fontSize = TextSize.Caption,
                    fontFamily = FontFamily.Monospace,
                )
            }

            // Line 3: Body Coordinates (X forward, Y lateral) if available
            if (obj.roverXM != null && obj.roverYM != null && obj.roverXM.isFinite() && obj.roverYM.isFinite()) {
                val xSign = if (obj.roverXM >= 0) "+" else ""
                val ySign = if (obj.roverYM >= 0) "+" else ""
                Text(
                    text = "BODY: X: $xSign${String.format(Locale.US, "%.1fm", obj.roverXM)} | Y: $ySign${String.format(Locale.US, "%.1fm", obj.roverYM)}",
                    color = TextMuted,
                    fontSize = TextSize.Caption,
                    fontFamily = FontFamily.Monospace,
                )
            }
        }
    }
}


@Composable
private fun SectorRiskBar(label: String, risk: SectorRisk, modifier: Modifier = Modifier) {
    val (color, text) = when (risk) {
        SectorRisk.SAFE -> AppSuccess to "SAFE"
        SectorRisk.CAUTION -> AppPrimary to "CAUTION"
        SectorRisk.WARNING -> AppWarning to "WARN"
        SectorRisk.CRITICAL -> AppDanger to "CRIT"
    }

    Box(
        modifier = modifier
            .clip(RoundedCornerShape(3.dp))
            .background(color.copy(alpha = 0.2f))
            .border(1.dp, color.copy(alpha = 0.6f), RoundedCornerShape(3.dp))
            .padding(vertical = 3.dp),
        contentAlignment = Alignment.Center,
    ) {
        Text(
            text = "$label: $text",
            color = color,
            fontSize = TextSize.Caption,
            fontWeight = FontWeight.Bold,
            fontFamily = FontFamily.Monospace,
        )
    }
}

