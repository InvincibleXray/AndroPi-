package io.github.invinciblexray.andropi.ui.components

import androidx.compose.ui.unit.IntSize
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.foundation.layout.sizeIn
import androidx.compose.foundation.layout.Column
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.LocationSearching
import androidx.compose.material.icons.filled.MyLocation
import androidx.compose.material.icons.filled.RestartAlt
import androidx.compose.material.icons.filled.Videocam
import androidx.compose.material.icons.filled.VideocamOff
import androidx.compose.material.icons.filled.ZoomIn
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import io.github.invinciblexray.andropi.ui.theme.*
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.nativeCanvas
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.drawscope.rotate
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import io.github.invinciblexray.andropi.localization.Landmark
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.Keyframe
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.model.DistanceCertainty
import io.github.invinciblexray.andropi.nav.model.WorldObject
import io.github.invinciblexray.andropi.ui.theme.MapAxisColor
import io.github.invinciblexray.andropi.ui.theme.MapBgColor
import io.github.invinciblexray.andropi.ui.theme.MapFreeColor
import io.github.invinciblexray.andropi.ui.theme.MapGridLineColor
import io.github.invinciblexray.andropi.ui.theme.MapLandmarkColor
import io.github.invinciblexray.andropi.ui.theme.MapOccupiedColor
import io.github.invinciblexray.andropi.ui.theme.MapRoverColor
import io.github.invinciblexray.andropi.ui.theme.AppWarning
import io.github.invinciblexray.andropi.ui.theme.AppPrimary
import io.github.invinciblexray.andropi.ui.theme.AppDanger
import io.github.invinciblexray.andropi.ui.theme.TextMuted
import io.github.invinciblexray.andropi.ui.theme.TextPrimary
import java.util.Locale
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.roundToInt
import kotlin.math.sin

private fun mapM(cells: Int, cellM: Float) = (cells * cellM).roundToInt()

/**
 * Tactical 2D Local Spatial Map Display.
 *
 * Visualizes the real Phase 5 [LocalSpatialMap] and [LocalPose] without mock or decorative data:
 * - Spatial grid cells (0.10 m), 6 m x 6 m of them on the screen at zoom 1
 * - True occupancy classification: OCCUPIED (solid obstacle), FREE (clear ground), UNCERTAIN (unknown)
 * - Salient visual-inertial landmarks and historical keyframe origins
 * - Real-time Rover pose arrow and heading beam anchored to start origin
 * - Center-on-Rover vs Fixed-Origin viewport toggles
 * - High performance: zero object allocation in hot draw loop, suitable for Redmi 6A
 * - Contextual Semantic Objects Overlay (Phase 6C)
 */
@Composable
fun LocalMapView(
    spatialMap: LocalSpatialMap,
    localPose: LocalPose,
    landmarks: List<Landmark>,
    keyframes: List<Keyframe>,
    activeGoal: io.github.invinciblexray.andropi.nav.model.LocalGoal? = null,
    activePath: io.github.invinciblexray.andropi.nav.planner.PlannedPath? = null,
    semanticObjects: List<WorldObject> = emptyList(),
    things: List<io.github.invinciblexray.andropi.mapping.ThingMemory.Thing> = emptyList(),
    centerOnRover: Boolean = true,
    zoom: Float = 1.0f,
    onToggleCenter: () -> Unit = {},
    onCycleZoom: () -> Unit = {},
    onResetRequest: () -> Unit = {},
    onSetGoal: ((Float, Float) -> Unit)? = null,
    showPip: Boolean = false,
    onTogglePip: () -> Unit = {},
    modifier: Modifier = Modifier,
) {
    var selectedCellInfo by remember { mutableStateOf<String?>(null) }
    val thingPaint = remember {
        android.graphics.Paint().apply {
            color = android.graphics.Color.WHITE
            textSize = 22f
            isAntiAlias = true
        }
    }

    // The detector must outlive recomposition: restarting it for every camera picture cancels taps in progress.
    val currentOnTap by rememberUpdatedState<(Offset, IntSize) -> Unit> { tapOffset, size ->
            val canvasW = size.width.toFloat()
            val canvasH = size.height.toFloat()
            val viewSizeM = 6.0f / zoom
            val scalePxPerM = min(canvasW, canvasH) / viewSizeM

            val centerXM = if (centerOnRover) localPose.xM else 0.0f
            val centerYM = if (centerOnRover) localPose.yM else 0.0f

            val dxPx = tapOffset.x - (canvasW * 0.5f)
            val dyPx = tapOffset.y - (canvasH * 0.5f)

            val tapYM = centerYM - (dxPx / scalePxPerM)
            val tapXM = centerXM - (dyPx / scalePxPerM)

            if (onSetGoal != null) {
                onSetGoal(tapXM, tapYM)
                selectedCellInfo = null // the snackbar says whether the goal was accepted
            } else {
                // Check if tapped near a semantic object
                val tappedObj = semanticObjects.firstOrNull { obj ->
                    val objMapX = obj.mapXM
                    val objMapY = obj.mapYM
                    if (objMapX != null && objMapY != null && obj.distanceCertainty != DistanceCertainty.UNKNOWN) {
                        hypot((objMapX - tapXM).toDouble(), (objMapY - tapYM).toDouble()).toFloat() < 0.4f
                    } else false
                }

                if (tappedObj != null) {
                    val dStr = if (tappedObj.roverDistanceM != null && tappedObj.distanceCertainty == DistanceCertainty.ESTIMATED_PRIOR) {
                        String.format(Locale.US, "%.1fm", tappedObj.roverDistanceM)
                    } else {
                        "UNK"
                    }
                    selectedCellInfo = "TARGET #${tappedObj.trackId} [${tappedObj.label.uppercase(Locale.US)}] • dist=$dStr • threat=${(tappedObj.threatScore * 100).toInt()}%"
                } else {
                    val gx = ((tapXM / spatialMap.resolutionM) + (spatialMap.gridWidth / 2)).toInt()
                    val gy = ((tapYM / spatialMap.resolutionM) + (spatialMap.gridHeight / 2)).toInt()

                    if (gx in 0 until spatialMap.gridWidth && gy in 0 until spatialMap.gridHeight) {
                        val cell = spatialMap.cells[gx][gy]
                        val stateName = cell.state.name
                        val confInt = (cell.confidence * 100).toInt()
                        selectedCellInfo = "CELL [$gx,$gy] ${String.format(Locale.US, "X:%+.2fm Y:%+.2fm", cell.mapXM, cell.mapYM)} • $stateName ($confInt%)"
                    } else {
                        selectedCellInfo = null
                    }
                }
            }
    }

    Box(
        modifier = modifier
            .clip(RoundedCornerShape(8.dp))
            .background(MapBgColor)
            .border(1.dp, AppSurfaceHigh, RoundedCornerShape(8.dp))
    ) {
        // Main 2D Tactical Canvas
        Canvas(
            modifier = Modifier
                .fillMaxSize()
                .pointerInput(Unit) { detectTapGestures { currentOnTap(it, size) } }
        ) {
            val canvasW = size.width
            val canvasH = size.height
            val viewSizeM = 6.0f / zoom
            val scalePxPerM = min(canvasW, canvasH) / viewSizeM

            val originScreenX = canvasW * 0.5f
            val originScreenY = canvasH * 0.5f

            val focusXM = if (centerOnRover) localPose.xM else 0.0f
            val focusYM = if (centerOnRover) localPose.yM else 0.0f

            fun mapToScreen(mapXM: Float, mapYM: Float): Offset {
                val relXM = mapXM - focusXM
                val relYM = mapYM - focusYM
                val sx = originScreenX - (relYM * scalePxPerM)
                val sy = originScreenY - (relXM * scalePxPerM)
                return Offset(sx, sy)
            }

            // 1. Draw Background Metric Grid Lines (0.5m & 1.0m intervals)
            val halfMapM = spatialMap.gridWidth * spatialMap.resolutionM / 2
            val minGridM = -halfMapM
            val maxGridM = halfMapM
            // Only what the screen shows: of a map as large as a house that is little.
            val halfSeenM = max(canvasW, canvasH) / scalePxPerM / 2
            var gridLineM = max(minGridM, floor((min(focusXM, focusYM) - halfSeenM) * 2) / 2)
            val lastLineM = min(maxGridM, max(focusXM, focusYM) + halfSeenM)
            while (gridLineM <= lastLineM) {
                val isMajor = Math.abs(gridLineM % 1.0f) < 0.05f || Math.abs(gridLineM) < 0.05f
                val lineColor = if (Math.abs(gridLineM) < 0.05f) MapAxisColor else MapGridLineColor
                val strokeWidth = if (isMajor) 1.5f else 0.75f

                val pLeft = mapToScreen(gridLineM, minGridM)
                val pRight = mapToScreen(gridLineM, maxGridM)
                drawLine(
                    color = lineColor,
                    start = pLeft,
                    end = pRight,
                    strokeWidth = strokeWidth,
                )

                val pBottom = mapToScreen(minGridM, gridLineM)
                val pTop = mapToScreen(maxGridM, gridLineM)
                drawLine(
                    color = lineColor,
                    start = pBottom,
                    end = pTop,
                    strokeWidth = strokeWidth,
                )

                gridLineM += 0.5f
            }

            // 2. Draw Map Cells from LocalSpatialMap
            val cellScreenHalfSize = (spatialMap.resolutionM * scalePxPerM * 0.5f)
            val cellSizePx = spatialMap.resolutionM * scalePxPerM

            fun seenCells(focusM: Float, cells: Int): IntRange {
                val middle = (focusM / spatialMap.resolutionM).toInt() + cells / 2
                val half = (halfSeenM / spatialMap.resolutionM).toInt() + 1
                return max(0, middle - half)..min(cells - 1, middle + half)
            }
            val rows = seenCells(focusYM, spatialMap.gridHeight)
            for (gx in seenCells(focusXM, spatialMap.gridWidth)) {
                for (gy in rows) {
                    val cell = spatialMap.cells[gx][gy]
                    if (cell.state == MapCellState.UNCERTAIN) continue

                    val cellCenter = mapToScreen(cell.mapXM, cell.mapYM)
                    if (cellCenter.x < -cellSizePx || cellCenter.x > canvasW + cellSizePx ||
                        cellCenter.y < -cellSizePx || cellCenter.y > canvasH + cellSizePx) {
                        continue
                    }

                    when (cell.state) {
                        MapCellState.OCCUPIED -> {
                            val alpha = (0.35f + cell.confidence * 0.65f).coerceIn(0f, 1f)
                            drawRect(
                                color = MapOccupiedColor.copy(alpha = alpha),
                                topLeft = Offset(cellCenter.x - cellScreenHalfSize, cellCenter.y - cellScreenHalfSize),
                                size = Size(cellSizePx - 1f, cellSizePx - 1f),
                            )
                        }
                        MapCellState.FREE -> {
                            val alpha = (0.25f + cell.confidence * 0.55f).coerceIn(0f, 1f)
                            drawCircle(
                                color = MapFreeColor.copy(alpha = alpha),
                                radius = (cellSizePx * 0.28f).coerceAtLeast(1.5f),
                                center = cellCenter,
                            )
                        }
                        MapCellState.UNCERTAIN -> { /* Unknown is not drawn */ }
                    }
                }
            }

            // 3. Draw Historical Keyframe Anchors
            for (i in keyframes.indices) {
                val kf = keyframes[i]
                val kfScreen = mapToScreen(kf.pose.xM, kf.pose.yM)
                drawCircle(
                    color = TextMuted,
                    radius = 3.5f,
                    center = kfScreen,
                    style = Stroke(width = 1.0f),
                )
            }

            // 4. Draw Active Landmarks
            for (i in landmarks.indices) {
                val lm = landmarks[i]
                val lmScreen = mapToScreen(lm.mapXM, lm.mapYM)
                drawCircle(
                    color = MapLandmarkColor,
                    radius = 2.5f,
                    center = lmScreen,
                )
            }

            // 5. Draw Start Origin Reference Pip (0.0m, 0.0m)
            val originPos = mapToScreen(0.0f, 0.0f)
            drawLine(
                color = AppPrimary.copy(alpha = 0.6f),
                start = Offset(originPos.x - 6f, originPos.y),
                end = Offset(originPos.x + 6f, originPos.y),
                strokeWidth = 1.5f,
            )
            drawLine(
                color = AppPrimary.copy(alpha = 0.6f),
                start = Offset(originPos.x, originPos.y - 6f),
                end = Offset(originPos.x, originPos.y + 6f),
                strokeWidth = 1.5f,
            )

            // 6. Draw Planned Path (Phase 6 Autonomous Route)
            if (activePath != null && activePath.waypoints.size >= 2) {
                for (i in 0 until activePath.waypoints.size - 1) {
                    val p1 = mapToScreen(activePath.waypoints[i].xM, activePath.waypoints[i].yM)
                    val p2 = mapToScreen(activePath.waypoints[i + 1].xM, activePath.waypoints[i + 1].yM)
                    drawLine(
                        color = AppWarning.copy(alpha = 0.85f),
                        start = p1,
                        end = p2,
                        strokeWidth = 3.0f,
                    )
                    drawCircle(
                        color = AppWarning,
                        radius = 2.5f,
                        center = p1,
                    )
                }
                val lastP = mapToScreen(activePath.waypoints.last().xM, activePath.waypoints.last().yM)
                drawCircle(color = AppWarning, radius = 3.0f, center = lastP)
            }

            // 7. Draw Active Navigation Goal
            if (activeGoal != null && activeGoal.valid) {
                val goalScreen = mapToScreen(activeGoal.targetX, activeGoal.targetY)
                val tolerancePx = (activeGoal.positionToleranceM * scalePxPerM).coerceAtLeast(6f)
                drawCircle(
                    color = AppPrimary.copy(alpha = 0.20f),
                    radius = tolerancePx,
                    center = goalScreen,
                )
                drawCircle(
                    color = AppPrimary,
                    radius = tolerancePx,
                    center = goalScreen,
                    style = Stroke(width = 1.5f),
                )
                drawCircle(
                    color = Color.White,
                    radius = 3.5f,
                    center = goalScreen,
                )
            }

            // 8. Draw Rover Ego-Pose (Position & Yaw Direction)
            val roverPos = mapToScreen(localPose.xM, localPose.yM)
            val roverTrackingColor = when (localPose.trackingState) {
                TrackingQuality.TRACKING -> MapRoverColor
                TrackingQuality.DEGRADED -> AppWarning
                TrackingQuality.LOST -> AppDanger
                TrackingQuality.RELOCALIZING -> AppPrimary
                TrackingQuality.INITIALIZING -> TextMuted
            }

            val yawRad = Math.toRadians(localPose.yawDeg.toDouble()).toFloat()
            val rayLengthPx = scalePxPerM * 0.9f
            val rayEndX = roverPos.x - sin(yawRad) * rayLengthPx
            val rayEndY = roverPos.y - cos(yawRad) * rayLengthPx

            drawLine(
                color = roverTrackingColor.copy(alpha = 0.7f),
                start = roverPos,
                end = Offset(rayEndX, rayEndY),
                strokeWidth = 2.0f,
            )

            val glyphRadius = 8.0f
            rotate(degrees = -localPose.yawDeg, pivot = roverPos) {
                val path = Path().apply {
                    moveTo(roverPos.x, roverPos.y - glyphRadius * 1.3f)
                    lineTo(roverPos.x - glyphRadius, roverPos.y + glyphRadius * 0.8f)
                    lineTo(roverPos.x, roverPos.y + glyphRadius * 0.3f)
                    lineTo(roverPos.x + glyphRadius, roverPos.y + glyphRadius * 0.8f)
                    close()
                }
                drawPath(path = path, color = roverTrackingColor)
                drawPath(path = path, color = Color.White, style = Stroke(width = 1.0f))
            }

            // 9. Draw Semantic Objects Overlay (Phase 6C)
            // Recognised things it remembers, also while they are out of view.
            things.forEach { thing ->
                val at = mapToScreen(thing.xM, thing.yM)
                drawCircle(
                    color = AppAccent.copy(alpha = 0.6f),
                    radius = (thing.widthM / 2 * scalePxPerM).coerceAtLeast(5f),
                    center = at,
                    style = Stroke(width = 1.5f),
                )
                drawContext.canvas.nativeCanvas.drawText(thing.label, at.x + 8f, at.y - 8f, thingPaint)
            }

            if (semanticObjects.isNotEmpty()) {
                semanticObjects.forEach { obj ->
                    val targetMapPos: Pair<Float, Float>? = when {
                        obj.distanceCertainty == DistanceCertainty.UNKNOWN -> null
                        obj.mapXM != null && obj.mapYM != null && obj.mapXM.isFinite() && obj.mapYM.isFinite() -> {
                            Pair(obj.mapXM, obj.mapYM)
                        }
                        obj.roverXM != null && obj.roverYM != null && obj.roverXM.isFinite() && obj.roverYM.isFinite() -> {
                            val yawR = Math.toRadians(localPose.yawDeg.toDouble()).toFloat()
                            val cosY = cos(yawR)
                            val sinY = sin(yawR)
                            val mX = localPose.xM + (obj.roverXM * cosY - obj.roverYM * sinY)
                            val mY = localPose.yM + (obj.roverXM * sinY + obj.roverYM * cosY)
                            Pair(mX, mY)
                        }
                        else -> null
                    }

                    if (targetMapPos != null) {
                        val screenPos = mapToScreen(targetMapPos.first, targetMapPos.second)
                        if (screenPos.x >= -30f && screenPos.x <= canvasW + 30f &&
                            screenPos.y >= -30f && screenPos.y <= canvasH + 30f) {
                            val glyphSize = 7.0f
                            val objPath = Path().apply {
                                moveTo(screenPos.x, screenPos.y - glyphSize)
                                lineTo(screenPos.x + glyphSize, screenPos.y)
                                lineTo(screenPos.x, screenPos.y + glyphSize)
                                lineTo(screenPos.x - glyphSize, screenPos.y)
                                close()
                            }
                            val objColor = AppAccent // Magenta / Purple
                            drawPath(path = objPath, color = objColor.copy(alpha = if (obj.isCoasting) 0.5f else 0.85f))
                            drawPath(path = objPath, color = Color.White, style = Stroke(width = 1.0f))

                            if (obj.threatScore > 0.5f) {
                                drawCircle(
                                    color = AppDanger.copy(alpha = 0.5f),
                                    radius = glyphSize * 1.8f,
                                    center = screenPos,
                                    style = Stroke(width = 1.5f),
                                )
                            }
                        }
                    }
                }
            }
        }

        // Top overlay: map info (left) + viewport controls (right, 48dp targets)
        Row(
            modifier = Modifier
                .align(Alignment.TopCenter)
                .fillMaxWidth()
                .padding(Dimens.SpaceS),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.Top,
        ) {
            Text(
                text = "Map ${mapM(spatialMap.gridWidth, spatialMap.resolutionM)} × ${mapM(spatialMap.gridHeight, spatialMap.resolutionM)} m  ·  KF ${keyframes.size}  ·  LM ${landmarks.size}",
                style = MaterialTheme.typography.labelMedium,
                color = TextSecondary,
                maxLines = 1,
                overflow = androidx.compose.ui.text.style.TextOverflow.Ellipsis,
                modifier = Modifier
                    .weight(1f, fill = false) // the buttons get their room first
                    .clip(Shapes.Small)
                    .background(AppSurface.copy(alpha = 0.88f))
                    .padding(horizontal = Dimens.SpaceM, vertical = 6.dp),
            )

            Row(horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceXs)) {
                MapOverlayButton(
                    icon = if (centerOnRover) Icons.Filled.MyLocation else Icons.Filled.LocationSearching,
                    label = if (centerOnRover) "Rover" else "Origin",
                    active = centerOnRover,
                    description = if (centerOnRover) "Map follows rover. Tap to center on origin." else "Map centered on origin. Tap to follow rover.",
                    onClick = onToggleCenter,
                )
                MapOverlayButton(
                    icon = Icons.Filled.ZoomIn,
                    label = "${String.format(Locale.US, "%.1f", zoom)}×",
                    active = false,
                    description = "Zoom ${String.format(Locale.US, "%.1f", zoom)}x. Tap to change.",
                    onClick = onCycleZoom,
                )
                MapOverlayButton(
                    icon = if (showPip) Icons.Filled.Videocam else Icons.Filled.VideocamOff,
                    label = "Camera",
                    active = showPip,
                    description = if (showPip) "Hide camera preview" else "Show camera preview",
                    onClick = onTogglePip,
                )
                MapOverlayButton(
                    icon = Icons.Filled.RestartAlt,
                    label = "Reset",
                    active = false,
                    tint = AppDanger,
                    description = "Reset map and position",
                    onClick = onResetRequest,
                )
            }
        }

        // Bottom-left: selected cell info (on tap)
        if (selectedCellInfo != null) {
            Text(
                text = selectedCellInfo!!,
                style = AppType.NumericSmall,
                color = TextPrimary,
                modifier = Modifier
                    .align(Alignment.BottomStart)
                    .padding(Dimens.SpaceS)
                    .clip(Shapes.Small)
                    .background(AppSurface.copy(alpha = 0.92f))
                    .border(1.dp, AppPrimary.copy(alpha = 0.5f), Shapes.Small)
                    .padding(horizontal = Dimens.SpaceS, vertical = 6.dp),
            )
        }

        // Bottom-right: legend
        Row(
            modifier = Modifier
                .align(Alignment.BottomEnd)
                .padding(Dimens.SpaceS)
                .clip(Shapes.Small)
                .background(AppSurface.copy(alpha = 0.85f))
                .padding(horizontal = Dimens.SpaceS, vertical = 6.dp),
            horizontalArrangement = Arrangement.spacedBy(Dimens.SpaceS),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            LegendItem(label = "Rover", color = MapRoverColor)
            LegendItem(label = "Obstacle", color = MapOccupiedColor)
            LegendItem(label = "Free", color = MapFreeColor)
            LegendItem(label = "Path", color = AppPrimary)
            LegendItem(label = "Object", color = AppAccent)
        }
    }
}

@Composable
private fun MapOverlayButton(
    icon: ImageVector,
    label: String,
    active: Boolean,
    description: String,
    onClick: () -> Unit,
    tint: Color = if (active) AppPrimary else TextPrimary,
) {
    Column(
        modifier = Modifier
            .sizeIn(minWidth = Dimens.TouchMin, minHeight = Dimens.TouchMin)
            .clip(Shapes.Small)
            .background(if (active) AppPrimaryContainer.copy(alpha = 0.95f) else AppSurface.copy(alpha = 0.9f))
            .border(1.dp, if (active) AppPrimary else AppOutline, Shapes.Small)
            .clickable(role = Role.Button, onClickLabel = description, onClick = onClick)
            .semantics { contentDescription = description }
            .padding(horizontal = 6.dp, vertical = 4.dp),
        horizontalAlignment = Alignment.CenterHorizontally,
        verticalArrangement = Arrangement.Center,
    ) {
        Icon(icon, contentDescription = null, tint = tint, modifier = Modifier.size(20.dp))
        Text(label, style = MaterialTheme.typography.labelSmall, color = TextSecondary, maxLines = 1)
    }
}

@Composable
private fun LegendItem(label: String, color: Color) {
    Row(verticalAlignment = Alignment.CenterVertically) {
        Box(
            modifier = Modifier
                .size(8.dp)
                .clip(CircleShape)
                .background(color)
        )
        Spacer(modifier = Modifier.width(4.dp))
        Text(text = label, style = MaterialTheme.typography.labelSmall, color = TextSecondary)
    }
}
