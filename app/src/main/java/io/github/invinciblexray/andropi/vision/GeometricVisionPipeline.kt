package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.core.ImuReading
import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.core.model.CommandedMotion
import io.github.invinciblexray.andropi.core.model.FreeSpaceObservation
import io.github.invinciblexray.andropi.core.model.ObstacleObservation
import io.github.invinciblexray.andropi.fusion.CorridorSector
import io.github.invinciblexray.andropi.fusion.FreeSpaceClearance
import io.github.invinciblexray.andropi.fusion.GeometricFreeSpaceEstimator
import io.github.invinciblexray.andropi.fusion.VisualFreeSpaceEvidence
import io.github.invinciblexray.andropi.localization.GroundPlaneOdometry
import io.github.invinciblexray.andropi.perception.DistanceEstimator
import kotlin.math.abs

/**
 * Production-ready lightweight Camera + IMU Visual-Inertial Geometric Vision Pipeline.
 *
 * Implements [VisionPipeline] for real-time low-overhead perception on budget hardware
 * (e.g. Redmi 6A @ 10 FPS, 640x360 NHD):
 * 1. Shi-Tomasi or FAST feature detection on direct Y-plane
 * 2. Lucas-Kanade sparse pyramidal optical flow tracking
 * 3. Flow validation (bounds, noise floor, statistical IQR outlier filtering)
 * 4. RANSAC 2D displacement consensus filter for outlier rejection
 * 5. Phone IMU gyroscope rotational flow compensation
 * 6. Camera / IMU motion consistency evaluation
 * 7. Deterministic visual-inertial motion state classification
 * 8. IMU-aware Focus of Expansion (FOE) and Time-To-Collision (TTC) estimation
 * 9. Geometric Free-Space & 3-Corridor traversability evaluation
 * 10. Local 2D Visual Occupancy Grid with temporal persistence
 * 11. Scene geometry reliability and trust assessment
 */
class GeometricVisionPipeline(
    val detector: FeatureDetector = ShiTomasiFeatureDetector(),
    val tracker: OpticalFlowEstimator = LucasKanadeOpticalFlow(),
    val validator: FlowValidator = FlowValidator(),
    val ransacFilter: RansacFlowFilter = RansacFlowFilter(),
    val rotationCompensator: ImuRotationCompensator = ImuRotationCompensator(),
    val consistencyChecker: VisualImuConsistencyChecker = VisualImuConsistencyChecker(),
    val motionEstimator: VisualInertialMotionEstimator = VisualInertialMotionEstimator(),
    val foeEstimator: RobustFoeEstimator = RobustFoeEstimator(),
    val ttcEstimator: RegionalTtcEstimator = RegionalTtcEstimator(),
    val freeSpaceEstimator: GeometricFreeSpaceEstimator = GeometricFreeSpaceEstimator(),
    val occupancyGrid: LocalVisualOccupancyGrid = LocalVisualOccupancyGrid(),
    val geometryAssessor: SceneGeometryAssessor = SceneGeometryAssessor(),
    val localizer: io.github.invinciblexray.andropi.localization.VisualInertialLocalizer? = null,
    val spatialMapper: io.github.invinciblexray.andropi.mapping.LocalSpatialMapper? = null,
    val maxFeatures: Int = 150,
    val minFeatureReplenishThreshold: Int = 40,
    var currentImuProvider: (() -> ImuReading?)? = null,
) : VisionPipeline {

    override val isReady: Boolean = true

    private var previousFrame: CameraFrame? = null
    private var previousSmall: SmallImage? = null
    private var lastYawRate = 0f
    private var previousPoints: List<FeaturePoint> = emptyList()

    /** Turn between two picture times (rad, left positive) from all gyro samples, null = unknown. */
    @Volatile
    var gyroTurnProvider: ((fromNs: Long, toNs: Long) -> Double?)? = null

    /** Callback for detailed geometric and visual-inertial diagnostics. */
    var onGeometricResult: ((GeometricVisionResult) -> Unit)? = null

    /**
     * Supplies the operator-configured camera mount geometry. Null provider / null value =
     * geometry unknown → no metric ground-plane odometry → no measured speed → no free-space
     * clearance beyond the stationary creep zone.
     */
    var cameraGeometryProvider: (() -> CameraGeometry?)? = null

    /**
     * Supplies the last command actually sent to the ESP32 (after the safety gate). Used only as
     * context for the localizer's zero-velocity update; never integrated as displacement.
     * [CommandedMotion.sentAtMs] must use System.currentTimeMillis().
     */
    var commandedMotionProvider: (() -> CommandedMotion?)? = null

    /**
     * Forward speed (m/s) measured by ground-plane odometry on the last processed frame, or null
     * when it could not be measured (unknown geometry, uncalibrated height, too few floor points,
     * conflicting sensors, tracking lost, invalid frame timestamps).
     */
    @Volatile
    var lastMeasuredForwardSpeedMps: Float? = null
        private set

    @Synchronized
    override fun processFrame(frame: CameraFrame): VisionOutput {
        val imu = currentImuProvider?.invoke()
        return processFrame(frame, imu)
    }

    @Synchronized
    fun processFrame(frame: CameraFrame, imuReading: ImuReading?): VisionOutput {
        val startTimeMs = System.currentTimeMillis()
        val yBuf = frame.yBuffer

        // If no direct Y-buffer is available, return empty output
        if (yBuf == null) {
            return VisionOutput(
                frameSequence = frame.sequenceNumber,
                timestampNs = frame.timestampNs,
                processingTimeMs = System.currentTimeMillis() - startTimeMs,
            )
        }

        val prev = previousFrame
        if (prev == null || previousPoints.isEmpty()) {
            // First frame or after reset: detect initial features
            val initialPoints = detector.detect(frame, maxFeatures)
            previousFrame = frame
            previousPoints = initialPoints

            val initGeoResult = GeometricVisionResult(
                detectedFeaturesCount = initialPoints.size,
                trackedFeaturesCount = 0,
                validFlowCount = 0,
                foeX = frame.width / 2.0f,
                foeY = frame.height / 2.0f,
                isDivergent = false,
                foeConfidence = 0.0f,
                ttcResult = RegionalTtcResult(
                    left = SectorTtc("LEFT", null, null, SectorRisk.SAFE, 0),
                    center = SectorTtc("CENTER", null, null, SectorRisk.SAFE, 0),
                    right = SectorTtc("RIGHT", null, null, SectorRisk.SAFE, 0),
                ),
                processingTimeMs = System.currentTimeMillis() - startTimeMs,
            )
            onGeometricResult?.invoke(initGeoResult)
            android.util.Log.i("AndroPiGeo", "GeometricVisionPipeline: Initialized with ${initialPoints.size} features on frame #${frame.sequenceNumber}")

            return VisionOutput(
                frameSequence = frame.sequenceNumber,
                timestampNs = frame.timestampNs,
                processingTimeMs = System.currentTimeMillis() - startTimeMs,
            )
        }

        // Replenish features if point count has dropped
        var currentPointsToTrack = previousPoints
        val floorTop = prev.height * 0.62f
        val floorPoints = currentPointsToTrack.count { it.y > floorTop }
        if (currentPointsToTrack.size < minFeatureReplenishThreshold || floorPoints < 25) {
            val kept = currentPointsToTrack
            val newPoints = detector.detect(prev, maxFeatures).filter { n ->
                kept.none { k -> abs(k.x - n.x) < 8f && abs(k.y - n.y) < 8f }
            }
            currentPointsToTrack = (kept + newPoints).let { all ->
                if (all.size <= maxFeatures) all
                else (all.filter { it.y > floorTop } + all.filter { it.y <= floorTop }).take(maxFeatures)
            }
        }

        // Step 1: Track features via Lucas-Kanade optical flow
        val geoNow = cameraGeometryProvider?.invoke()
        val freshGyro = imuReading != null && imuReading.isAvailable && abs(frame.timestampNs - imuReading.timestampNs) <= 250_000_000L
        val yawRateNow = if (freshGyro) (imuReading!!.gyroZ ?: Math.toRadians(imuReading.yawRateDps.toDouble()).toFloat()) else 0f
        val stepSec = ((frame.timestampNs - prev.timestampNs) / 1e9f).coerceIn(0f, 0.5f)
        val focal = geoNow?.focalPxX(frame.width) ?: 550f
        // Exact turn between the two pictures; without it the mean of two rate readings has to do.
        val gyroTurnRad = if (freshGyro) gyroTurnProvider?.invoke(prev.timestampNs, frame.timestampNs)?.toFloat() else null
        val yawFlow = YawFlow(gyroTurnRad ?: ((yawRateNow + lastYawRate) / 2f * stepSec), focal, frame.width / 2f, frame.height / 2f)
        lastYawRate = yawRateNow
        val smallPrev = previousSmall ?: SmallImage.of(prev)
        val smallNow = SmallImage.of(frame)
        previousSmall = smallNow
        val rawVectors = if (tracker is LucasKanadeOpticalFlow && smallPrev != null && smallNow != null) {
            tracker.trackFrom(prev, frame, currentPointsToTrack) { p ->
                SmallImage.coarse(smallPrev, smallNow, p.x, p.y, yawFlow.dx(p.x), yawFlow.dy(p.x, p.y))
            }
        } else tracker.track(prev, frame, currentPointsToTrack)

        // Step 2: Validate flow vectors and filter noise/bounds/IQR outliers
        val validation = validator.validate(rawVectors, frame.width, frame.height)
        val validVectors = validation.validVectors

        // Step 3: RANSAC geometric flow consensus filtering
        val horizonY = frame.height / 2f - (geoNow?.let { it.focalPxY(frame.height) * kotlin.math.tan(Math.toRadians(it.mountPitchDeg.toDouble())).toFloat() } ?: 0f)
        val ransacResult = if (freshGyro) EgoFlowFilter.filter(validVectors, yawFlow, frame.width / 2f, horizonY)
            else ransacFilter.filter(validVectors)
        val inlierVectors = ransacResult.inliers

        // Step 4: Elapsed time calculation
        // Real (unclamped) frame interval, only when both frames carry valid timestamps.
        // Used for measured speed; the clamped/defaulted dtSec below is NOT a measurement.
        val measuredDtSec: Float? = if (prev.timestampNs > 0 && frame.timestampNs > prev.timestampNs) {
            (frame.timestampNs - prev.timestampNs) / 1_000_000_000.0f
        } else null
        val cameraGeometry = cameraGeometryProvider?.invoke()
        val commandedMotion = commandedMotionProvider?.invoke()

        val dtSec = if (prev.timestampNs > 0 && frame.timestampNs > prev.timestampNs) {
            ((frame.timestampNs - prev.timestampNs) / 1_000_000_000.0f).coerceIn(0.02f, 0.5f)
        } else {
            0.1f // default to 10 FPS nominal
        }

        // Step 5: IMU telemetry freshness & rotational motion compensation
        val isFreshImu = imuReading != null && imuReading.isAvailable && (
            frame.timestampNs == 0L || imuReading.timestampNs == 0L ||
            abs(frame.timestampNs - imuReading.timestampNs) <= 250_000_000L
        )

        val compensatedFlow = rotationCompensator.compensate(
            vectors = inlierVectors,
            imu = if (isFreshImu) imuReading else null,
            dtSec = dtSec,
            imageWidth = frame.width,
            imageHeight = frame.height,
        )
        val motionVectors = if (!freshGyro) compensatedFlow.compensatedVectors else inlierVectors.map { v ->
            v.copy(currX = v.currX - yawFlow.dx(v.prevX), currY = v.currY - yawFlow.dy(v.prevX, v.prevY))
        }

        // Step 6: Camera / IMU Consistency check
        val consistency = consistencyChecker.check(
            inlierVectors = inlierVectors,
            meanDx = ransacResult.consensusDx,
            meanDy = ransacResult.consensusDy,
            imu = imuReading,
            isFreshImu = isFreshImu,
            rigidFit = if (freshGyro) ransacResult.inlierRatio else null,
        )

        // Step 7: Estimate FOE on rotation-compensated inlier flow
        val rawFoe = foeEstimator.estimate(motionVectors, frame.width, frame.height)
        val foeDampingFactor = compensatedFlow.confidenceMultiplier *
            (if (consistency.state == VisualImuConsistency.CONFLICTING) 0.5f else 1.0f)
        val foe = rawFoe.copy(confidence = (rawFoe.confidence * foeDampingFactor).coerceIn(0.0f, 1.0f))

        // Step 9: Estimate Visual-Inertial Motion State
        val motionEstimate = motionEstimator.estimate(
            ransacResult = ransacResult,
            foe = foe,
            compensatedFlow = compensatedFlow,
            consistencyResult = consistency,
            imu = imuReading,
            isFreshImu = isFreshImu,
            imageWidth = frame.width,
            imageHeight = frame.height,
        )

        // Step 10: Assess Scene Geometry Reliability
        val geometryTrust = geometryAssessor.assess(
            consistency = consistency.state,
            motionState = motionEstimate.motionState,
            inlierCount = inlierVectors.size,
            yawRateDps = motionEstimate.rotationalVelocityDps,
            pitchDeg = imuReading?.pitchDeg ?: 0.0f,
            rollDeg = imuReading?.rollDeg ?: 0.0f,
        )

        // Step 10b: Measured forward speed from ground-plane odometry (same frame, no lag).
        // Only with an operator-CALIBRATED camera height: with a guessed height the metric
        // scale (and therefore any clearance derived from it) would be a guess.
        val measuredForwardSpeedMps: Float? = run {
            val geometry = cameraGeometry ?: return@run null
            val dt = measuredDtSec ?: return@run null
            if (!geometry.isCalibrated) return@run null
            if (dt < MIN_MEASURED_DT_SEC || dt > MAX_MEASURED_DT_SEC) return@run null
            if (motionEstimate.motionState == MotionState.VISUAL_TRACKING_LOST ||
                motionEstimate.motionState == MotionState.UNKNOWN ||
                consistency.state == VisualImuConsistency.CONFLICTING ||
                geometryTrust.trustLevel == GeometryTrustLevel.UNTRUSTED
            ) return@run null
            val odometry = GroundPlaneOdometry.estimate(
                vectors = motionVectors,
                geometry = geometry,
                // Same pitch rule as DistanceEstimator: with an un-levelled IMU the IMU pitch is
                // absolute and already contains the mount tilt (avoid double counting).
                imuPitchDeg = if (isFreshImu) {
                    DistanceEstimator.effectiveCameraPitchDeg(geometry.mountPitchDeg, imuReading) - geometry.mountPitchDeg
                } else null,
                imageWidth = frame.width,
                imageHeight = frame.height,
                dtSec = dt,
                isRotationCompensated = isFreshImu,
            ) ?: return@run null
            if (odometry.confidence < MIN_SPEED_MEASUREMENT_CONFIDENCE) return@run null
            odometry.forwardDisplacementM / dt
        }
        lastMeasuredForwardSpeedMps = measuredForwardSpeedMps

        // Step 8: Estimate Regional TTC on rotation-compensated vectors
        val rawTtc = ttcEstimator.estimate(
            vectors = aboveFloor(motionVectors, cameraGeometry, measuredForwardSpeedMps, measuredDtSec, foe.x, foe.y, frame.width, frame.height),
            foeX = foe.x,
            foeY = foe.y,
            isDivergent = foe.isDivergent,
            deltaSec = dtSec,
            imageWidth = frame.width,
            imageHeight = frame.height,
        )

        // Suppress critical TTC alarm if rotation is dominant or sensors conflict
        val effectiveOverallRisk = if (compensatedFlow.isRotationDominant && rawTtc.overallRisk == SectorRisk.CRITICAL) {
            SectorRisk.CAUTION
        } else {
            rawTtc.overallRisk
        }
        val ttc = rawTtc.copy(overallRisk = effectiveOverallRisk)

        // Step 11: Formulate VisualFreeSpaceEvidence and evaluate traversable corridors.
        // Clearance policy (see [SectorClearancePolicy]):
        // - stationary bootstrap: creep zone only (<= 0.5 m), never "features seen => clear far";
        // - moving: clearance = TTC bound x MEASURED forward speed (<= 4 m); no speed => no clearance;
        // - hazards (WARNING/CRITICAL / short TTC) are still marked OCCUPIED, never farther than before.
        val leftBound = frame.width * 0.33f
        val rightBound = frame.width * 0.67f
        val sectorLeftFeatures = inlierVectors.count { it.currX < leftBound }
        val sectorCenterFeatures = inlierVectors.count { it.currX in leftBound..rightBound }
        val sectorRightFeatures = inlierVectors.count { it.currX > rightBound }

        val isStationaryBootstrap = motionEstimate.motionState == MotionState.STATIONARY &&
            inlierVectors.size >= 12 &&
            consistency.state != VisualImuConsistency.CONFLICTING &&
            geometryTrust.trustLevel != GeometryTrustLevel.UNTRUSTED

        val stationaryBaseConf = if (isStationaryBootstrap) {
            (motionEstimate.confidence * (inlierVectors.size / 40.0f).coerceIn(0.6f, 1.0f)).coerceIn(0.0f, 0.90f)
        } else 0.0f
        val movingConf = (foe.confidence * motionEstimate.confidence).coerceIn(0f, 1f)
        val safeTtcSec = ttcEstimator.cautionTtcSec

        val leftDecision = SectorClearancePolicy.decide(
            sectorTtc = ttc.left,
            sectorInlierCount = sectorLeftFeatures,
            isStationaryBootstrap = isStationaryBootstrap,
            stationaryConfidence = (stationaryBaseConf * 0.85f).coerceIn(0f, 1f),
            movingConfidence = movingConf,
            measuredForwardSpeedMps = measuredForwardSpeedMps,
            safeTtcThresholdSec = safeTtcSec,
        )
        val centerDecision = SectorClearancePolicy.decide(
            sectorTtc = ttc.center,
            sectorInlierCount = sectorCenterFeatures,
            isStationaryBootstrap = isStationaryBootstrap,
            stationaryConfidence = stationaryBaseConf,
            movingConfidence = movingConf,
            measuredForwardSpeedMps = measuredForwardSpeedMps,
            safeTtcThresholdSec = safeTtcSec,
        )
        val rightDecision = SectorClearancePolicy.decide(
            sectorTtc = ttc.right,
            sectorInlierCount = sectorRightFeatures,
            isStationaryBootstrap = isStationaryBootstrap,
            stationaryConfidence = (stationaryBaseConf * 0.85f).coerceIn(0f, 1f),
            movingConfidence = movingConf,
            measuredForwardSpeedMps = measuredForwardSpeedMps,
            safeTtcThresholdSec = safeTtcSec,
        )
        val leftConf = leftDecision.confidence
        val leftClearance = leftDecision.clearanceM
        val leftFeatCount = leftDecision.featureCount
        val centerConf = centerDecision.confidence
        val centerClearance = centerDecision.clearanceM
        val centerFeatCount = centerDecision.featureCount
        val rightConf = rightDecision.confidence
        val rightClearance = rightDecision.clearanceM
        val rightFeatCount = rightDecision.featureCount

        val evLeft = VisualFreeSpaceEvidence(
            sector = CorridorSector.LEFT,
            confidence = leftConf,
            isFresh = true,
            clearanceDistanceM = leftClearance,
            risk = ttc.left.risk,
            featureCount = leftFeatCount,
            isDivergent = foe.isDivergent,
            minTtcSec = ttc.left.minTtcSec,
            hazardRangeMeasured = measuredForwardSpeedMps != null,
        )
        val evCenter = VisualFreeSpaceEvidence(
            sector = CorridorSector.CENTER,
            confidence = centerConf,
            isFresh = true,
            clearanceDistanceM = centerClearance,
            risk = ttc.center.risk,
            featureCount = centerFeatCount,
            isDivergent = foe.isDivergent,
            minTtcSec = ttc.center.minTtcSec,
            hazardRangeMeasured = measuredForwardSpeedMps != null,
        )
        val evRight = VisualFreeSpaceEvidence(
            sector = CorridorSector.RIGHT,
            confidence = rightConf,
            isFresh = true,
            clearanceDistanceM = rightClearance,
            risk = ttc.right.risk,
            featureCount = rightFeatCount,
            isDivergent = foe.isDivergent,
            minTtcSec = ttc.right.minTtcSec,
            hazardRangeMeasured = measuredForwardSpeedMps != null,
        )

        val fusedFreeSpace = freeSpaceEstimator.estimateFromVision(
            left = evLeft,
            center = evCenter,
            right = evRight,
            motionState = motionEstimate.motionState,
            cameraPitchDeg = imuReading?.pitchDeg ?: 0.0f,
        )

        // Step 12: Update Local Visual Occupancy Grid
        val occupancySummary = occupancyGrid.update(
            evidenceList = listOf(evLeft, evCenter, evRight),
            motionState = motionEstimate.motionState,
            yawRateDps = motionEstimate.rotationalVelocityDps,
        )

        // Step 13: Maintain surviving points for next frame tracking
        val survivingPoints = if (inlierVectors.isNotEmpty()) {
            inlierVectors.map { v ->
                FeaturePoint(v.currX, v.currY, response = v.confidence)
            }
        } else {
            // When inlier count drops to 0 (e.g. static scene or abrupt movement),
            // immediately detect fresh features on current frame so the next frame is never empty.
            detector.detect(frame, maxFeatures)
        }
        previousPoints = survivingPoints
        previousFrame = frame

        // Step 14: Visual-Inertial Localization & Local Spatial Mapping
        val localPose = localizer?.update(
            ransacResult = ransacResult,
            foe = foe,
            compensatedFlow = compensatedFlow.copy(compensatedVectors = motionVectors),
            gyroTurnRad = gyroTurnRad,
            motionState = motionEstimate.motionState,
            geometryTrust = geometryTrust.trustLevel,
            imageWidth = frame.width,
            imageHeight = frame.height,
            dtSec = dtSec,
            timestampNs = frame.timestampNs,
            imuReading = if (isFreshImu) imuReading else null,
            isFreshImu = isFreshImu,
            frame = frame,
            keyframes = spatialMapper?.spatialMap?.storedKeyframes ?: emptyList(),
            cameraGeometry = cameraGeometry,
            commandedMotion = commandedMotion,
            nowMs = System.currentTimeMillis(),
        )

        val mapState = if (localPose != null && spatialMapper != null) {
            spatialMapper.updateFromVision(
                occupancyCells = occupancyGrid.cells,
                roverPose = localPose,
                landmarks = localizer.landmarkManager.activeLandmarks,
                timestampNs = frame.timestampNs,
            )
        } else null

        val elapsedMs = System.currentTimeMillis() - startTimeMs

        // Step 15: Notify diagnostics callback with enriched Phase 4 & 5 metrics
        val geoResult = GeometricVisionResult(
            detectedFeaturesCount = currentPointsToTrack.size,
            trackedFeaturesCount = rawVectors.size,
            validFlowCount = validVectors.size,
            foeX = foe.x,
            foeY = foe.y,
            isDivergent = foe.isDivergent,
            foeConfidence = foe.confidence,
            ttcResult = ttc,
            processingTimeMs = elapsedMs,
            motionState = motionEstimate.motionState,
            consistency = motionEstimate.consistency,
            motionConfidence = motionEstimate.confidence,
            inlierCount = motionEstimate.inlierCount,
            rotationalDps = motionEstimate.rotationalVelocityDps,
            isImuAvailable = motionEstimate.isImuAvailable,
            ransacIterations = ransacResult.iterationsRun,
            freeSpace = fusedFreeSpace,
            occupancySummary = occupancySummary,
            geometryTrust = geometryTrust.trustLevel,
            recommendedCorridor = fusedFreeSpace.recommendedCorridor,
            localPose = localPose,
            mapState = mapState,
        )
        onGeometricResult?.invoke(geoResult)
        if (frame.sequenceNumber % 10L == 0L) {
            android.util.Log.i("AndroPiGeo", "Pipeline pass #${frame.sequenceNumber}: ${System.currentTimeMillis() - startTimeMs} ms, detected=${currentPointsToTrack.size}, tracked=${rawVectors.size}, inliers=${inlierVectors.size}, motion=${motionEstimate.motionState}, trust=${geometryTrust.trustLevel}, sync=${consistency.state}")
        }

        // Step 15: Map TTC risks into ObstacleObservation and FreeSpaceObservation
        val obstacles = ArrayList<ObstacleObservation>()
        if (ttc.overallRisk == SectorRisk.CRITICAL || ttc.overallRisk == SectorRisk.WARNING) {
            val bearing = when (ttc.criticalSector) {
                "LEFT" -> -25.0f
                "RIGHT" -> 25.0f
                else -> 0.0f
            }
            // Legacy placement assumes 0.5 m/s; with a measured speed the obstacle is placed at
            // min(legacy, TTC x measured speed) so it is never reported farther than before.
            val legacyApproxDistance = (ttc.minTtcSec ?: 1.0f) * 0.5f
            val measuredApproxDistance = measuredForwardSpeedMps
                ?.takeIf { it >= SectorClearancePolicy.MIN_MEASURED_SPEED_MPS }
                ?.let { v -> ttc.minTtcSec?.let { it * v } }
            val approxDistance = if (measuredApproxDistance != null) {
                minOf(legacyApproxDistance, measuredApproxDistance)
            } else legacyApproxDistance

            obstacles.add(
                ObstacleObservation(
                    id = "FLOW_OBS_${frame.sequenceNumber}",
                    distanceM = approxDistance,
                    bearingDeg = bearing,
                    timeToCollisionSec = ttc.minTtcSec,
                    source = "OPTICAL_FLOW",
                    confidence = foe.confidence * motionEstimate.confidence,
                    timestampMs = System.currentTimeMillis(),
                )
            )
        }

        val freeSpace = FreeSpaceObservation(
            isSupported = true,
            clearDistanceAheadM = fusedFreeSpace.center.clearDistanceM,
            traversableWidthLeftM = if (fusedFreeSpace.left.clearance == FreeSpaceClearance.CLEAR_WITH_CONFIDENCE) 1.2f else 0.0f,
            traversableWidthRightM = if (fusedFreeSpace.right.clearance == FreeSpaceClearance.CLEAR_WITH_CONFIDENCE) 1.2f else 0.0f,
            isPassable = fusedFreeSpace.isClearAhead,
            confidence = fusedFreeSpace.overallConfidence,
            timestampMs = System.currentTimeMillis(),
        )

        return VisionOutput(
            frameSequence = frame.sequenceNumber,
            timestampNs = frame.timestampNs,
            obstacles = obstacles,
            freeSpace = freeSpace,
            processingTimeMs = elapsedMs,
        )
    }

    /**
     * Resets temporal feature history and frame buffer (e.g. on camera restart or mode switch).
     */
    @Synchronized
    fun reset() {
        previousFrame = null
        previousSmall = null
        lastYawRate = 0f
        previousPoints = emptyList()
        lastMeasuredForwardSpeedMps = null
        motionEstimator.reset()
        occupancyGrid.reset()
    }

    /**
     * Drops points that lie on the floor. With a measured forward step the expansion of a point
     * gives its distance; the floor seen at that image row has a known distance too. Without a
     * measured speed nothing is dropped.
     */
    private fun aboveFloor(
        vectors: List<FlowVector>, geometry: io.github.invinciblexray.andropi.core.model.CameraGeometry?,
        speedMps: Float?, dtSec: Float?, foeX: Float, foeY: Float, width: Int, height: Int,
    ): List<FlowVector> {
        if (geometry == null || speedMps == null || dtSec == null || speedMps < SectorClearancePolicy.MIN_MEASURED_SPEED_MPS) return vectors
        val fy = geometry.focalPxY(height)
        return vectors.filter { v ->
            val decl = Math.toRadians(geometry.mountPitchDeg.toDouble()) + kotlin.math.atan(((v.prevY - height / 2f) / fy).toDouble())
            if (decl < Math.toRadians(3.0)) return@filter true
            val floorM = geometry.heightM / kotlin.math.tan(decl)
            val rx = v.prevX - foeX; val ry = v.prevY - foeY
            val r = kotlin.math.hypot(rx, ry)
            if (r < 8f) return@filter true
            val rDot = (v.dx * rx + v.dy * ry) / r
            if (rDot < 0.25f) return@filter true
            speedMps * dtSec * r / rDot < 0.8 * floorM
        }
    }

    private companion object {
        const val MIN_MEASURED_DT_SEC = 0.01f
        const val MAX_MEASURED_DT_SEC = 0.5f
        const val MIN_SPEED_MEASUREMENT_CONFIDENCE = 0.3f
    }
}

/**
 * Per-sector free-space decision fed to [LocalVisualOccupancyGrid] and the free-space estimator.
 */
data class SectorClearanceDecision(
    val confidence: Float,
    val clearanceM: Float,
    val featureCount: Int,
)

/**
 * Converts per-sector TTC + motion context into a clearance distance without inventing range.
 *
 * Monocular optical flow gives no range while stationary and only time-to-collision while moving.
 * Range = TTC x forward speed, and the speed must be MEASURED (ground-plane odometry), never the
 * commanded or an assumed speed.
 *
 * - Stationary bootstrap: features in a sector do NOT mean the sector is clear (a textured wall
 *   0.4 m ahead also has features). Only a small creep zone ([CREEP_ZONE_M]) may be marked, i.e.
 *   only the nearest occupancy ring (0.2 m .. 0.7 m) becomes FREE.
 * - Moving, no hazard: clearance = min(safe TTC threshold, sector min TTC) x measured speed,
 *   capped at [MAX_MEASURED_CLEARANCE_M]. A sector whose features never reach the safe TTC
 *   threshold has nothing closer than (threshold x speed). No measured speed → confidence 0 and
 *   clearance 0, i.e. cells stay UNCERTAIN (unknown space is not safe).
 * - Hazard (WARNING/CRITICAL or min TTC <= [HAZARD_TTC_SEC]): still reported so the grid marks
 *   OCCUPIED; placement is the legacy band or nearer (TTC x measured speed), never farther.
 */
object SectorClearancePolicy {
    /** Max clearance that a stationary bootstrap may claim. */
    const val CREEP_ZONE_M = 0.5f
    /** Max clearance derived from TTC x measured speed (outer edge of the local grid). */
    const val MAX_MEASURED_CLEARANCE_M = 4.0f
    /** Same hazard TTC limit used by LocalVisualOccupancyGrid / GeometricFreeSpaceEstimator. */
    const val HAZARD_TTC_SEC = 2.5f
    /** Inliers needed in a sector before it may be called clear. */
    const val MIN_SECTOR_FEATURES = 4
    /** Below this measured forward speed no TTC-based range is meaningful. */
    const val MIN_MEASURED_SPEED_MPS = 0.03f
    /** Speed implicitly assumed by the legacy hazard placement (kept only for hazard marking). */
    private const val LEGACY_HAZARD_PLACEMENT_SPEED_MPS = 0.5f

    fun isHazard(risk: SectorRisk, minTtcSec: Float?): Boolean =
        risk == SectorRisk.CRITICAL || risk == SectorRisk.WARNING ||
            (minTtcSec != null && minTtcSec <= HAZARD_TTC_SEC)

    /**
     * Where to place a hazard (the grid marks the ring containing this distance OCCUPIED).
     * Legacy bands are kept for CRITICAL/WARNING; SAFE/CAUTION sectors flagged only by a short
     * min TTC used to be placed at 1.8..3.8 m — they now use the WARNING band (nearer, never
     * farther). With a measured speed the placement is min(legacy, TTC x speed).
     */
    fun hazardClearanceM(risk: SectorRisk, minTtcSec: Float?, measuredForwardSpeedMps: Float?): Float {
        val legacy = when (risk) {
            SectorRisk.CRITICAL -> ((minTtcSec ?: 1.0f) * LEGACY_HAZARD_PLACEMENT_SPEED_MPS).coerceIn(0.2f, 0.8f)
            SectorRisk.WARNING -> ((minTtcSec ?: 2.0f) * LEGACY_HAZARD_PLACEMENT_SPEED_MPS).coerceIn(0.8f, 1.8f)
            SectorRisk.CAUTION, SectorRisk.SAFE ->
                ((minTtcSec ?: 2.0f) * LEGACY_HAZARD_PLACEMENT_SPEED_MPS).coerceIn(0.8f, 1.8f)
        }
        val v = measuredForwardSpeedMps
        if (v == null || !v.isFinite() || v < MIN_MEASURED_SPEED_MPS || minTtcSec == null) return legacy
        val measured = (minTtcSec * v).coerceAtLeast(0.2f)
        return minOf(legacy, measured)
    }

    fun decide(
        sectorTtc: SectorTtc,
        sectorInlierCount: Int,
        isStationaryBootstrap: Boolean,
        stationaryConfidence: Float,
        movingConfidence: Float,
        measuredForwardSpeedMps: Float?,
        safeTtcThresholdSec: Float,
    ): SectorClearanceDecision {
        val hazard = isHazard(sectorTtc.risk, sectorTtc.minTtcSec)

        if (isStationaryBootstrap) {
            val conf = if (sectorInlierCount >= MIN_SECTOR_FEATURES) stationaryConfidence.coerceIn(0f, 1f) else 0.0f
            val featureCount = maxOf(sectorTtc.featureCount, sectorInlierCount)
            val clearance = if (hazard) {
                minOf(1.8f, hazardClearanceM(sectorTtc.risk, sectorTtc.minTtcSec, measuredForwardSpeedMps))
            } else {
                CREEP_ZONE_M
            }
            return SectorClearanceDecision(conf, clearance, featureCount)
        }

        val conf = movingConfidence.coerceIn(0f, 1f)
        if (hazard) {
            return SectorClearanceDecision(
                confidence = conf,
                clearanceM = hazardClearanceM(sectorTtc.risk, sectorTtc.minTtcSec, measuredForwardSpeedMps),
                featureCount = sectorTtc.featureCount,
            )
        }

        val v = measuredForwardSpeedMps
        if (v == null || !v.isFinite() || v < MIN_MEASURED_SPEED_MPS || sectorInlierCount < MIN_SECTOR_FEATURES) {
            // Range unknown → do not claim any free space (cells stay UNCERTAIN).
            return SectorClearanceDecision(confidence = 0.0f, clearanceM = 0.0f, featureCount = sectorTtc.featureCount)
        }
        val ttcBoundSec = minOf(safeTtcThresholdSec, sectorTtc.minTtcSec ?: safeTtcThresholdSec)
        val clearance = (ttcBoundSec * v).coerceIn(0.0f, MAX_MEASURED_CLEARANCE_M)
        return SectorClearanceDecision(conf, clearance, sectorTtc.featureCount)
    }
}

