package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.mapping.MapCoordinateTransformer
import io.github.invinciblexray.andropi.mapping.ObstacleMemory
import io.github.invinciblexray.andropi.mapping.ObstaclePoint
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
import io.github.invinciblexray.andropi.rust.NativeSplit
import kotlin.math.abs
import kotlin.math.max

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
    val places: io.github.invinciblexray.andropi.localization.KnownPlaces? = null,
    /** Takes out of the heading how wrong the gyro always is. */
    val gyroLearner: io.github.invinciblexray.andropi.localization.GyroLearner? = null,
) : VisionPipeline {

    override val isReady: Boolean = true

    private var previousFrame: CameraFrame? = null
    private var previousSmall: SmallImage? = null
    private var lastYawRate = 0f
    private var rockingUntilNs = 0L
    private val grainyTracker = LucasKanadeOpticalFlow(windowRadius = 7)
    private var previousPoints: List<FeaturePoint> = emptyList()

    /** Turn of the camera between two picture times from all gyro samples, null = unknown. */
    @Volatile
    var gyroTurnProvider: ((fromNs: Long, toNs: Long) -> CameraTurn?)? = null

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

    private var lastRotationDegrees = 0

    @Synchronized
    override fun processFrame(frame: CameraFrame): VisionOutput {
        val imu = currentImuProvider?.invoke()
        return processFrame(frame, imu)
    }

    @Synchronized
    fun processFrame(picture: CameraFrame, imuReading: ImuReading?): VisionOutput {
        val startTimeMs = System.currentTimeMillis()
        // Points of a picture taken the other way round cannot be followed into this one.
        if (picture.rotationDegrees != lastRotationDegrees) {
            reset()
            lastRotationDegrees = picture.rotationDegrees
        }
        val upright = picture.upright()
        val frame = upright?.let(NoisyPicture::smoothed)
        // Grain moves the points by a good part of a pixel: small moves then mean nothing.
        val grainy = frame !== upright
        val minMovePx = if (grainy) GRAINY_MOVE_PX else CLEAR_MOVE_PX
        if (frame == null) {
            onGeometricResult?.invoke(
                GeometricVisionResult(
                    detectedFeaturesCount = 0, trackedFeaturesCount = 0, validFlowCount = 0,
                    foeX = picture.width / 2f, foeY = picture.height / 2f, isDivergent = false, foeConfidence = 0f,
                    ttcResult = RegionalTtcResult(
                        left = SectorTtc("LEFT", null, null, SectorRisk.SAFE, 0),
                        center = SectorTtc("CENTER", null, null, SectorRisk.SAFE, 0),
                        right = SectorTtc("RIGHT", null, null, SectorRisk.SAFE, 0),
                    ),
                    processingTimeMs = System.currentTimeMillis() - startTimeMs,
                    geometryTrust = GeometryTrustLevel.UNTRUSTED,
                    problem = PHONE_UPRIGHT,
                ),
            )
            return VisionOutput(
                frameSequence = picture.sequenceNumber,
                timestampNs = picture.timestampNs,
                processingTimeMs = System.currentTimeMillis() - startTimeMs,
            )
        }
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
        // Without a single point before a blank wall it still goes on: the turn by the gyro must not be lost.
        if (prev == null) {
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
        val gyroTurn = if (freshGyro) gyroTurnProvider?.invoke(prev.timestampNs, frame.timestampNs) else null
        val gyroFlow = TurnFlow(
            yawRad = gyroTurn?.yawRad?.toFloat() ?: ((yawRateNow + lastYawRate) / 2f * stepSec),
            f = focal, cx = frame.width / 2f, cy = frame.height / 2f,
            pitchRad = gyroTurn?.pitchRad?.toFloat() ?: 0f, rollRad = gyroTurn?.rollRad?.toFloat() ?: 0f,
        )
        // Taking the turn out of the flow leaves both pictures as seen in the direction of the first one.
        val imuAtPrevious = if (gyroTurn == null) imuReading
            else imuReading?.copy(pitchDeg = imuReading.pitchDeg - Math.toDegrees(gyroTurn.pitchRad).toFloat())
        lastYawRate = yawRateNow
        val smallPrev = previousSmall ?: SmallImage.of(prev)
        val smallNow = SmallImage.of(frame)
        previousSmall = smallNow
        val rawVectors = if (tracker is LucasKanadeOpticalFlow && smallPrev != null && smallNow != null) {
            val lk = if (grainy) grainyTracker else tracker
            NativeVision.track(lk, prev, frame, smallPrev, smallNow, currentPointsToTrack, gyroFlow::dx, gyroFlow::dy) ?: lk.trackFrom(prev, frame, currentPointsToTrack) { p ->
                SmallImage.coarse(smallPrev, smallNow, p.x, p.y, gyroFlow.dx(p.x, p.y), gyroFlow.dy(p.x, p.y))
            }
        } else tracker.track(prev, frame, currentPointsToTrack)

        // Step 2: Validate flow vectors and filter noise/bounds/IQR outliers
        val validation = validator.validate(rawVectors, frame.width, frame.height, if (freshGyro) { x, y -> Pair(gyroFlow.dx(x, y), gyroFlow.dy(x, y)) } else null)
        val validVectors = validation.validVectors

        // Step 3: RANSAC geometric flow consensus filtering
        // Where the camera looks must be the same for every step below.
        val pitchNowDeg = geoNow?.let { DistanceEstimator.cameraPitchDeg(it, imuAtPrevious) } ?: 0f
        val horizonY = frame.height / 2f - (geoNow?.let { it.focalPxY(frame.height) * kotlin.math.tan(Math.toRadians(pitchNowDeg.toDouble())).toFloat() } ?: 0f)
        // The floor itself tells what the gyro cannot, but only a phone that rocks is asked for it.
        if (gyroTurn != null && max(abs(gyroTurn.pitchRad), abs(gyroTurn.rollRad)) > ROCKING_RAD) rockingUntilNs = frame.timestampNs + ROCKING_HOLD_NS
        val shake = if (geoNow == null || !geoNow.isCalibrated || gyroTurn == null || frame.timestampNs > rockingUntilNs) null else FloorShake.fit(
            validVectors, gyroFlow, Math.toRadians(pitchNowDeg.toDouble()).toFloat(),
            geoNow.heightM, geoNow.focalPxY(frame.height),
        )
        val turnFlow = if (shake == null) gyroFlow else TurnFlow(
            gyroFlow.yawRad + shake.yawRad, focal, gyroFlow.cx, gyroFlow.cy, gyroFlow.pitchRad + shake.pitchRad, gyroFlow.rollRad + shake.rollRad,
        )
        val shakenFoe = shake?.foe()
        val ransacResult = if (freshGyro) EgoFlowFilter.filter(validVectors, turnFlow, shakenFoe?.first ?: (frame.width / 2f), shakenFoe?.second ?: horizonY)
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
            v.copy(currX = v.currX - turnFlow.dx(v.prevX, v.prevY), currY = v.currY - turnFlow.dy(v.prevX, v.prevY))
        }

        val floorVectors = if (shake == null) motionVectors else motionVectors.map(shake::level)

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
        // Shaken or grainy pictures give a point that jumps about; then the way the camera is mounted says it better.
        val knownFoe = shakenFoe ?: if (grainy && freshGyro && geoNow != null) Pair(frame.width / 2f, horizonY) else null
        val foe = (if (knownFoe == null) rawFoe else rawFoe.copy(x = knownFoe.first, y = knownFoe.second))
            .copy(confidence = (rawFoe.confidence * foeDampingFactor).coerceIn(0.0f, 1.0f))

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
                vectors = floorVectors,
                geometry = geometry,
                // Same pitch rule as DistanceEstimator: with an un-levelled IMU the IMU pitch is
                // absolute and already contains the mount tilt (avoid double counting).
                imuPitchDeg = DistanceEstimator.cameraPitchDeg(geometry, imuAtPrevious.takeIf { isFreshImu }) - geometry.mountPitchDeg,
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
        val floor = splitFloor(prev, motionVectors, cameraGeometry, pitchNowDeg, measuredForwardSpeedMps, measuredDtSec, foe.x, foe.y, frame.width, frame.height, minMovePx, grainy)
        val rawTtc = ttcEstimator.estimate(
            vectors = if (grainy) floor.aboveFloor.filter { it.length >= minMovePx } else floor.aboveFloor,
            strayPoints = if (grainy) 2 else 0,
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

        val leftNow = SectorClearancePolicy.decide(
            sectorTtc = ttc.left,
            floorSeenToM = floor.left,
            sectorInlierCount = sectorLeftFeatures,
            isStationaryBootstrap = isStationaryBootstrap,
            stationaryConfidence = (stationaryBaseConf * 0.85f).coerceIn(0f, 1f),
            movingConfidence = movingConf,
            measuredForwardSpeedMps = measuredForwardSpeedMps,
            safeTtcThresholdSec = safeTtcSec,
        )
        val centerNow = SectorClearancePolicy.decide(
            sectorTtc = ttc.center,
            floorSeenToM = floor.center,
            sectorInlierCount = sectorCenterFeatures,
            isStationaryBootstrap = isStationaryBootstrap,
            stationaryConfidence = stationaryBaseConf,
            movingConfidence = movingConf,
            measuredForwardSpeedMps = measuredForwardSpeedMps,
            safeTtcThresholdSec = safeTtcSec,
        )
        val rightNow = SectorClearancePolicy.decide(
            sectorTtc = ttc.right,
            floorSeenToM = floor.right,
            sectorInlierCount = sectorRightFeatures,
            isStationaryBootstrap = isStationaryBootstrap,
            stationaryConfidence = (stationaryBaseConf * 0.85f).coerceIn(0f, 1f),
            movingConfidence = movingConf,
            measuredForwardSpeedMps = measuredForwardSpeedMps,
            safeTtcThresholdSec = safeTtcSec,
        )
        // Standing still measures no distance: what was seen before stays in the way.
        val memory = spatialMapper?.obstacles
        if (cameraGeometry != null) memory?.cameraAheadM = cameraGeometry.aheadM
        val poseBefore = localizer?.localPoseFlow?.value
        fun remembered(fromLens: SectorClearanceDecision, sector: CorridorSector): SectorClearanceDecision {
            // The map counts from the middle of the rover.
            val decision = if (isStationaryBootstrap || cameraGeometry == null) fromLens else SectorClearancePolicy.countedFrom(fromLens, 0f, cameraGeometry.aheadM)
            if (memory == null || poseBefore == null) return decision
            val nearestM = memory.nearestAheadM(poseBefore, MapCoordinateTransformer.azimuthDeg(sector), startTimeMs)
            return SectorClearancePolicy.withMemory(decision, nearestM)
        }
        val leftDecision = remembered(leftNow, CorridorSector.LEFT)
        val centerDecision = remembered(centerNow, CorridorSector.CENTER)
        val rightDecision = remembered(rightNow, CorridorSector.RIGHT)

        // In the map, a way past it can be chosen. Anything that seems nearer than what is remembered is not in there.
        val knownAheadM = poseBefore?.let { memory?.nearestAheadM(it, 0f, startTimeMs) }
        val isKnownThingAhead = knownAheadM != null && centerNow.confidence >= MIN_KNOWN_CONFIDENCE &&
            centerNow.featureCount >= SectorClearancePolicy.MIN_SECTOR_FEATURES && centerNow.clearanceM >= minOf(knownAheadM - KNOWN_NEARER_M, SectorClearancePolicy.MIN_ROOM_M)

        // Distance is time to contact times speed: while the rover starts, stops or turns there is little
        // speed to measure with, and a free way looks short. A thing that is near shows a short time.
        val soonestSec = minOf(ttc.minTtcSec ?: Float.MAX_VALUE, ttc.center.fewPointsTtcSec ?: Float.MAX_VALUE)
        val isTooSlowToMeasure = measuredForwardSpeedMps == null || measuredForwardSpeedMps * safeTtcSec < SectorClearancePolicy.MIN_ROOM_M * 1.5f
        val isWayAheadUnmeasured = isTooSlowToMeasure && !isStationaryBootstrap && soonestSec > SectorClearancePolicy.HAZARD_TTC_SEC &&
            (knownAheadM == null || knownAheadM >= SectorClearancePolicy.MIN_ROOM_M)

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

        // Driving needs the room in front of the rover, not in front of the lens. While standing nothing
        // was measured: the creep zone is an allowance, not a distance from the lens.
        fun roomAhead(ev: VisualFreeSpaceEvidence, fromLens: SectorClearanceDecision): VisualFreeSpaceEvidence {
            if (isStationaryBootstrap || cameraGeometry == null) return ev
            val room = SectorClearancePolicy.countedFrom(fromLens, ObstacleMemory.FRONT_AHEAD_M, cameraGeometry.aheadM)
            return ev.copy(clearanceDistanceM = minOf(ev.clearanceDistanceM, room.clearanceM))
        }
        val fusedFreeSpace = freeSpaceEstimator.estimateFromVision(
            left = roomAhead(evLeft, leftNow),
            center = roomAhead(evCenter, centerNow),
            right = roomAhead(evRight, rightNow),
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

        if (shake != null && motionEstimate.motionState == MotionState.FORWARD_TRANSLATION) {
            localizer?.motionEstimator?.tiltLearner?.addRocking(shake.forwardM, shake.tiltStepM, shake.tiltGain)
        }

        // Step 14: Visual-Inertial Localization & Local Spatial Mapping
        val localPose = localizer?.update(
            ransacResult = ransacResult,
            foe = foe,
            compensatedFlow = compensatedFlow.copy(compensatedVectors = floorVectors, isShakeTakenOut = shake != null),
            gyroTurnRad = gyroTurn?.headingRad(cameraGeometry?.let { DistanceEstimator.cameraPitchDeg(it, imuReading) } ?: 0f)
                .let { said -> if (gyroLearner == null) said else gyroLearner.turn(said, prev.timestampNs, frame.timestampNs) }?.toFloat(),
            motionState = motionEstimate.motionState,
            geometryTrust = geometryTrust.trustLevel,
            imageWidth = frame.width,
            imageHeight = frame.height,
            dtSec = dtSec,
            timestampNs = frame.timestampNs,
            imuReading = if (isFreshImu) imuAtPrevious else null,
            isFreshImu = isFreshImu,
            frame = frame,
            keyframes = spatialMapper?.spatialMap?.storedKeyframes ?: emptyList(),
            cameraGeometry = cameraGeometry,
            commandedMotion = commandedMotion,
            nowMs = System.currentTimeMillis(),
        )

        // The cells keep what the last pictures showed. In a fast turn that is another direction.
        val isTurningFast = abs(yawRateNow) > MAX_MEMORY_TURN_RAD_S
        if (localPose != null && memory != null && measuredForwardSpeedMps != null && !isTurningFast) {
            memory.floorSeen(localPose, floor.floorPoints, startTimeMs)
            memory.add(floor.obstacles, localPose, startTimeMs)
        }

        val steady = geoNow?.takeIf { it.isCalibrated && gyroTurn != null && abs(gyroTurn.yawRad) < WALL_FEET_TURN_RAD }
        if (localPose != null && memory != null && steady != null) {
            val legs = LegFinder.find(frame, steady, pitchNowDeg, ObstacleMemory.MAX_LEG_RANGE_M)
            if (legs.isNotEmpty()) memory.addLegs(legs.map { ObstaclePoint(it.foot.xM, it.foot.yM) }, localPose, startTimeMs)
        }

        val mapState = if (localPose != null && spatialMapper != null) {
            spatialMapper.updateFromVision(
                occupancyCells = if (isTurningFast) emptyList() else occupancyGrid.cells,
                roverPose = localPose,
                landmarks = localizer.landmarkManager.activeLandmarks,
                timestampNs = frame.timestampNs,
                floorSeen = if (isTurningFast) emptyList() else floor.floorPoints,
                cameraHeightM = cameraGeometry?.heightM ?: 0f,
            )
        } else null

        val wallFeet = steady?.let { WallFoot.find(frame, it, pitchNowDeg, WALL_FEET_M, rawVectors.map { v -> v.currX to v.currY }) }
        if (steady != null && localPose != null && memory != null && wallFeet != null) places?.look(localPose, startTimeMs) {
            floorPicture(frame, steady, pitchNowDeg, wallFeet, memory.positions(localPose, startTimeMs), localPose)
        }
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
            isKnownThingAhead = isKnownThingAhead,
            isWayAheadUnmeasured = isWayAheadUnmeasured,
            isStandingAllowance = isStationaryBootstrap,
            isTurnMeasured = gyroTurn != null,
            wallFeet = wallFeet,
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
        rockingUntilNs = 0L
        previousPoints = emptyList()
        lastMeasuredForwardSpeedMps = null
        motionEstimator.reset()
        occupancyGrid.reset()
    }

    /** Points above the floor, and how far the floor was seen to be empty per sector (null = not seen). */
    internal data class FloorSplit(
        val aboveFloor: List<FlowVector>, val left: Float?, val center: Float?, val right: Float?,
        /** Measured places of the points above the floor. */
        val obstacles: List<ObstaclePoint> = emptyList(),
        /** Places where the floor itself was seen. */
        val floorPoints: List<ObstaclePoint> = emptyList(),
    )

    /**
     * Separates points that lie on the floor. With a measured forward step the expansion of a point
     * gives its distance; the floor seen at that image row has a known distance too. Without a
     * measured speed nothing counts as floor.
     *
     * Where the floor is seen nothing stands in between, so floor points are evidence of free space
     * up to their distance. The third farthest one counts, with the tolerance of the test taken off.
     *
     * [NativeSplit] does the same in Rust: change both.
     */
    internal fun splitFloor(
        picture: CameraFrame, vectors: List<FlowVector>, geometry: io.github.invinciblexray.andropi.core.model.CameraGeometry?, pitchDeg: Float,
        speedMps: Float?, dtSec: Float?, foeX: Float, foeY: Float, width: Int, height: Int, minMovePx: Float, grainy: Boolean,
    ): FloorSplit {
        // Asked with every picture, so that the comparison starts before the rover drives.
        val isRust = NativeSplit.isAvailable
        if (geometry == null || speedMps == null || dtSec == null || speedMps < SectorClearancePolicy.MIN_MEASURED_SPEED_MPS) {
            return FloorSplit(vectors, null, null, null)
        }
        val fy = geometry.focalPxY(height)
        val fx = geometry.focalPxX(width)
        val radius = (if (grainy) grainyTracker else tracker as? LucasKanadeOpticalFlow ?: grainyTracker).windowRadius
        if (isRust) {
            NativeSplit.splitNow(picture, vectors, geometry, pitchDeg, speedMps, dtSec, foeX, foeY, width, height, minMovePx, grainy, radius)?.let { return it }
        }
        val obstacles = ArrayList<ObstaclePoint>()
        val floorRanges = Array(3) { ArrayList<Float>() }
        val floorPoints = ArrayList<ObstaclePoint>()
        val above = vectors.filter { v ->
            val decl = Math.toRadians(pitchDeg.toDouble()) + kotlin.math.atan(((v.prevY - height / 2f) / fy).toDouble())
            val rx = v.prevX - foeX; val ry = v.prevY - foeY
            val r = kotlin.math.hypot(rx, ry)
            if (r < 8f) return@filter true
            val rDot = (v.dx * rx + v.dy * ry) / r
            if (rDot < 0.25f) return@filter true
            val rangeM = speedMps * dtSec * r / rDot
            val looksDown = decl >= Math.toRadians(3.0)
            val floorM = if (looksDown) geometry.heightM / kotlin.math.tan(decl) else Double.MAX_VALUE
            val isAbove = rangeM < FLOOR_TOLERANCE * floorM
            val stepM = speedMps * dtSec
            // Where it stands is asked more strictly than whether the way ahead is free: a wrong place is remembered.
            val expansion = Expansion.of(picture, v.prevX, v.prevY, rx, ry, v.dx, v.dy, radius)
            val placeM = if (expansion == null || expansion <= 0) Double.MAX_VALUE else stepM / expansion
            val movePx = (expansion ?: 0.0) * r
            val topM = geometry.heightM - placeM * kotlin.math.tan(decl)
            // Grain can lift a floor point a little; a real thing moves clearly more than the floor behind it.
            val overFloorPx = movePx - stepM * r / floorM
            val stands = placeM < FLOOR_TOLERANCE * floorM && movePx >= minMovePx && (!grainy || overFloorPx >= minMovePx) &&
                placeM <= ObstacleMemory.MAX_RANGE_M && topM in MIN_OBSTACLE_HEIGHT_M..MAX_OBSTACLE_HEIGHT_M
            // The rover drove on during the two pictures.
            // Too little to remember a place by, but no floor either.
            if (stands && movePx >= PLACE_MOVE_PX) obstacles.add(ObstaclePoint((placeM - stepM).toFloat(), (-(v.prevX - width / 2f) / fx * placeM).toFloat()))
            if (!looksDown) return@filter true
            // A move of less than half a pixel is too small to tell the floor from a box.
            if (!isAbove && !stands && rangeM <= floorM / FLOOR_TOLERANCE && rDot >= minMovePx) {
                val sector = if (v.prevX < width * 0.33f) 0 else if (v.prevX > width * 0.67f) 2 else 1
                val surelyM = (FLOOR_TOLERANCE * floorM).toFloat()
                floorRanges[sector].add(surelyM)
                floorPoints.add(ObstaclePoint(surelyM, -(v.prevX - width / 2f) / fx * surelyM))
            }
            isAbove
        }
        // Close to a wall no floor is in view and the measured speed comes from the wall itself. Some
        // wall points then look like floor, but only in a narrow band of distances.
        val all = floorRanges.flatMap { it }.sorted()
        if (all.size < 5 || all[all.size - 2] < MIN_FLOOR_SPAN * all[1]) return FloorSplit(above, null, null, null, obstacles)
        fun emptyUpTo(ranges: List<Float>) = ranges.sortedDescending().getOrNull(2)
        return FloorSplit(above, emptyUpTo(floorRanges[0]), emptyUpTo(floorRanges[1]), emptyUpTo(floorRanges[2]), obstacles, floorPoints)
    }

    /** The picture for [io.github.invinciblexray.andropi.localization.KnownPlaces]: every column only as far as nothing is known to stand on its floor. */
    private fun floorPicture(
        frame: CameraFrame, g: CameraGeometry, pitchDeg: Float, seen: WallFoot.Seen, things: List<Pair<Float, Float>>, pose: io.github.invinciblexray.andropi.localization.LocalPose,
    ): io.github.invinciblexray.andropi.localization.KnownPlaces.Picture? {
        val luma = frame.luma ?: return null
        val fx = g.focalPxX(frame.width)
        val pitch = Math.toRadians(pitchDeg.toDouble())
        // A column that says nothing has a pattern above the horizon. What stands there the map knows by its points, see below.
        val free = FloatArray(WallFoot.COLUMNS) { FLOOR_TO_M }
        fun column(ahead: Float, left: Float): Int {
            val depth = (ahead - g.aheadM) * kotlin.math.cos(pitch) + g.heightM * kotlin.math.sin(pitch)
            return if (depth <= 0.05) -1 else kotlin.math.floor((frame.width / 2f - left / depth * fx) * WallFoot.COLUMNS / frame.width).toInt()
        }
        for (p in seen.feet + seen.joined) column(p.xM, p.yM).takeIf { it in free.indices }?.let { free[it] = minOf(free[it], p.xM - CLEAR_OF_THINGS_M) }
        val yaw = Math.toRadians(pose.yawDeg.toDouble())
        for ((x, y) in things) {
            val dx = x - pose.xM
            val dy = y - pose.yM
            val ahead = (dx * kotlin.math.cos(yaw) + dy * kotlin.math.sin(yaw)).toFloat()
            val left = (-dx * kotlin.math.sin(yaw) + dy * kotlin.math.cos(yaw)).toFloat()
            // As wide as its near edge looks.
            val near = ahead - CLEAR_OF_THINGS_M
            val from = column(near, left + CLEAR_OF_THINGS_M)
            val to = column(near, left - CLEAR_OF_THINGS_M)
            if (near > g.aheadM) for (c in from.coerceAtLeast(0)..to.coerceAtMost(free.lastIndex)) free[c] = minOf(free[c], near)
        }
        if (free.none { it > g.aheadM }) return null
        return io.github.invinciblexray.andropi.localization.KnownPlaces.Picture(
            luma, frame.width, frame.height, fx.toDouble(), g.focalPxY(frame.height).toDouble(), g.heightM.toDouble(), pitchDeg.toDouble(), g.aheadM.toDouble(), free,
        )
    }

    private companion object {
        const val PHONE_UPRIGHT = "The phone is upright. Mount it sideways (landscape)."
        /** A rocking phone turns more than this (0.1 degrees) between two pictures. */
        /** Picture and heading belong together only while it stands or drives straight on. */
        private const val WALL_FEET_TURN_RAD = 0.01
        private const val WALL_FEET_M = 0.9f
        /** The floor right before and beside a thing may be its shadow, or already the thing. */
        private const val CLEAR_OF_THINGS_M = 0.05f
        private const val FLOOR_TO_M = 0.9f
        const val ROCKING_RAD = 0.0017
        const val ROCKING_HOLD_NS = 500_000_000L
        const val CLEAR_MOVE_PX = 0.5f
        /**
         * To remember where something stands. Of the points that moved less, nearly half stood somewhere else (55 drives:
         * 1835 right, 1491 wrong; above it 38112 right, 2642 wrong): a wall 3 m away closed a goal 0.7 m ahead.
         */
        const val PLACE_MOVE_PX = 1.0f
        /** Below this the free space estimator calls a direction unknown. */
        const val MIN_KNOWN_CONFIDENCE = 0.15f
        const val KNOWN_NEARER_M = 0.10f
        const val GRAINY_MOVE_PX = 1.2f
        const val FLOOR_TOLERANCE = 0.8
        const val MIN_OBSTACLE_HEIGHT_M = 0.03
        const val MAX_OBSTACLE_HEIGHT_M = 0.60
        /** Turning faster than this, the distances of single points are too rough to remember. */
        const val MAX_MEMORY_TURN_RAD_S = 0.3f
        /** More than the band a wall can fake, which is 1 / (FLOOR_TOLERANCE squared) = 1.56. */
        const val MIN_FLOOR_SPAN = 1.6f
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
    /** Empty floor alone allows creeping, not full speed. */
    const val MAX_FLOOR_CLEARANCE_M = 1.0f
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

    /**
     * Room in front of the rover below which it does not even creep. With 0.40 m it went so near to a
     * box that it got stuck beside it more often (3 of 6 simulated drives arrived, 5 of 6 with 0.50 m).
     */
    const val MIN_ROOM_M = 0.50f

    /** The nearest place the grid knows; anything nearer would not be marked at all. */
    private const val GRID_START_M = 0.2f

    /**
     * The same distance counted from a point [fromM] ahead of the middle of the rover. A lens behind that
     * point sees further than there is room; one ahead of it gains nothing.
     */
    fun countedFrom(now: SectorClearanceDecision, fromM: Float, lensAheadM: Float): SectorClearanceDecision {
        val behindM = fromM - lensAheadM
        if (behindM <= 0f || now.clearanceM <= GRID_START_M) return now
        return now.copy(clearanceM = maxOf(GRID_START_M, now.clearanceM - behindM))
    }

    /** A place known to be occupied ([nearestM] ahead) takes back every claim of free space. */
    fun withMemory(now: SectorClearanceDecision, nearestM: Float?): SectorClearanceDecision = when {
        nearestM == null -> now
        nearestM < MIN_ROOM_M -> SectorClearanceDecision(confidence = 0f, clearanceM = 0f, featureCount = now.featureCount)
        else -> now.copy(clearanceM = minOf(now.clearanceM, nearestM))
    }

    fun decide(
        sectorTtc: SectorTtc,
        sectorInlierCount: Int,
        isStationaryBootstrap: Boolean,
        stationaryConfidence: Float,
        movingConfidence: Float,
        measuredForwardSpeedMps: Float?,
        safeTtcThresholdSec: Float,
        /** The floor was seen to be empty up to here (null = not seen). */
        floorSeenToM: Float? = null,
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
        val nearestTtcSec = sectorTtc.minTtcSec ?: sectorTtc.fewPointsTtcSec
        if (nearestTtcSec != null && nearestTtcSec <= HAZARD_TTC_SEC) {
            // One or two near points: maybe an obstacle with little texture. Not clear, not measured.
            return SectorClearanceDecision(confidence = 0.0f, clearanceM = 0.0f, featureCount = sectorTtc.featureCount)
        }
        val ttcClearanceM = (minOf(safeTtcThresholdSec, nearestTtcSec ?: safeTtcThresholdSec) * v).coerceIn(0.0f, MAX_MEASURED_CLEARANCE_M)
        if (floorSeenToM == null) return SectorClearanceDecision(conf, ttcClearanceM, sectorTtc.featureCount)

        // The empty floor is a distance by itself, also when the rover is slow. Nothing above the
        // floor may be nearer than that.
        val floorClearanceM = minOf(floorSeenToM, MAX_FLOOR_CLEARANCE_M, nearestTtcSec?.let { it * v } ?: Float.MAX_VALUE)
        val enoughTtcPoints = sectorTtc.minTtcSec != null
        return SectorClearanceDecision(
            confidence = conf,
            clearanceM = if (enoughTtcPoints) maxOf(ttcClearanceM, floorClearanceM) else floorClearanceM,
            featureCount = maxOf(sectorTtc.featureCount, sectorInlierCount),
        )
    }
}

