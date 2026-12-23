package io.github.invinciblexray.andropi.vision

/**
 * Risk classification level for spatial sectors ahead of the rover.
 */
enum class SectorRisk {
    SAFE,
    CAUTION,
    WARNING,
    CRITICAL
}

/**
 * Time-To-Collision estimation for a single spatial sector.
 */
data class SectorTtc(
    val sectorName: String, // "LEFT", "CENTER", "RIGHT"
    val medianTtcSec: Float?,
    val minTtcSec: Float?,
    val risk: SectorRisk,
    val featureCount: Int,
    /** Shortest time of one or two points: too few to call it a hazard, enough to not call it clear. */
    val fewPointsTtcSec: Float? = null,
)

/**
 * Comprehensive 3-sector Time-To-Collision assessment.
 */
data class RegionalTtcResult(
    val left: SectorTtc,
    val center: SectorTtc,
    val right: SectorTtc,
    val criticalSector: String? = null,
    val minTtcSec: Float? = null,
    val overallRisk: SectorRisk = SectorRisk.SAFE,
)

/**
 * Discrete deterministic motion state derived from visual-inertial sensor fusion.
 */
enum class MotionState {
    STATIONARY,
    FORWARD_TRANSLATION,
    BACKWARD_TRANSLATION,
    TURNING_LEFT,
    TURNING_RIGHT,
    COMBINED_MOTION,
    VISUAL_TRACKING_LOST,
    IMU_ONLY,
    UNKNOWN
}

/**
 * Cross-sensor agreement state between camera optical flow and phone IMU.
 */
enum class VisualImuConsistency {
    CONSISTENT,
    PARTIALLY_CONSISTENT,
    CONFLICTING,
    INSUFFICIENT_DATA
}

/**
 * Operational trustworthiness level of camera and scene geometry.
 */
enum class GeometryTrustLevel {
    TRUSTED,
    DEGRADED,
    UNTRUSTED
}

/**
 * Recommended traversable ground corridor for the rover.
 */
enum class RecommendedCorridor {
    CENTER,
    LEFT_DETOUR,
    RIGHT_DETOUR,
    /** Only the near zone ahead is confirmed clear: creep speed only. */
    CENTER_CREEP,
    NONE_AVAILABLE
}

/**
 * Summary of the local 2D visual occupancy grid ahead of the rover.
 */
data class VisualOccupancySummary(
    val occupiedCellsCount: Int,
    val freeCellsCount: Int,
    val uncertainCellsCount: Int,
    val nearestHazardDistanceM: Float?,
    val centerClearanceM: Float,
)

/**
 * Full output of the lightweight geometric vision and visual-inertial motion pipeline pass.
 */
data class GeometricVisionResult(
    val detectedFeaturesCount: Int,
    val trackedFeaturesCount: Int,
    val validFlowCount: Int,
    val foeX: Float,
    val foeY: Float,
    val isDivergent: Boolean,
    val foeConfidence: Float,
    val ttcResult: RegionalTtcResult,
    val processingTimeMs: Long,
    val motionState: MotionState = MotionState.UNKNOWN,
    val consistency: VisualImuConsistency = VisualImuConsistency.INSUFFICIENT_DATA,
    val motionConfidence: Float = 0.0f,
    val inlierCount: Int = 0,
    val rotationalDps: Float = 0.0f,
    val isImuAvailable: Boolean = false,
    val ransacIterations: Int = 0,
    val freeSpace: io.github.invinciblexray.andropi.fusion.FusedFreeSpace? = null,
    val occupancySummary: VisualOccupancySummary? = null,
    val geometryTrust: GeometryTrustLevel = GeometryTrustLevel.UNTRUSTED,
    val recommendedCorridor: RecommendedCorridor = RecommendedCorridor.NONE_AVAILABLE,
    val localPose: io.github.invinciblexray.andropi.localization.LocalPose? = null,
    val mapState: io.github.invinciblexray.andropi.mapping.LocalMapState? = null,
    /** Operator text when the pictures cannot be used at all, null = nothing wrong. */
    val problem: String? = null,
    /** The way ahead is closed by a remembered thing and by nothing nearer that is not in the map. */
    val isKnownThingAhead: Boolean = false,
    /** This picture says nothing about the way ahead: no speed was measured, and nothing hints at a thing there. */
    val isWayAheadUnmeasured: Boolean = false,
    /** Taken standing still: that the way ahead is free is an allowance for the first centimetres, not a measurement. */
    val isStandingAllowance: Boolean = false,
    /** The gyro itself measured the turn from the last picture to this one. */
    val isTurnMeasured: Boolean = false,
    /** Where upright things near it meet the floor ([WallFoot]), from the middle of the rover; null when not looked for in a turn. */
    val wallFeet: WallFoot.Seen? = null,
) {
    /**
     * Only that: hardly a point to follow, as before a plain wall, and the gyro measured the turn since the last
     * picture. Many points that do not fit the gyro are something else: a hand or a person moves there.
     */
    val isNothingToFollow: Boolean
        get() = geometryTrust == GeometryTrustLevel.UNTRUSTED && problem == null && isTurnMeasured &&
            validFlowCount < SceneGeometryAssessor.MIN_DEGRADED_INLIERS && consistency != VisualImuConsistency.CONFLICTING
}

