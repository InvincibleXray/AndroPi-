package io.github.invinciblexray.andropi.fusion

import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.nav.avoidance.AvoidanceAction
import io.github.invinciblexray.andropi.nav.avoidance.LocalObstacleAvoidance
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.MotionState
import io.github.invinciblexray.andropi.vision.RecommendedCorridor
import io.github.invinciblexray.andropi.vision.SectorRisk
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class GeometricFreeSpaceEstimatorTest {

    private val estimator = GeometricFreeSpaceEstimator(
        eStopDistanceM = 0.5f,
        cautionDistanceM = 1.5f,
        maxCorridorRangeM = 4.0f,
    )

    private fun makeResult(sector: CorridorSector, agreement: CrossCheckAgreement, dist: Float?, conf: Float = 0.8f): SectorCrossCheckResult {
        return SectorCrossCheckResult(
            sector = sector,
            agreement = agreement,
            physicalRangeM = dist,
            visualTtcSec = null,
            confidence = conf,
            description = "Test result",
        )
    }

    @Test
    fun estimate_allClear_confirmsClearAhead() {
        val left = makeResult(CorridorSector.LEFT, CrossCheckAgreement.CONSISTENT_CLEAR, 3.5f)
        val center = makeResult(CorridorSector.CENTER, CrossCheckAgreement.CONSISTENT_CLEAR, 3.5f)
        val right = makeResult(CorridorSector.RIGHT, CrossCheckAgreement.CONSISTENT_CLEAR, 3.5f)

        val freeSpace = estimator.estimate(left, center, right)

        assertTrue("Center should be clear ahead", freeSpace.isClearAhead)
        assertEquals(FreeSpaceClearance.CLEAR_WITH_CONFIDENCE, freeSpace.center.clearance)
        assertEquals(3.5f, freeSpace.center.clearDistanceM, 0.001f)
    }

    @Test
    fun estimate_centerBlocked_reportsNotClearAhead() {
        val left = makeResult(CorridorSector.LEFT, CrossCheckAgreement.CONSISTENT_CLEAR, 3.5f)
        val center = makeResult(CorridorSector.CENTER, CrossCheckAgreement.CONSISTENT_OBSTACLE, 0.8f)
        val right = makeResult(CorridorSector.RIGHT, CrossCheckAgreement.CONSISTENT_CLEAR, 3.5f)

        val freeSpace = estimator.estimate(left, center, right)

        assertFalse("Center obstacle must block isClearAhead", freeSpace.isClearAhead)
        assertEquals(FreeSpaceClearance.BLOCKED, freeSpace.center.clearance)
        assertEquals(0.8f, freeSpace.center.clearDistanceM, 0.001f)
    }

    @Test
    fun estimate_unknownIsNotSafe() {
        // Missing sensor coverage in center
        val left = makeResult(CorridorSector.LEFT, CrossCheckAgreement.CONSISTENT_CLEAR, 3.5f)
        val center = makeResult(CorridorSector.CENTER, CrossCheckAgreement.UNKNOWN, null, 0.0f)
        val right = makeResult(CorridorSector.RIGHT, CrossCheckAgreement.CONSISTENT_CLEAR, 3.5f)

        val freeSpace = estimator.estimate(left, center, right)

        // UNKNOWN IS NOT SAFE rule
        assertFalse("Unknown center sector must NEVER be marked clear ahead", freeSpace.isClearAhead)
        assertEquals(FreeSpaceClearance.UNKNOWN, freeSpace.center.clearance)
        assertEquals(0.0f, freeSpace.center.clearDistanceM, 0.001f)
        assertEquals(0.0f, freeSpace.center.confidence, 0.001f)
    }

    private fun evidence(sector: CorridorSector, distanceM: Float, confidence: Float = 0.8f) = VisualFreeSpaceEvidence(
        sector = sector, confidence = confidence, isFresh = true, clearanceDistanceM = distanceM,
        risk = SectorRisk.SAFE, featureCount = 20, isDivergent = true,
    )

    private fun corridorFor(center: Float, motion: MotionState = MotionState.STATIONARY, confidence: Float = 0.8f) =
        estimator.estimateFromVision(
            evidence(CorridorSector.LEFT, 0.3f), evidence(CorridorSector.CENTER, center, confidence), evidence(CorridorSector.RIGHT, 0.3f), motion,
        ).recommendedCorridor

    @Test
    fun onlyTheNearZoneClear_allowsCreepingAhead_andNothingMore() {
        assertEquals(RecommendedCorridor.CENTER_CREEP, corridorFor(0.5f))
        assertEquals("too close", RecommendedCorridor.NONE_AVAILABLE, corridorFor(0.4f))
        assertEquals("not sure enough", RecommendedCorridor.NONE_AVAILABLE, corridorFor(0.5f, confidence = 0.3f))
        assertEquals(RecommendedCorridor.NONE_AVAILABLE, corridorFor(0.5f, MotionState.VISUAL_TRACKING_LOST))

        val world = NavigationWorldModel(
            pose = LocalPose(trackingState = TrackingQuality.TRACKING), spatialMap = LocalSpatialMap(),
            geometryTrust = GeometryTrustLevel.TRUSTED, recommendedCorridor = RecommendedCorridor.CENTER_CREEP,
            timestampMs = System.currentTimeMillis(),
        )
        val action = LocalObstacleAvoidance().evaluate(world)
        assertTrue("creep speed only: $action", action is AvoidanceAction.SlowDown && action.speedLimitMps <= 0.12f)
    }
}
