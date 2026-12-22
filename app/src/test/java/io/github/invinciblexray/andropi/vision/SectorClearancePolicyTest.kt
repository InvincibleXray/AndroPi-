package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.fusion.CorridorSector
import io.github.invinciblexray.andropi.fusion.VisualFreeSpaceEvidence
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * F1: free-space clearance while MOVING must come from TTC x MEASURED forward speed only.
 * Hazards must still be marked OCCUPIED, never farther away than the legacy placement.
 */
class SectorClearancePolicyTest {

    private val safeTtcSec = RegionalTtcEstimator().cautionTtcSec // 5.0 s

    private fun movingDecision(
        ttc: SectorTtc,
        speedMps: Float?,
        sectorInliers: Int = 30,
        movingConfidence: Float = 0.8f,
    ): SectorClearanceDecision = SectorClearancePolicy.decide(
        sectorTtc = ttc,
        sectorInlierCount = sectorInliers,
        isStationaryBootstrap = false,
        stationaryConfidence = 0.0f,
        movingConfidence = movingConfidence,
        measuredForwardSpeedMps = speedMps,
        safeTtcThresholdSec = safeTtcSec,
    )

    private fun toEvidence(sector: CorridorSector, ttc: SectorTtc, d: SectorClearanceDecision) =
        VisualFreeSpaceEvidence(
            sector = sector,
            confidence = d.confidence,
            isFresh = true,
            clearanceDistanceM = d.clearanceM,
            risk = ttc.risk,
            featureCount = d.featureCount,
            isDivergent = true,
            minTtcSec = ttc.minTtcSec,
        )

    private fun noHazardTtc() = SectorTtc("CENTER", null, null, SectorRisk.SAFE, 0)

    @Test
    fun movingNoHazard_measuredSpeed_clearanceIsSafeTtcTimesSpeed() {
        val v = 0.3f
        val d = movingDecision(noHazardTtc(), speedMps = v)
        assertEquals(safeTtcSec * v, d.clearanceM, 0.001f) // 1.5 m
        assertTrue(d.confidence > 0.0f)

        val grid = LocalVisualOccupancyGrid()
        grid.update(listOf(toEvidence(CorridorSector.CENTER, noHazardTtc(), d)), MotionState.FORWARD_TRANSLATION, 0.0f)
        val center = grid.cells.filter { it.sector == CorridorSector.CENTER }
        assertEquals(OccupancyCellState.FREE, center.first { it.ringIndex == 0 }.state)
        assertEquals(OccupancyCellState.FREE, center.first { it.ringIndex == 1 }.state)
        // Ring 2 starts at 1.5 m = the measured bound → not claimed.
        assertTrue(center.first { it.ringIndex == 2 }.state != OccupancyCellState.FREE)
        assertTrue(center.first { it.ringIndex == 3 }.state != OccupancyCellState.FREE)
    }

    @Test
    fun movingNoHazard_highMeasuredSpeed_isCappedAt4m() {
        val d = movingDecision(noHazardTtc(), speedMps = 1.2f)
        assertEquals(SectorClearancePolicy.MAX_MEASURED_CLEARANCE_M, d.clearanceM, 0.0001f)
        assertTrue(d.clearanceM <= 4.0f)
    }

    @Test
    fun movingCaution_usesSectorMinTtcTimesSpeed() {
        val ttc = SectorTtc("CENTER", 4.0f, 3.0f, SectorRisk.CAUTION, 6)
        val d = movingDecision(ttc, speedMps = 0.3f)
        assertEquals(3.0f * 0.3f, d.clearanceM, 0.001f)
    }

    @Test
    fun movingNoHazard_unknownSpeed_nothingFreeBeyondCreepZone() {
        val d = movingDecision(noHazardTtc(), speedMps = null)
        assertEquals(0.0f, d.confidence, 0.0f)
        assertEquals(0.0f, d.clearanceM, 0.0f)

        val grid = LocalVisualOccupancyGrid()
        grid.update(
            CorridorSector.values().map { toEvidence(it, noHazardTtc(), d) },
            MotionState.FORWARD_TRANSLATION,
            0.0f,
        )
        assertTrue(grid.cells.none { it.state == OccupancyCellState.FREE && it.minDistanceM >= SectorClearancePolicy.CREEP_ZONE_M })
        assertTrue("Unknown range → cells stay UNCERTAIN", grid.cells.all { it.state == OccupancyCellState.UNCERTAIN })
    }

    @Test
    fun movingNoHazard_invalidOrTinySpeed_givesNoClearance() {
        listOf(Float.NaN, -0.2f, 0.0f, 0.01f).forEach { v ->
            val d = movingDecision(noHazardTtc(), speedMps = v)
            assertEquals("speed=$v", 0.0f, d.clearanceM, 0.0f)
            assertEquals("speed=$v", 0.0f, d.confidence, 0.0f)
        }
    }

    @Test
    fun movingNoHazard_tooFewSectorFeatures_givesNoClearance() {
        val d = movingDecision(noHazardTtc(), speedMps = 0.3f, sectorInliers = 2)
        assertEquals(0.0f, d.clearanceM, 0.0f)
        assertEquals(0.0f, d.confidence, 0.0f)
    }

    @Test
    fun warningHazard_unknownSpeed_stillMarkedOccupiedAsBefore() {
        // Legacy placement: minTtc 2.0 s x 0.5 → 1.0 m (WARNING band 0.8..1.8) → Ring 1 OCCUPIED.
        val ttc = SectorTtc("CENTER", 2.0f, 2.0f, SectorRisk.WARNING, 8)
        val d = movingDecision(ttc, speedMps = null)
        assertEquals(1.0f, d.clearanceM, 0.001f)
        assertTrue("Hazard evidence must keep its confidence", d.confidence > 0.2f)

        val grid = LocalVisualOccupancyGrid()
        grid.update(listOf(toEvidence(CorridorSector.CENTER, ttc, d)), MotionState.FORWARD_TRANSLATION, 0.0f)
        val ring1 = grid.cells.first { it.sector == CorridorSector.CENTER && it.ringIndex == 1 }
        assertEquals(OccupancyCellState.OCCUPIED, ring1.state)
    }

    @Test
    fun criticalHazard_measuredSpeed_neverPlacedFartherThanLegacy() {
        val ttc = SectorTtc("CENTER", 0.8f, 0.8f, SectorRisk.CRITICAL, 8)
        val legacy = SectorClearancePolicy.hazardClearanceM(SectorRisk.CRITICAL, 0.8f, null) // 0.4 m
        val slow = SectorClearancePolicy.hazardClearanceM(SectorRisk.CRITICAL, 0.8f, 0.3f)   // 0.24 m
        val fast = SectorClearancePolicy.hazardClearanceM(SectorRisk.CRITICAL, 0.8f, 1.2f)   // 0.96 → legacy
        assertEquals(0.4f, legacy, 0.001f)
        assertEquals(0.24f, slow, 0.001f)
        assertEquals(legacy, fast, 0.001f)

        val d = movingDecision(ttc, speedMps = 0.3f)
        val grid = LocalVisualOccupancyGrid()
        grid.update(listOf(toEvidence(CorridorSector.CENTER, ttc, d)), MotionState.FORWARD_TRANSLATION, 0.0f)
        val ring0 = grid.cells.first { it.sector == CorridorSector.CENTER && it.ringIndex == 0 }
        assertEquals(OccupancyCellState.OCCUPIED, ring0.state)
    }

    @Test
    fun safeRiskWithShortMinTtc_isHazard_andPlacedNoFartherThanWarningBand() {
        // Median TTC says SAFE but one feature closes in 2 s: the grid treats it as a hazard.
        // Legacy code placed it at 3.8 m (and freed everything before it); now <= 1.8 m.
        val ttc = SectorTtc("CENTER", 6.0f, 2.0f, SectorRisk.SAFE, 8)
        assertTrue(SectorClearancePolicy.isHazard(ttc.risk, ttc.minTtcSec))
        val d = movingDecision(ttc, speedMps = null)
        assertTrue(d.clearanceM <= 1.8f)
    }

    private fun withFloor(ttc: SectorTtc, speedMps: Float?, floorM: Float?, inliers: Int = 12) = SectorClearancePolicy.decide(
        sectorTtc = ttc, sectorInlierCount = inliers, isStationaryBootstrap = false, stationaryConfidence = 0f,
        movingConfidence = 0.9f, measuredForwardSpeedMps = speedMps, safeTtcThresholdSec = safeTtcSec, floorSeenToM = floorM,
    )

    @Test
    fun anEmptyFloorIsClear_asFarAsItWasSeen_alsoWhenSlow() {
        for (v in listOf(0.05f, 0.18f)) {
            val d = withFloor(noHazardTtc(), v, floorM = 0.7f)
            assertEquals("at $v m/s", 0.7f, d.clearanceM, 1e-4f)
            assertTrue("counts as seen", d.featureCount >= 3 && d.confidence > 0.4f)
        }
        assertEquals("floor alone never allows full speed", 1.0f, withFloor(noHazardTtc(), 0.3f, 2.2f).clearanceM, 1e-4f)
        assertEquals("no measured speed, no claim", 0f, withFloor(noHazardTtc(), null, 0.7f).clearanceM, 0f)
    }

    @Test
    fun somethingOnTheFloorLimitsOrRemovesTheClaim() {
        val farther = SectorTtc("CENTER", null, null, SectorRisk.SAFE, 2, fewPointsTtcSec = 3f)
        assertEquals("not beyond the nearest point", 0.6f, withFloor(farther, 0.2f, 0.9f).clearanceM, 1e-4f)
        val near = SectorTtc("CENTER", null, null, SectorRisk.SAFE, 1, fewPointsTtcSec = 1.2f)
        for (floor in listOf(0.9f, null)) {
            val d = withFloor(near, 0.2f, floor)
            assertEquals(0f, d.clearanceM, 0f)
            assertEquals(0f, d.confidence, 0f)
        }
        val hazard = SectorTtc("CENTER", 1.5f, 1.2f, SectorRisk.WARNING, 8)
        assertTrue("a real hazard stays one", withFloor(hazard, 0.2f, 0.9f).clearanceM <= 0.25f)
    }

    @Test
    fun lensBehindTheFront_leavesLessRoom_neverMore() {
        val clear = SectorClearanceDecision(confidence = 0.8f, clearanceM = 0.9f, featureCount = 12)
        assertEquals(0.81f, SectorClearancePolicy.countedFrom(clear, 0.11f, 0.02f).clearanceM, 1e-4f)
        for (lens in listOf(0.11f, 0.30f)) assertEquals(clear, SectorClearancePolicy.countedFrom(clear, 0.11f, lens))
        // Nearer than the grid starts, a hazard would not be marked.
        assertEquals(0.2f, SectorClearancePolicy.countedFrom(clear.copy(clearanceM = 0.25f), 0.11f, 0.02f).clearanceM, 1e-4f)
        assertEquals("nothing claimed stays nothing", 0f, SectorClearancePolicy.countedFrom(clear.copy(clearanceM = 0f), 0.11f, 0.02f).clearanceM, 0f)
    }

    @Test
    fun standingInFrontOfSomethingSeenBefore_claimsNoFreeSpace() {
        val standing = SectorClearancePolicy.decide(
            sectorTtc = noHazardTtc(), sectorInlierCount = 30, isStationaryBootstrap = true, stationaryConfidence = 0.9f,
            movingConfidence = 0f, measuredForwardSpeedMps = null, safeTtcThresholdSec = safeTtcSec,
        )
        assertEquals(SectorClearancePolicy.CREEP_ZONE_M, SectorClearancePolicy.withMemory(standing, null).clearanceM, 0f)
        assertEquals(SectorClearancePolicy.CREEP_ZONE_M, SectorClearancePolicy.withMemory(standing, 0.8f).clearanceM, 0f)
        val blocked = SectorClearancePolicy.withMemory(standing, 0.35f)
        assertEquals(0f, blocked.clearanceM, 0f)
        assertEquals(0f, blocked.confidence, 0f)
    }
}
