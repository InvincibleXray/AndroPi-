package io.github.invinciblexray.andropi.fusion

import io.github.invinciblexray.andropi.vision.SectorRisk

/**
 * Common boundary interface for free-space corridor evidence.
 */
sealed interface FreeSpaceEvidence {
    val sector: CorridorSector
    val confidence: Float
    val isFresh: Boolean
}

/**
 * Pure monocular camera + phone IMU visual free-space evidence.
 *
 * Encapsulates spatial corridor evidence derived from:
 * - Regional Time-To-Collision (TTC) and radial FOE expansion
 * - Camera mount geometry and IMU pitch tilt
 * - Valid feature track density in the sector
 */
data class VisualFreeSpaceEvidence(
    override val sector: CorridorSector,
    override val confidence: Float,
    override val isFresh: Boolean,
    val clearanceDistanceM: Float,
    val risk: SectorRisk,
    val featureCount: Int,
    val isDivergent: Boolean,
    val minTtcSec: Float? = null,
    /**
     * True only when [clearanceDistanceM] of a hazard sector is a MEASURED range
     * (TTC x measured forward speed). When false, the hazard placement is a coarse risk band and
     * the cells in front of it must NOT be marked FREE (unknown is never safe). Defaults to false.
     */
    val hazardRangeMeasured: Boolean = false,
) : FreeSpaceEvidence

/**
 * Dormant physical distance sensor evidence for future multi-sensor phases.
 */
data class RangeFreeSpaceEvidence(
    override val sector: CorridorSector,
    override val confidence: Float,
    override val isFresh: Boolean,
    val rangeM: Float?,
) : FreeSpaceEvidence

