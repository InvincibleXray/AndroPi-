package io.github.invinciblexray.andropi.vision

import kotlin.math.hypot

/**
 * Validates optical flow vectors and rejects outliers, extreme jumps, and noise.
 */
class FlowValidator(
    val maxJumpPx: Float = 45.0f,
    val minNoiseThresholdPx: Float = 0.3f,
    val boundaryMarginPx: Float = 6.0f,
) {

    data class ValidationResult(
        val validVectors: List<FlowVector>,
        val rejectedCount: Int,
        val stationaryCount: Int,
        val meanDisplacement: Float,
    )

    /** [turn]: motion the turning of the camera causes at a point (dx, dy), known from the gyro; a jump is what goes beyond it. */
    fun validate(
        vectors: List<FlowVector>,
        imageWidth: Int,
        imageHeight: Int,
        turn: ((x: Float, y: Float) -> Pair<Float, Float>)? = null,
    ): ValidationResult {
        if (vectors.isEmpty()) {
            return ValidationResult(emptyList(), 0, 0, 0.0f)
        }

        var rejected = 0
        var stationary = 0
        val candidates = ArrayList<FlowVector>(vectors.size)

        for (vec in vectors) {
            if (!vec.isValid) {
                rejected++
                continue
            }

            // Boundary validation
            if (vec.currX < boundaryMarginPx || vec.currX > imageWidth - boundaryMarginPx ||
                vec.currY < boundaryMarginPx || vec.currY > imageHeight - boundaryMarginPx) {
                rejected++
                continue
            }

            val len = vec.length

            // Max jump rejection
            val (turnX, turnY) = turn?.invoke(vec.prevX, vec.prevY) ?: Pair(0f, 0f)
            if (hypot(vec.dx - turnX, vec.dy - turnY) > maxJumpPx) {
                rejected++
                continue
            }

            // Subpixel noise threshold
            if (len < minNoiseThresholdPx) {
                stationary++
                // Still considered valid but stationary
                candidates.add(vec.copy(currX = vec.prevX, currY = vec.prevY))
                continue
            }

            candidates.add(vec)
        }

        // No rejection by length: near floor moves many times more than far walls. Vectors that do not
        // fit the motion are dropped by EgoFlowFilter (with gyro) or RansacFlowFilter.
        val sumDisp = candidates.fold(0.0f) { acc, v -> acc + v.length }
        val meanDisp = if (candidates.isNotEmpty()) sumDisp / candidates.size else 0.0f
        return ValidationResult(candidates, rejected, stationary, meanDisp)
    }
}

