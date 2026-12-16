package io.github.invinciblexray.andropi.perception

import androidx.camera.core.ImageProxy
import io.github.invinciblexray.andropi.core.RawDetectedObject

/**
 * Per-stage wall-clock cost of one perception pass, in microseconds.
 */
data class PerceptionStageTimings(
    val bitmapUs: Long = 0L,
    val visibilityUs: Long = 0L,
    val renderUs: Long = 0L,
    val tensorFillUs: Long = 0L,
    val inferenceUs: Long = 0L,
    val outputCopyUs: Long = 0L,
    val decodeUs: Long = 0L,
    val nmsUs: Long = 0L,
    val totalUs: Long = 0L,
) {
    fun format(): String =
        "bitmap=${us(bitmapUs)} vis=${us(visibilityUs)} render=${us(renderUs)} " +
            "tensor=${us(tensorFillUs)} infer=${us(inferenceUs)} outcopy=${us(outputCopyUs)} " +
            "decode=${us(decodeUs)} nms=${us(nmsUs)} total=${us(totalUs)}"

    private fun us(value: Long): String = "${value / 1000}.${(value % 1000) / 100}ms"
}

/**
 * Result of a single frame perception pass.
 */
data class PerceptionFrameResult(
    val detectedObjects: List<RawDetectedObject>,
    val visibilityScore: Float?,
    val inferenceTimeMs: Long,
    val frameWidth: Int,
    val frameHeight: Int,
    val timings: PerceptionStageTimings? = null,
    val preprocessMs: Long = 0L,
    val hardwareInferenceMs: Long = 0L,
    val postprocessMs: Long = 0L,
    val endToEndMs: Long = inferenceTimeMs,
)

/**
 * Interface defining the perception engine.
 */
interface PerceptionEngine {
    fun processFrame(image: ImageProxy, sensitivity: Float): PerceptionFrameResult
}

