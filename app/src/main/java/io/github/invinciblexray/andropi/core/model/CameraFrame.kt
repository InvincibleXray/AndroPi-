package io.github.invinciblexray.andropi.core.model

import java.nio.ByteBuffer

/**
 * Decoupled camera frame domain model for the Rover Brain perception pipeline.
 *
 * Keeps image buffers, geometry, and timestamps independent of Android UI views
 * or CameraX [androidx.camera.core.ImageProxy] lifecycles.
 */
data class CameraFrame(
    val sequenceNumber: Long,
    val timestampNs: Long,
    val width: Int,
    val height: Int,
    val rotationDegrees: Int = 0,
    /** Primary luminance (Y) plane buffer. */
    val yBuffer: ByteBuffer? = null,
    val yRowStride: Int = width,
    val yPixelStride: Int = 1,
    /** Optional compressed JPEG payload for telemetry streaming or recording. */
    val jpegData: ByteArray? = null,
    /** Native pixel format (e.g. YUV_420_888, NV21, RGBA_8888). */
    val format: FrameFormat = FrameFormat.YUV_420_888,
) {
    enum class FrameFormat {
        YUV_420_888,
        NV21,
        RGBA_8888,
        JPEG_ONLY,
    }

    /**
     * Brightness as a plain width x height array, copied once when first needed. Reading single
     * pixels from a direct [ByteBuffer] is several times slower on a phone. Null without [yBuffer].
     */
    val luma: ByteArray? by lazy(LazyThreadSafetyMode.PUBLICATION) {
        val source = yBuffer?.duplicate() ?: return@lazy null
        source.clear()
        val out = ByteArray(width * height)
        if (yPixelStride == 1) {
            for (y in 0 until height) {
                source.position(y * yRowStride)
                source.get(out, y * width, width)
            }
        } else {
            for (y in 0 until height) for (x in 0 until width) out[y * width + x] = source.get(y * yRowStride + x * yPixelStride)
        }
        out
    }

    /**
     * This picture with the floor at the bottom, or null when the phone stands upright: the vision
     * works on landscape pictures only. [rotationDegrees] is the clockwise turn that makes it upright.
     */
    fun upright(): CameraFrame? = when (Math.floorMod(rotationDegrees, 360)) {
        0 -> this
        180 -> copy(rotationDegrees = 0, yBuffer = luma?.reversedArray()?.let { ByteBuffer.wrap(it) }, yRowStride = width, yPixelStride = 1)
        else -> null
    }

    override fun equals(other: Any?): Boolean {
        if (this === other) return true
        if (javaClass != other?.javaClass) return false
        other as CameraFrame
        return sequenceNumber == other.sequenceNumber && timestampNs == other.timestampNs
    }

    override fun hashCode(): Int {
        var result = sequenceNumber.hashCode()
        result = 31 * result + timestampNs.hashCode()
        return result
    }
}

