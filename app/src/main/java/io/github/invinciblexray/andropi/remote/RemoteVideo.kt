package io.github.invinciblexray.andropi.remote

import android.graphics.Bitmap
import android.graphics.BitmapFactory
import io.github.invinciblexray.andropi.link.LinkLimits
import io.github.invinciblexray.andropi.link.RoverMessage
import java.io.ByteArrayOutputStream
import java.util.concurrent.atomic.AtomicBoolean

data class ResizedJpeg(
    val jpeg: ByteArray,
    val width: Int,
    val height: Int,
)

fun interface JpegResizer {
    fun resizeToMaxWidth(jpeg: ByteArray, width: Int, height: Int, maxWidth: Int): ResizedJpeg?
}

internal data class RemoteVideoPacket(
    val header: RoverMessage.VideoFrame,
    val jpeg: ByteArray,
)

object AndroidJpegResizer : JpegResizer {
    private const val JPEG_QUALITY = 70

    override fun resizeToMaxWidth(jpeg: ByteArray, width: Int, height: Int, maxWidth: Int): ResizedJpeg? {
        if (width <= 0 || height <= 0 || maxWidth <= 0 || jpeg.isEmpty()) return null
        if (width <= maxWidth) return ResizedJpeg(jpeg, width, height)

        var sample = 1
        while (width / (sample * 2) >= maxWidth) sample *= 2
        val opts = BitmapFactory.Options().apply { inSampleSize = sample }
        val decoded = BitmapFactory.decodeByteArray(jpeg, 0, jpeg.size, opts) ?: return null
        var scaled: Bitmap? = null
        return try {
            val targetW = maxWidth
            val targetH = maxOf(1, ((height.toLong() * maxWidth) / width).toInt())
            scaled = if (decoded.width == targetW && decoded.height == targetH) {
                decoded
            } else {
                Bitmap.createScaledBitmap(decoded, targetW, targetH, true)
            }
            val out = ByteArrayOutputStream(minOf(jpeg.size, 32 * 1024))
            val ok = scaled.compress(Bitmap.CompressFormat.JPEG, JPEG_QUALITY, out)
            if (!ok || out.size() == 0) null else ResizedJpeg(out.toByteArray(), targetW, targetH)
        } finally {
            if (scaled != null && scaled !== decoded) scaled.recycle()
            decoded.recycle()
        }
    }
}

internal class RemoteVideoGate(
    private val maxWidthPx: Int = MAX_WIDTH_PX,
    private val minFrameIntervalMs: Long = MIN_FRAME_INTERVAL_MS,
) {
    private val inFlight = AtomicBoolean(false)
    @Volatile private var lastAcceptedMs: Long? = null

    fun tryAccept(nowMs: Long, hasWatchers: Boolean): Boolean {
        if (!hasWatchers) return false
        if (!inFlight.compareAndSet(false, true)) return false
        val prev = lastAcceptedMs
        if (prev != null && nowMs >= prev && nowMs - prev < minFrameIntervalMs) {
            inFlight.set(false)
            return false
        }
        lastAcceptedMs = nowMs
        return true
    }

    fun release() {
        inFlight.set(false)
    }

    fun reset() {
        lastAcceptedMs = null
        inFlight.set(false)
    }

    fun buildPacket(
        frameId: Long,
        timestampMs: Long,
        width: Int,
        height: Int,
        jpeg: ByteArray,
        resizer: JpegResizer,
    ): RemoteVideoPacket? {
        val resized = resizer.resizeToMaxWidth(jpeg, width, height, maxWidthPx) ?: return null
        if (resized.jpeg.isEmpty() || resized.jpeg.size > LinkLimits.MAX_VIDEO_FRAME_BYTES) return null
        if (resized.width !in 1..maxWidthPx || resized.height !in 1..LinkLimits.MAX_VIDEO_DIMENSION) return null
        val sha256 = FrameCodec.sha256Hex(resized.jpeg)
        val header = RoverMessage.VideoFrame(
            frameId = frameId.coerceAtLeast(0L),
            timestampMs = timestampMs.coerceAtLeast(0L),
            width = resized.width,
            height = resized.height,
            sizeBytes = resized.jpeg.size,
            format = "jpeg",
            sha256 = sha256,
        )
        return if (header.isValid) RemoteVideoPacket(header, resized.jpeg) else null
    }

    companion object {
        const val MAX_WIDTH_PX = 640
        const val MIN_FRAME_INTERVAL_MS = 100L
    }
}
