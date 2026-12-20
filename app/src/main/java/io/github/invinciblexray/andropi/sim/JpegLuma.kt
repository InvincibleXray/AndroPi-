package io.github.invinciblexray.andropi.sim

import android.graphics.BitmapFactory
import java.nio.ByteBuffer

/** Turns a JPEG into brightness values, the same thing a camera's Y plane holds. */
fun interface JpegLumaDecoder {
    /** Writes width x height bytes into [out] (cleared before, flipped after). False if the picture is unusable. */
    fun decode(jpeg: ByteArray, width: Int, height: Int, out: ByteBuffer): Boolean
}

class AndroidJpegLumaDecoder : JpegLumaDecoder {
    private var row = IntArray(0)

    override fun decode(jpeg: ByteArray, width: Int, height: Int, out: ByteBuffer): Boolean {
        val bitmap = BitmapFactory.decodeByteArray(jpeg, 0, jpeg.size) ?: return false
        try {
            if (bitmap.width != width || bitmap.height != height) return false
            if (row.size < width) row = IntArray(width)
            for (y in 0 until height) {
                bitmap.getPixels(row, 0, width, 0, y, width, 1)
                for (x in 0 until width) out.put(luma(row[x]))
            }
            return true
        } finally {
            bitmap.recycle()
        }
    }
}

/** BT.601, as used by Android cameras. */
internal fun luma(argb: Int): Byte {
    val r = (argb shr 16) and 0xFF
    val g = (argb shr 8) and 0xFF
    val b = argb and 0xFF
    return ((77 * r + 150 * g + 29 * b) shr 8).toByte()
}
