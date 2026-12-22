package io.github.invinciblexray.andropi.mapping

import io.github.invinciblexray.andropi.core.model.CameraFrame
import kotlin.math.atan
import kotlin.math.sqrt
import kotlin.math.tan

/**
 * A small grey picture of what the camera sees from one place, to recognise the place again. Brightness
 * and slow changes of light are taken out, only edges and patterns count.
 */
class PlaceView(val w: Int, val h: Int, val px: ByteArray, val hfovDeg: Float) {
    init { require(px.size == w * h) }

    val hasContrast: Boolean
        get() {
            val mean = px.sumOf { it.toInt() } / px.size.toFloat()
            return px.sumOf { ((it - mean) * (it - mean)).toDouble() } >= MIN_CONTRAST * px.size
        }

    /** [similarity] 1 = the same picture; [turnDeg] how far this view is turned to the left of [other]. */
    class Match(val similarity: Float, val turnDeg: Float)

    /** Compares with every sideways shift up to a third of the picture and a small one up or down. */
    fun compare(other: PlaceView): Match? {
        if (other.w != w || other.h != h || kotlin.math.abs(other.hfovDeg - hfovDeg) > 1f) return null
        var best = -1f
        var bestShift = 0
        for (dy in -MAX_UP..MAX_UP) for (dx in -w / 3..w / 3) {
            val s = similarity(other, dx, dy)
            if (s > best) {
                best = s
                bestShift = dx
            }
        }
        // What stands dx further right in this picture is seen from a view turned to the left.
        val f = (w / 2.0) / tan(Math.toRadians(hfovDeg / 2.0))
        return Match(best, Math.toDegrees(atan(bestShift / f)).toFloat())
    }

    private fun similarity(o: PlaceView, dx: Int, dy: Int): Float {
        var sa = 0f; var sb = 0f; var saa = 0f; var sbb = 0f; var sab = 0f; var n = 0
        for (y in maxOf(0, dy) until minOf(h, h + dy)) for (x in maxOf(0, dx) until minOf(w, w + dx)) {
            val a = px[y * w + x].toFloat()
            val b = o.px[(y - dy) * w + x - dx].toFloat()
            sa += a; sb += b; saa += a * a; sbb += b * b; sab += a * b; n++
        }
        val va = saa - sa * sa / n
        val vb = sbb - sb * sb / n
        // A blank wall looks like every other blank wall.
        if (va < MIN_CONTRAST * n || vb < MIN_CONTRAST * n) return 0f
        return (sab - sa * sb / n) / sqrt(va * vb)
    }

    companion object {
        private const val W = 64
        private const val H = 48
        private const val MAX_UP = 2
        private const val MIN_CONTRAST = 6f

        fun of(frame: CameraFrame, hfovDeg: Float): PlaceView? {
            val luma = frame.luma ?: return null
            if (frame.width < W || frame.height < H) return null
            val small = FloatArray(W * H)
            for (y in 0 until H) for (x in 0 until W) {
                val x0 = x * frame.width / W; val x1 = (x + 1) * frame.width / W
                val y0 = y * frame.height / H; val y1 = (y + 1) * frame.height / H
                var s = 0
                var n = 0
                for (j in y0 until y1 step 2) for (i in x0 until x1 step 2) { s += luma[j * frame.width + i].toInt() and 0xFF; n++ }
                small[y * W + x] = s.toFloat() / n
            }
            val r = 4
            val out = ByteArray(W * H)
            for (y in 0 until H) for (x in 0 until W) {
                var s = 0f
                var n = 0
                for (j in maxOf(0, y - r)..minOf(H - 1, y + r)) for (i in maxOf(0, x - r)..minOf(W - 1, x + r)) { s += small[j * W + i]; n++ }
                out[y * W + x] = (small[y * W + x] - s / n).coerceIn(-127f, 127f).toInt().toByte()
            }
            return PlaceView(W, H, out, hfovDeg)
        }
    }
}
