package io.github.invinciblexray.andropi.sensors

/** Where the time of the camera thread goes: one line for every [WINDOW_NS], so that it costs next to nothing. */
class CameraTiming(private val say: (String) -> Unit) {
    private var fromNs = 0L
    private var given = 0
    private var used = 0
    private val sums = LongArray(NAMES.size)
    private val times = ArrayList<Long>()
    private var ageSumNs = 0L

    /** The camera gave a picture. */
    fun given(nowNs: Long) {
        if (fromNs == 0L) fromNs = nowNs
        given++
        if (nowNs - fromNs < WINDOW_NS) return
        if (used > 0) say(line(nowNs))
        fromNs = nowNs
        given = 0
        used = 0
        sums.fill(0L)
        times.clear()
        ageSumNs = 0L
    }

    /** One was used. [marksNs]: when it began and when each of [NAMES] was done. [takenNs]: when it was taken, on the same clock. */
    fun used(takenNs: Long, marksNs: LongArray) {
        used++
        for (i in NAMES.indices) sums[i] += marksNs[i + 1] - marksNs[i]
        times += marksNs.last() - marksNs.first()
        ageSumNs += marksNs[VISION_DONE] - takenNs
    }

    private fun line(nowNs: Long): String {
        val s = (nowNs - fromNs) / 1e9
        val sorted = times.sorted()
        fun ms(ns: Long) = "%.1f".format(java.util.Locale.US, ns / 1e6)
        return "camera gives %.1f/s, used %.1f/s; ms each: ".format(java.util.Locale.US, given / s, used / s) +
            NAMES.indices.joinToString { "${NAMES[it]} ${ms(sums[it] / used)}" } +
            "; all: median ${ms(sorted[sorted.size / 2])}, 95 % ${ms(sorted[sorted.size * 95 / 100])}, longest ${ms(sorted.last())}" +
            "; thread busy ${(100 * times.sum() / (nowNs - fromNs))} %; from the shot to the result ${ms(ageSumNs / used)}"
    }

    companion object {
        val NAMES = listOf("clearness+jpeg", "copy", "vision+map", "for the detector")
        private const val VISION_DONE = 3
        private const val WINDOW_NS = 5_000_000_000L
    }
}
