package io.github.invinciblexray.andropi.sensors

/**
 * Chooses which pictures of the camera are used, so that on average as many come through as were asked for.
 *
 * Asking only "is the last one long enough ago?" loses the rest up to the next picture every time: 12 per second out of
 * a camera that gives 25 became 8.3. Here every picture used moves the next due time on by one interval, not by the
 * time it really came. Pictures left out are not made up for later.
 */
class FrameCadence {
    private var dueNs = 0L
    private var lastNs = Long.MIN_VALUE

    /** [atNs]: when the picture was taken, on one clock for all of them. */
    fun use(atNs: Long, intervalMs: Long): Boolean {
        val intervalNs = intervalMs * 1_000_000L
        if (lastNs == Long.MIN_VALUE || atNs < lastNs || atNs - dueNs >= intervalNs || dueNs - atNs > intervalNs) {
            // The first one, one after a break, another clock or another rate.
            lastNs = atNs
            dueNs = atNs + intervalNs
            return true
        }
        lastNs = atNs
        // A camera is never exact: a picture just before its time is the right one.
        if (atNs < dueNs - EARLY_NS) return false
        dueNs += intervalNs
        return true
    }

    fun reset() {
        lastNs = Long.MIN_VALUE
    }

    private companion object {
        const val EARLY_NS = 5_000_000L
    }
}
