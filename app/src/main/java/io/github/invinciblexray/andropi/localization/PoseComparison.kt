package io.github.invinciblexray.andropi.localization

import java.util.Locale
import kotlin.math.abs

/**
 * Holds two measurements of the same way against each other: the rover's own position and that of ARCore. Judges nothing;
 * who is right only a tape measure tells. Both begin at the first pair, wherever each of them put its origin.
 */
class PoseComparison {
    private var startOwn: Place? = null
    private var startOther = Place()
    private var lastOwn = Place()
    private var lastOther = Place()
    private var pairs = 0
    private var lost = 0
    private var ownM = 0.0
    private var otherM = 0.0
    private var widest = 0.0

    /** [other] null: the other one does not know where it is just now. */
    @Synchronized
    fun add(own: Place, other: Place?) {
        if (other == null) {
            lost++
            return
        }
        val from = startOwn
        if (from == null) {
            startOwn = own
            startOther = other
        } else {
            ownM += stepOf(lastOwn, own)
            otherM += stepOf(lastOther, other)
        }
        pairs++
        lastOwn = own
        lastOther = other
        widest = maxOf(widest, apartM())
    }

    @Synchronized
    fun clear() {
        startOwn = null
        startOther = Place()
        lastOwn = Place()
        lastOther = Place()
        pairs = 0
        lost = 0
        ownM = 0.0
        otherM = 0.0
        widest = 0.0
        heldOwn = null
        heldOther = null
    }

    private fun way(): Pair<Place, Place>? = startOwn?.let { Pair(it.stepTo(lastOwn), startOther.stepTo(lastOther)) }

    /** How far apart the two say the phone is by now. */
    @Synchronized
    fun apartM(): Double = way()?.let { (a, b) -> a.awayFrom(b) } ?: 0.0

    /** Trembling on the spot is no way: a step counts once it is [STEP_M] long. */
    private var heldOwn: Place? = null
    private var heldOther: Place? = null

    private fun stepOf(before: Place, now: Place): Double {
        val isOwn = before === lastOwn
        val held = (if (isOwn) heldOwn else heldOther) ?: before
        val m = held.awayFrom(now)
        val isStep = m >= STEP_M
        val next = if (isStep) now else held
        if (isOwn) heldOwn = next else heldOther = next
        return if (isStep) m else 0.0
    }

    /** For the screen and the log; empty until there is something to compare. */
    @Synchronized
    fun report(): String {
        val (own, other) = way() ?: return ""
        fun show(p: Place) = String.format(Locale.US, "%.2f m ahead, %.2f m left, %.1f°", p.x, p.y, Math.toDegrees(p.yaw))
        return "Own: ${show(own)} (way ${fmt(ownM)} m). ARCore: ${show(other)} (way ${fmt(otherM)} m). " +
            "Apart ${fmt(apartM())} m, ${String.format(Locale.US, "%.1f", abs(Math.toDegrees(Place.wrap(own.yaw - other.yaw))))}°; at most ${fmt(widest)} m. " +
            "ARCore lost in ${lost * 100 / (pairs + lost)} % of the pictures."
    }

    private fun fmt(v: Double) = String.format(Locale.US, "%.2f", v)

    private companion object {
        const val STEP_M = 0.03
    }
}
