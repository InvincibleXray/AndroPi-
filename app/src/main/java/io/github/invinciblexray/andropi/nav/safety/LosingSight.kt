package io.github.invinciblexray.andropi.nav.safety

import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.rust.NativeDecide
import io.github.invinciblexray.andropi.rust.Sent
import io.github.invinciblexray.andropi.vision.RecommendedCorridor
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.sin

/**
 * Notices that the camera is about to see nothing any more, while it still sees: a plain thing that fills more
 * and more of the picture. Once blind, the rover may not even turn, so it has to turn away before.
 *
 * It learns how clear pictures usually are in this place. Only for autonomous driving, and only stricter: it
 * closes the way ahead (turning stays possible), it never opens anything. Reset comes from other threads.
 */
class LosingSight {
    private class Spot(val x: Float, val y: Float, val untilMs: Long)

    private var level: Float? = null
    private var lastMs = 0L
    private var lowInARow = 0
    private var clearInARow = 0
    private var isNew = false
    private val spots = ArrayList<Spot>()

    var isLosing = false
        private set

    /** Below this the picture counts as nearly blind here. */
    val limit: Float get() = minOf(HIGHEST_LIMIT, (level ?: 1f) * PART_OF_USUAL).coerceAtLeast(LOWEST_LIMIT)

    /** One picture's visibility; the same [pictureMs] again is not a new picture. */
    @Synchronized
    fun look(score: Float?, pictureMs: Long) {
        if (score == null || pictureMs == lastMs) return
        if (lookInRust(score, pictureMs)) return
        val dt = (pictureMs - lastMs).coerceIn(0L, 1_000L)
        lastMs = pictureMs
        val usual = level
        level = if (usual == null) score else usual + (score - usual) * (1f - exp(-dt / (if (isLosing) SLOW_MS else LEARN_MS)))
        lowInARow = if (score < limit) lowInARow + 1 else 0
        clearInARow = if (score > limit * CLEAR_AGAIN) clearInARow + 1 else 0
        if (!isLosing && lowInARow >= IN_A_ROW) {
            isLosing = true
            isNew = true
        } else if (isLosing && clearInARow >= IN_A_ROW) isLosing = false
    }

    /** The same in Rust (`decide.rs`); false and nothing has changed when it was not done. */
    private fun lookInRust(score: Float, pictureMs: Long): Boolean {
        if (!NativeDecide.isAvailable) return false
        val sent = Sent().put(score).put(pictureMs - lastMs).maybe(level).put(lowInARow).put(clearInARow).put(isNew).put(isLosing)
        val got = NativeDecide.ask(NativeDecide.SIGHT_LOOK, sent, fixed = 5) ?: return false
        lastMs = pictureMs
        level = got.float()
        lowInARow = got.int()
        clearInARow = got.int()
        isNew = got.flag()
        isLosing = got.flag()
        return true
    }

    /** The places to remember from here on. */
    private fun remember(pose: LocalPose, isNewSpot: Boolean, nowMs: Long) {
        if (NativeDecide.isAvailable) {
            val sent = Sent().put(isNewSpot).put(pose.xM).put(pose.yM).put(Math.toRadians(pose.yawDeg.toDouble())).put(nowMs)
            for (s in spots) sent.put(s.x).put(s.y).put(s.untilMs)
            val got = NativeDecide.ask(NativeDecide.SIGHT_SPOTS, sent, fixed = 0, each = 3)
            if (got != null) {
                spots.clear()
                while (got.left > 0) spots.add(Spot(got.float(), got.float(), got.long()))
                return
            }
        }
        if (isNewSpot) spots += ahead(pose, nowMs + REMEMBER_MS)
        spots.removeAll { nowMs > it.untilMs }
    }

    /**
     * [world] with the way ahead closed while sight is going. The place is remembered for a while as a hint for
     * choosing ways, when the rover got there by [droveForward]; it is no measurement and is not kept with the room.
     */
    @Synchronized
    fun applyTo(world: NavigationWorldModel, droveForward: Boolean, nowMs: Long): NavigationWorldModel {
        if (spots.isNotEmpty() || isLosing && isNew && droveForward) remember(world.pose, isLosing && isNew && droveForward, nowMs)
        isNew = false
        if (spots.isNotEmpty()) world.spatialMap.earlierPoints += spots.map { Pair(it.x, it.y) }
        if (!isLosing) return world
        return world.copy(
            recommendedCorridor = RecommendedCorridor.NONE_AVAILABLE,
            isKnownThingAhead = false, isWayAheadUnmeasured = false, isStandingAllowance = false,
            wayClosedBy = LOSING_SIGHT,
        )
    }

    /** Another place or another camera. */
    @Synchronized
    fun reset() {
        level = null
        isLosing = false
        isNew = false
        lowInARow = 0
        clearInARow = 0
        spots.clear()
    }

    private fun ahead(pose: LocalPose, untilMs: Long): List<Spot> {
        val yaw = Math.toRadians(pose.yawDeg.toDouble())
        return listOf(-0.1, 0.0, 0.1).map { left ->
            Spot((pose.xM + SPOT_AHEAD_M * cos(yaw) - left * sin(yaw)).toFloat(), (pose.yM + SPOT_AHEAD_M * sin(yaw) + left * cos(yaw)).toFloat(), untilMs)
        }
    }

    companion object {
        const val LOSING_SIGHT = "Something plain fills the picture: turning away before the camera sees nothing"

        /** In the simulator's rooms pictures stay above 0.36; the one plain box shows 0.33 some 20 cm before nothing is seen. */
        const val HIGHEST_LIMIT = 0.35f
        const val LOWEST_LIMIT = 0.15f
        const val PART_OF_USUAL = 0.65f
        const val CLEAR_AGAIN = 1.15f
        private const val IN_A_ROW = 2
        private const val LEARN_MS = 20_000f
        /** While sight is going, the usual must not follow it down. */
        private const val SLOW_MS = 120_000f
        private const val REMEMBER_MS = 120_000L
        private const val SPOT_AHEAD_M = 0.35

        /** Forward, and not in a turn that shows something else in every picture. */
        fun isDrivingForward(linearMps: Float, angularRadS: Float) = linearMps > 0.02f && abs(angularRadS) < 0.5f
    }
}
