package io.github.invinciblexray.andropi.nav.control

import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.safety.BodyRoom
import io.github.invinciblexray.andropi.rust.NativeBrain
import io.github.invinciblexray.andropi.rust.NativeDecide
import io.github.invinciblexray.andropi.rust.NativeGate
import io.github.invinciblexray.andropi.rust.Sent
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * Wants the rover to turn on the spot where a corner would come too near to a thing, then it first goes back a
 * few centimetres, slowly and straight, over floor it has seen free. Where that is not possible it goes
 * on ahead the same way, until there is room. It only proposes; the safety gate checks every motion by itself.
 *
 * Nothing looks backwards, so going back has narrow limits: [MAX_BACK_M] in all until the rover has turned or
 * driven on, and never for long without the camera measuring that it really moves.
 */
class BackingOff {
    enum class Doing { NOTHING, SETTLING, GOING_BACK, GOING_ON, NO_ROOM }

    /** One time of going back, from its start until the rover has turned or driven on. */
    private class Way(val x: Float, val y: Float, val yawDeg: Float) {
        var commandedMs = 0L
        var furthestM = 0f
        var isUsedUp = false
        /** Going on ahead instead, since back was no room; counted from where that began. */
        var ahead: Ahead? = null

        fun backM(p: LocalPose): Float {
            val yaw = Math.toRadians(yawDeg.toDouble()).toFloat()
            return -((p.xM - x) * cos(yaw) + (p.yM - y) * sin(yaw))
        }
    }

    private class Ahead(val fromBackM: Float) {
        var commandedMs = 0L
        var furthestM = 0f
    }

    var doing = Doing.NOTHING
        private set
    private var way: Way? = null
    private var lastTickMs: Long? = null
    private var lastMotionMs: Long? = null
    private var noRoomSinceMs: Long? = null
    /** Since when the gate refuses to let it go on ahead. */
    private var heldSinceMs: Long? = null
    private val starts = ArrayDeque<Triple<Float, Float, Long>>()

    @Synchronized
    fun reset() {
        doing = Doing.NOTHING
        way = null
        lastTickMs = null
        lastMotionMs = null
        noRoomSinceMs = null
        heldSinceMs = null
        starts.clear()
    }

    /**
     * The gate did not let it go on ahead. What was never driven is not counted: the time for it ran out while the
     * rover stood, and without having moved it never got any again, though the way was free later (simulator).
     * True once after every second of it: another direction has to be found.
     */
    @Synchronized
    fun held(nowMs: Long): Boolean {
        if (doing != Doing.GOING_ON) return false
        doing = Doing.NO_ROOM
        val since = heldSinceMs ?: nowMs.also { heldSinceMs = it }
        if (nowMs - since in 0 until PATIENCE_MS) return false
        heldSinceMs = null
        return true
    }

    /** What it proposed was driven. */
    @Synchronized
    fun notHeld() {
        heldSinceMs = null
    }

    /** True once after every second without room: another direction has to be found. */
    @Synchronized
    fun needsOtherWay(nowMs: Long): Boolean {
        val since = noRoomSinceMs ?: return false
        val isOver = NativeDecide.isNoRoomForLong(since, nowMs) ?: (nowMs - since !in 0 until PATIENCE_MS)
        if (!isOver) return false
        noRoomSinceMs = null
        return true
    }

    /** [wanted], or what has to come before it. */
    @Synchronized
    fun check(wanted: MotionCommand, world: NavigationWorldModel, nowMs: Long): MotionCommand =
        checkInRust(wanted, world, nowMs) ?: checkHere(wanted, world, nowMs)

    /** The same in Rust (`decide.rs`), or null and nothing has changed. */
    private fun checkInRust(wanted: MotionCommand, world: NavigationWorldModel, nowMs: Long): MotionCommand? {
        if (!NativeDecide.isAvailable) return null
        val w = way
        val a = w?.ahead
        val sent = Sent().put(wanted.linearVelocityMps).put(wanted.angularVelocityRadS).put(world.pose.yawDeg).put(nowMs)
            .put(doing.ordinal).maybe(lastTickMs).maybe(lastMotionMs).maybe(noRoomSinceMs)
            .put(w != null).put(w?.x ?: 0f).put(w?.y ?: 0f).put(w?.yawDeg ?: 0f).put(w?.commandedMs ?: 0L).put(w?.furthestM ?: 0f).put(w?.isUsedUp == true)
            .put(a != null).put(a?.fromBackM ?: 0f).put(a?.commandedMs ?: 0L).put(a?.furthestM ?: 0f)
        // Only a turn on the spot, or going back, asks what stands around it.
        val looksAround = wanted.linearVelocityMps == 0f && wanted.angularVelocityRadS != 0f || doing == Doing.GOING_BACK
        val cells = NativeGate.putBody(sent, world, withCells = looksAround, withPoints = looksAround)
        for ((x, y, atMs) in starts) sent.put(x).put(y).put(atMs)
        val map = world.spatialMap
        val got = NativeDecide.ask(
            NativeDecide.BACK_OFF, sent, fixed = 19, each = 3,
            points = if (looksAround) NativeBrain.flat(map.solidPoints) else FloatArray(0), others = if (looksAround) NativeGate.walls(map) else FloatArray(0), cells = cells,
        ) ?: return null
        val command = when (got.int()) {
            0 -> wanted
            1 -> stop(nowMs)
            2 -> go(-BACK_MPS, nowMs)
            3 -> go(BACK_MPS, nowMs)
            else -> return NativeDecide.notUsed()
        }
        doing = Doing.entries.getOrNull(got.int()) ?: return NativeDecide.notUsed()
        lastTickMs = got.longOrNull()
        lastMotionMs = got.longOrNull()
        noRoomSinceMs = got.longOrNull()
        val isOnWay = got.flag()
        val next = Way(got.float(), got.float(), got.float())
        next.commandedMs = got.long()
        next.furthestM = got.float()
        next.isUsedUp = got.flag()
        val isGoingOn = got.flag()
        val ahead = Ahead(got.float())
        ahead.commandedMs = got.long()
        ahead.furthestM = got.float()
        if (isGoingOn) next.ahead = ahead
        way = if (isOnWay) next else null
        starts.clear()
        while (got.left > 0) starts.addLast(Triple(got.float(), got.float(), got.long()))
        return command
    }

    private fun checkHere(wanted: MotionCommand, world: NavigationWorldModel, nowMs: Long): MotionCommand {
        val pose = world.pose
        val sinceTickMs = lastTickMs?.let { nowMs - it }?.takeIf { it in 0..MAX_TICK_MS } ?: 0L
        lastTickMs = nowMs
        val wasPassing = doing == Doing.NOTHING
        val wasGoingBack = doing == Doing.GOING_BACK
        val wasGoingOn = doing == Doing.GOING_ON
        doing = Doing.NOTHING
        way?.let { w ->
            var isDrivenOn = false
            if (wasGoingBack) w.commandedMs += sinceTickMs
            val back = w.backM(pose)
            w.furthestM = maxOf(w.furthestM, back)
            val turned = abs(Math.IEEEremainder((pose.yawDeg - w.yawDeg).toDouble(), 360.0))
            w.ahead?.let { a ->
                if (wasGoingOn) a.commandedMs += sinceTickMs
                // What it drives by the usual commands is not part of this. Left counted, a later tight place found it all spent.
                if (!wasPassing) a.furthestM = maxOf(a.furthestM, a.fromBackM - back)
                isDrivenOn = a.fromBackM - back - a.furthestM >= DRIVEN_AWAY_M
            }
            if (turned >= TURNED_DEG || isDrivenOn || (w.ahead == null && w.furthestM - back >= DRIVEN_ON_M)) way = null
        }

        // After the first centimetre back the way ahead may look right again, and from there the turn: it went to and fro
        // on every tick (seen in the simulator). So a way back once begun is long enough to be of use.
        way?.let { w ->
            if (wasGoingBack && wanted.linearVelocityMps > 0f && w.ahead == null && w.furthestM < LEAST_BACK_M && w.commandedMs <= BLIND_MS && BodyRoom.isBackFree(world)) {
                doing = Doing.GOING_BACK
                noRoomSinceMs = null
                return go(-BACK_MPS, nowMs)
            }
        }

        val isSpotTurn = wanted.linearVelocityMps == 0f && wanted.angularVelocityRadS != 0f
        // Once on the way back a little more room, or it would stop and start at the limit.
        val margin = RoverSize.PLACE_ERROR_M + if (wasGoingBack || wasGoingOn) SPARE_M else 0f
        if (!isSpotTurn || !BodyRoom.turnTouches(wanted.angularVelocityRadS, world, margin)) return pass(wanted, nowMs)

        val current = way ?: run {
            // The heading arrives late: straight back is only known once the rover stands.
            if (lastMotionMs?.let { nowMs - it in 0 until SETTLE_MS } == true) {
                doing = Doing.SETTLING
                return stop(nowMs)
            }
            if (!mayStart(pose, nowMs) || !(BodyRoom.isBackFree(world) || BodyRoom.isAheadFree(world))) return noRoom(nowMs)
            starts.addLast(Triple(pose.xM, pose.yM, nowMs))
            Way(pose.xM, pose.yM, pose.yawDeg).also { way = it }
        }
        // Measured motion counts, not commanded: without any it ends after BLIND_MS.
        if (current.furthestM >= MAX_BACK_M || current.commandedMs > BLIND_MS + current.furthestM / BACK_MPS * 1_500) current.isUsedUp = true
        if (current.ahead != null || current.isUsedUp || !BodyRoom.isBackFree(world)) {
            // The little more is a wish: with the usual margin it may turn now.
            return if (!BodyRoom.turnTouches(wanted.angularVelocityRadS, world)) pass(wanted, nowMs) else goOn(current, world, nowMs)
        }
        doing = Doing.GOING_BACK
        noRoomSinceMs = null
        return go(-BACK_MPS, nowMs)
    }

    /** Back is no room: straight on instead, where the camera looks. Never back again on the same way. */
    private fun goOn(way: Way, world: NavigationWorldModel, nowMs: Long): MotionCommand {
        val a = way.ahead ?: Ahead(way.backM(world.pose)).also { way.ahead = it }
        val isUsedUp = a.furthestM >= MAX_ON_M || a.commandedMs > ON_BLIND_MS + a.furthestM / BACK_MPS * 1_500
        if (isUsedUp || !BodyRoom.isAheadFree(world)) return noRoom(nowMs)
        doing = Doing.GOING_ON
        noRoomSinceMs = null
        return go(BACK_MPS, nowMs)
    }

    private fun go(mps: Float, nowMs: Long) = MotionCommand(linearVelocityMps = mps, source = SOURCE, timestampNs = nowMs * 1_000_000L)

    private fun pass(wanted: MotionCommand, nowMs: Long): MotionCommand {
        noRoomSinceMs = null
        if (wanted.linearVelocityMps != 0f || wanted.angularVelocityRadS != 0f) lastMotionMs = nowMs
        return wanted
    }

    /** Not again and again at the same place: that would be to and fro without end. */
    private fun mayStart(pose: LocalPose, nowMs: Long): Boolean {
        starts.removeAll { nowMs - it.third !in 0..REMEMBER_MS }
        return starts.count { hypot(pose.xM - it.first, pose.yM - it.second) < SAME_PLACE_M } < MAX_STARTS
    }

    private fun noRoom(nowMs: Long): MotionCommand {
        doing = Doing.NO_ROOM
        if (noRoomSinceMs == null) noRoomSinceMs = nowMs
        return stop(nowMs)
    }

    private fun stop(nowMs: Long) = MotionCommand.STOP.copy(source = "NO_ROOM_TO_TURN", timestampNs = nowMs * 1_000_000L)

    companion object {
        const val SOURCE = "BACK_OFF"
        const val BACK_MPS = 0.12f
        const val MAX_BACK_M = 0.12f
        /** Straight on it sees where it goes, so further than back. */
        const val MAX_ON_M = 0.30f
        /** So long it may be told to go back without the camera having seen any of it. */
        const val BLIND_MS = 700L
        /** Ahead it sees where it goes. Long enough for [MotorStartLearner] to find the duty of weak motors, and less than the stall guard. */
        const val ON_BLIND_MS = 2_200L
        /** At least so far once it goes back. */
        const val LEAST_BACK_M = 0.04f
        private const val SETTLE_MS = 400L
        private const val PATIENCE_MS = 1_000L
        private const val MAX_TICK_MS = 500L
        private const val TURNED_DEG = 15.0
        private const val DRIVEN_ON_M = 0.05f
        /** More than it rolls on by itself after a stop. */
        private const val DRIVEN_AWAY_M = 0.10f
        private const val SPARE_M = 0.01f
        private const val SAME_PLACE_M = 0.25f
        private const val MAX_STARTS = 4
        private const val REMEMBER_MS = 30_000L
    }
}
