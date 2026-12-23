package io.github.invinciblexray.andropi.localization

import java.util.concurrent.Executor
import java.util.concurrent.atomic.AtomicBoolean
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/** A place and a heading (radians, left positive). As a step it is seen from the place before it. */
data class Place(val x: Double = 0.0, val y: Double = 0.0, val yaw: Double = 0.0) {
    /** Where one gets from here by [step]. */
    operator fun plus(step: Place) = Place(x + step.x * cos(yaw) - step.y * sin(yaw), y + step.x * sin(yaw) + step.y * cos(yaw), wrap(yaw + step.yaw))

    /** The step that leads from here to [other]. */
    fun stepTo(other: Place): Place {
        val dx = other.x - x
        val dy = other.y - y
        return Place(dx * cos(yaw) + dy * sin(yaw), -dx * sin(yaw) + dy * cos(yaw), wrap(other.yaw - yaw))
    }

    fun awayFrom(other: Place) = hypot(x - other.x, y - other.y)

    companion object {
        fun of(p: LocalPose) = Place(p.xM.toDouble(), p.yM.toDouble(), Math.toRadians(p.yawDeg.toDouble()))
        fun wrap(a: Double): Double = Math.IEEEremainder(a, 2 * Math.PI)
    }
}

/**
 * Knows floor it has driven over before, and from that how far the measured position has drifted since.
 *
 * The position everything else works with ([LocalPose], the map, the remembered obstacles) is never touched: it has to
 * run on smoothly, because it keeps the rover off the things around it. What changes is only where places seen long ago
 * lie in it, see [where]: the start, or a goal set some time ago. So a floor mistaken for another one can send the rover to a
 * wrong place, but never into anything.
 *
 * Every few decimetres a place is kept with a picture of its floor from above. When the rover should be near one of them again,
 * the picture tells how far off it really is. Two such answers from different spots have to agree; then the error is spread
 * over the whole way driven since ([Finder.spread]).
 */
open class KnownPlaces(private val finder: Finder, private val worker: Executor) {
    /** One picture with all that is needed to see its floor from above. [freeToM]: for 16 columns, how far ahead there is nothing but floor. */
    class Picture(
        val luma: ByteArray, val width: Int, val height: Int, val fx: Double, val fy: Double,
        val heightM: Double, val pitchDeg: Double, val aheadM: Double, val freeToM: FloatArray,
    )

    /** [at]: where the picture was really taken. */
    class Match(val at: Place, val score: Double, val second: Double, val isSure: Boolean)

    class Step(val from: Int, val to: Int, val by: Place, val unsureM: Double, val unsureRad: Double, val isLoop: Boolean)

    interface Finder {
        val isAvailable: Boolean
        fun view(picture: Picture, at: Place): ByteArray?
        fun match(known: ByteArray, picture: Picture, at: Place, searchM: Double, searchDeg: Double): Match?
        /** The corrected places, and which of the steps that are loops were believed. */
        fun spread(places: List<Place>, steps: List<Step>): Pair<List<Place>, List<Boolean>>?
    }

    /** [measured]: the position of that moment; [place]: where that was, as known today. */
    private class Node(val measured: Place, val drivenM: Double, val gyro: GyroLearner.Mark?) {
        var place = measured
        var view: ByteArray? = null
        /** From here to the next one: as measured, or as a loop too old to be kept has corrected it. */
        var step = Place()
    }

    private class Guess(val from: Place, val shifted: Place, val drivenM: Double)

    /** Is told how far the rover has really turned whenever a place is known again. */
    @Volatile var gyroLearner: GyroLearner? = null

    private val nodes = ArrayList<Node>()
    private val loops = ArrayList<Step>()
    private val isBusy = AtomicBoolean()
    private var run = 0
    private var drivenM = 0.0
    private var last: Place? = null
    private var lookedMs = 0L
    /** When it last knew a place again, and how far it had driven when it was there before. */
    private var fixed: Pair<Double, Double>? = null
    private var guess: Guess? = null

    /** Goes up whenever [where] gives other answers than before. */
    @Volatile var version = 0
        private set

    /** How often a place was known again. */
    @get:Synchronized val timesKnown: Int get() = loops.size

    @get:Synchronized val placesKept: Int get() = nodes.size

    /** The places driven over, in order, in today's measured frame. */
    @Synchronized
    fun wayDriven(): List<Pair<Float, Float>> = nodes.map { n -> toMeasured(n.place).let { Pair(it.x.toFloat(), it.y.toFloat()) } }

    /** Remember this together with a position of now, to ask for it later with [where]. */
    @Synchronized
    fun mark(): Int = nodes.lastIndex.coerceAtLeast(0)

    /** Where a place that was at ([x], [y]) at the time of [mark] lies in the position measured now. The start: (0, 0), mark 0. */
    @Synchronized
    fun where(x: Float, y: Float, mark: Int): Pair<Float, Float> {
        val n = nodes.getOrNull(mark) ?: return Pair(x, y)
        val p = toMeasured(n.place + n.measured.stepTo(Place(x.toDouble(), y.toDouble())))
        return Pair(p.x.toFloat(), p.y.toFloat())
    }

    private fun toMeasured(place: Place): Place = nodes.last().let { it.measured + it.place.stepTo(place) }

    private fun toPlace(measured: Place): Place = nodes.lastOrNull()?.let { it.place + it.measured.stepTo(measured) } ?: measured

    /** The position starts anew somewhere: nothing known fits it any more. */
    @Synchronized
    fun clear() {
        run++
        nodes.clear()
        loops.clear()
        drivenM = 0.0
        last = null
        lookedMs = 0L
        fixed = null
        guess = null
        version++
    }

    /** Call for every picture with its position. [picture] is only made when it is needed, null when it shows no usable floor. */
    open fun look(pose: LocalPose, nowMs: Long, picture: () -> Picture?) {
        if (!finder.isAvailable) return
        val now = Place.of(pose)
        val myRun: Int
        val driven: Double
        val gyro = gyroLearner?.mark()
        synchronized(this) {
            last?.let { drivenM += it.awayFrom(now) }
            last = now
            if (nowMs - lookedMs in 0 until EVERY_MS || isBusy.get()) return
            lookedMs = nowMs
            myRun = run
            driven = drivenM
        }
        val shown = picture() ?: return
        if (!isBusy.compareAndSet(false, true)) return
        val job = Runnable {
            try {
                work(now, driven, gyro, shown, myRun)
            } finally {
                isBusy.set(false)
            }
        }
        // A worker that takes nothing any more (the app ends) must not leave it busy for ever.
        runCatching { worker.execute(job) }.onFailure { isBusy.set(false) }
    }

    private class Try(val node: Int, val view: ByteArray, val guessed: Place, val searchM: Double, val searchDeg: Double)

    private fun work(now: Place, driven: Double, gyro: GyroLearner.Mark?, picture: Picture, myRun: Int) {
        val tries = synchronized(this) { if (run != myRun) return else candidates(now, driven) }
        for (t in tries) {
            val m = finder.match(t.view, picture, t.guessed, t.searchM, t.searchDeg) ?: continue
            if (!m.isSure || m.score < GOOD_SCORE && t.searchM > SMALL_SEARCH_M) continue
            val loop = synchronized(this) { if (run == myRun) know(t.node, m.at, now, driven, gyro) else null } ?: break
            // Outside the lock: this takes longer the longer the drive, and the camera must not wait for it.
            val spread = finder.spread(loop.places, loop.steps) ?: break
            synchronized(this) { if (run == myRun) take(loop, spread, driven) }
            break
        }
        val node = synchronized(this) {
            if (run != myRun) return
            val before = nodes.lastOrNull()
            if (before != null && before.measured == now && before.view == null) before
            else if (before != null && before.measured.awayFrom(now) < NEW_PLACE_M && abs(Place.wrap(now.yaw - before.measured.yaw)) < NEW_HEADING_RAD) return
            else keep(now, driven, gyro)
        }
        val view = finder.view(picture, now)
        synchronized(this) { if (run == myRun) node.view = view }
    }

    private fun keep(now: Place, driven: Double, gyro: GyroLearner.Mark?): Node {
        val node = Node(now, driven, gyro).apply { place = toPlace(now) }
        nodes.lastOrNull()?.let { it.step = it.measured.stepTo(now) }
        nodes.add(node)
        // Bounded memory: of the older half of the pictures every second one goes.
        val shown = nodes.filter { it.view != null }
        if (shown.size >= MAX_VIEWS) shown.take(shown.size / 2).forEachIndexed { i, n -> if (i % 2 == 1) n.view = null }
        return node
    }

    /** Places passed longer ago whose floor should be in this picture, the one that shows most of it first. */
    private fun candidates(now: Place, driven: Double): List<Try> {
        if (nodes.isEmpty()) return emptyList()
        val here = toPlace(now)
        val middle = here + LOOKS_AT
        return nodes.withIndex()
            .filter { (_, n) -> n.view != null && driven - n.drivenM >= LONG_AGO_M }
            .map { (i, n) -> Triple(i, n, middle.awayFrom(n.place + LOOKS_AT)) }
            .filter { it.third < SAME_FLOOR_M }.sortedBy { it.third }.take(MAX_TRIES)
            .map { (i, n, _) ->
                val since = sinceFixM(n, driven)
                Try(i, n.view!!, n.measured + n.place.stepTo(here), (SEARCH_M + DRIFT * since).coerceAtMost(MAX_SEARCH_M), (SEARCH_DEG + DRIFT_DEG * since).coerceAtMost(MAX_SEARCH_DEG))
            }
    }

    /** The way over which the error between [n] and now has grown: all of it, or by way of the place it last knew again. */
    private fun sinceFixM(n: Node, driven: Double): Double {
        val all = driven - n.drivenM
        val (at, was) = fixed ?: return all
        return minOf(all, driven - at + abs(n.drivenM - was))
    }

    private class Loop(val node: Int, val here: Int, val steps: List<Step>, val places: List<Place>)

    /** The picture taken at [now] was really taken at [at], measured from the node. Gives what to solve when it is believed. */
    private fun know(node: Int, at: Place, now: Place, driven: Double, gyro: GyroLearner.Mark?): Loop? {
        val n = nodes[node]
        val step = n.measured.stepTo(at)
        // Where the rover would then be.
        val shifted = n.place + step
        val before = guess
        guess = Guess(now, shifted, driven)
        if (before == null || driven - before.drivenM > CONFIRM_WITHIN_M) return null
        // Turned on the spot it sees much the same floor, and takes it for the same wrong one.
        if (before.from.awayFrom(now) < OTHER_SPOT_M) {
            guess = before
            return null
        }
        val expected = before.shifted + before.from.stepTo(now)
        if (expected.awayFrom(shifted) > AGREE_M || abs(Place.wrap(expected.yaw - shifted.yaw)) > AGREE_RAD) return null
        if (fixed?.let { driven - it.first < AGAIN_M } == true) return null
        return loopTo(node, step, now, driven, gyro)
    }

    private fun loopTo(node: Int, step: Place, now: Place, driven: Double, gyro: GyroLearner.Mark?): Loop {
        if (nodes.last().measured != now) keep(now, driven, gyro)
        val steps = nodes.dropLast(1).mapIndexed { i, n ->
            Step(i, i + 1, n.step, STEP_M + DRIFT * hypot(n.step.x, n.step.y), STEP_RAD + STEP_TURN * abs(n.step.yaw), isLoop = false)
        } + loops + Step(node, nodes.lastIndex, step, LOOP_M, LOOP_RAD, isLoop = true)
        return Loop(node, nodes.lastIndex, steps, nodes.map { it.place })
    }

    /** Only this worker changes the nodes, so they are the ones of [loop] still. */
    private fun take(loop: Loop, spread: Pair<List<Place>, List<Boolean>>, driven: Double) {
        val (places, isBelieved) = spread
        val since = sinceFixM(nodes[loop.node], driven)
        val moved = places[loop.here].awayFrom(nodes[loop.here].place)
        if (!isBelieved.last() || moved > MOST_M + MOST_DRIFT * since) return
        gyroLearner?.known(nodes[loop.node].gyro, nodes[loop.here].gyro, loop.steps.last().by.yaw)
        val kept = loop.steps.filterIndexed { i, s -> s.isLoop && isBelieved[i] }
        loops.clear()
        loops.addAll(kept)
        nodes.forEachIndexed { i, n -> n.place = places[i] }
        while (loops.size > MAX_LOOPS) {
            // Bounded work: the oldest loop goes, but what it said stays in the steps it spanned.
            val gone = loops.removeAt(0)
            for (i in minOf(gone.from, gone.to) until maxOf(gone.from, gone.to)) nodes[i].step = nodes[i].place.stepTo(nodes[i + 1].place)
        }
        fixed = Pair(driven, nodes[loop.node].drivenM)
        guess = null
        version++
    }

    private companion object {
        const val EVERY_MS = 250L
        const val NEW_PLACE_M = 0.30
        val NEW_HEADING_RAD = Math.toRadians(25.0)
        const val MAX_VIEWS = 400
        const val MAX_LOOPS = 200

        /** The middle of the floor in a picture, from the middle of the rover. */
        val LOOKS_AT = Place(0.75)
        const val SAME_FLOOR_M = 0.90
        /** Before that the position itself is right to a few centimetres. */
        const val LONG_AGO_M = 3.0
        const val MAX_TRIES = 3

        const val SEARCH_M = 0.12
        const val DRIFT = 0.04
        const val MAX_SEARCH_M = 0.80
        const val SEARCH_DEG = 3.0
        const val DRIFT_DEG = 0.6
        const val MAX_SEARCH_DEG = 16.0

        const val CONFIRM_WITHIN_M = 1.5
        const val OTHER_SPOT_M = 0.08
        const val AGREE_M = 0.04
        val AGREE_RAD = Math.toRadians(1.5)
        /**
         * Tiles look alike: one tile further on, the joints fit as well. Measured over 4871 comparisons: wrong ones reached
         * 0.83, three of 1500 over 0.80, but more than half of the right ones did.
         */
        const val GOOD_SCORE = 0.80
        /** Searching less far than half a tile it cannot be off by one. */
        const val SMALL_SEARCH_M = 0.24
        /** Known again and again on the same way back: once in so many metres is enough. */
        const val AGAIN_M = 1.0

        /** How unsure a step is: it adds up like the drift that was measured (1 to 2 % of the way). */
        const val STEP_M = 0.004
        val STEP_RAD = Math.toRadians(0.3)
        const val STEP_TURN = 0.02
        const val LOOP_M = 0.015
        val LOOP_RAD = Math.toRadians(0.7)
        /** More than this it cannot have drifted. */
        const val MOST_M = 0.15
        const val MOST_DRIFT = 0.04
    }
}
