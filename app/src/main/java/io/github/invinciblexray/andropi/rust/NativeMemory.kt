package io.github.invinciblexray.andropi.rust

import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.mapping.ObstacleMemory
import io.github.invinciblexray.andropi.mapping.ObstaclePoint
import io.github.invinciblexray.andropi.mapping.flat
import io.github.invinciblexray.andropi.vision.NativeVision
import java.util.Random
import java.util.concurrent.atomic.AtomicInteger
import kotlin.math.cos
import kotlin.math.sin

/**
 * The whole [ObstacleMemory] in Rust (`memory.rs`), with the same numbers. Unlike in [NativeBrain] the places
 * themselves are kept there, because copying all of them on every call would cost more than the computing.
 * [ObstacleMemory] holds a [Held] and can move its places there and back ([Words]) at any moment of a drive.
 */
internal object NativeMemory {
    private val comparison = RustComparison("NativeMemory") { NativeMemoryCheck.run().let { it.isSame to it.text } }

    /** What the comparison on this phone said, with the time both versions took. */
    val report: String get() = comparison.report

    /** For tests and replays only: waits until the comparison is done, see [RustComparison]. */
    fun awaitComparison(): Boolean = NativeBrain.awaitComparison() && comparison.await()

    /** As in [NativeBrain]. */
    private val chosen = ThreadLocal<Boolean?>()

    /** Does [work] with the Rust versions or with the Kotlin ones, whatever the comparisons said. */
    fun <T> using(rust: Boolean, work: () -> T): T {
        val before = chosen.get()
        chosen.set(rust)
        try {
            return NativeBrain.using(rust, work)
        } finally {
            chosen.set(before)
        }
    }

    /** Does [work] with the memory in Kotlin; what that asks of [NativeBrain] is left to the caller. */
    fun <T> inKotlin(work: () -> T): T {
        val before = chosen.get()
        chosen.set(false)
        try {
            return work()
        } finally {
            chosen.set(before)
        }
    }

    val isAvailable: Boolean
        get() {
            if (!NativeBrain.isOn || NativeVision.problem != null) return false
            chosen.get()?.let { return it }
            // Without a report NativeBrainCheck is still at work: it compares what the memory in Kotlin asks of NativeBrain.
            return NativeBrain.isAvailable && NativeBrain.report.isNotEmpty() && comparison.hasPassed()
        }

    private val refusals = AtomicInteger()

    /** How often the library refused a task so that Kotlin had to do it. */
    val refused: Int get() = refusals.get()

    private fun <T : Any> answer(result: T?): T? = result.also { if (it == null) refusals.incrementAndGet() }

    private fun done(isDone: Boolean): Unit? = answer(if (isDone) Unit else null)

    /** A whole memory as numbers, written and read in the same order as in `memory.rs`. */
    class Words(val all: LongArray) {
        private var at = 0

        fun put(value: Long) { all[at++] = value }
        fun put(value: Int) = put(value.toLong())
        fun put(value: Double) = put(value.toRawBits())
        fun put(value: Float) = put(value.toDouble())

        fun long(): Long = all[at++]
        fun int(): Int = long().toInt()
        fun double(): Double = Double.fromBits(long())
        fun float(): Float = double().toFloat()
    }

    /** Takes over a memory with these contents; null when it is refused. */
    fun hold(words: LongArray): Held? = answer(load0(words).takeIf { it != 0L })?.let { Held(it) }

    /**
     * One memory in Rust. A function returns null when it was refused; then nothing was changed. The library gives no
     * number out twice, so using one after [free], or freeing it twice, does no harm.
     */
    class Held(private val handle: Long) {
        /** Everything it holds. */
        fun words(): LongArray? = answer(LongArray(size0(handle)).takeIf { it.isNotEmpty() && save0(handle, it) })

        fun free() = free0(handle)

        /** For a memory that is simply forgotten, as the mapper of an ended run. */
        protected fun finalize() = free0(handle)

        /** [ObstacleMemory.add] */
        fun add(points: List<ObstaclePoint>, cameraAheadM: Float, pose: LocalPose, nowMs: Long): Unit? =
            done(add0(handle, flat(points), cameraAheadM, pose.timestampNs, pose.xM, pose.yM, pose.yawDeg, nowMs))

        /** [ObstacleMemory.addLegs] */
        fun addLegs(legs: List<ObstaclePoint>, pose: LocalPose, nowMs: Long): Unit? = done(addLegs0(handle, flat(legs), pose.xM, pose.yM, pose.yawDeg, nowMs))

        /** [ObstacleMemory.addRange]; no number is out of range just as nothing measured is. */
        fun addRange(distanceM: Float?, pose: LocalPose, nowMs: Long): Unit? =
            done(addRange0(handle, distanceM ?: Float.NaN, pose.xM, pose.yM, pose.yawDeg, nowMs))

        /** [ObstacleMemory.floorSeen] */
        fun floorSeen(floor: List<ObstaclePoint>, cameraAheadM: Float, pose: LocalPose, nowMs: Long): Unit? =
            done(floorSeen0(handle, flat(floor), cameraAheadM, pose.timestampNs, pose.xM, pose.yM, pose.yawDeg, nowMs))

        /** [ObstacleMemory.loadEarlier] */
        fun loadEarlier(places: List<Pair<Float, Float>>): Unit? = done(loadEarlier0(handle, NativeBrain.flat(places)))

        /** [ObstacleMemory.clear] */
        fun clear(): Unit? = done(clear0(handle))

        /** [ObstacleMemory.nearestAheadM]; empty when nothing is in the way. */
        fun nearestAhead(pose: LocalPose, directionDeg: Float, halfWidthM: Float, nowMs: Long): DoubleArray? =
            answer(nearestAhead0(handle, pose.xM, pose.yM, pose.yawDeg, directionDeg, halfWidthM, nowMs))

        /** [ObstacleMemory.positions] */
        fun positions(pose: LocalPose, nowMs: Long): List<Pair<Float, Float>>? = answer(positions0(handle, pose.xM, pose.yM, nowMs))?.let { pairs(it) }

        /** [ObstacleMemory.hiddenPositions] */
        fun hiddenPositions(pose: LocalPose, nowMs: Long): List<Pair<Float, Float>>? = answer(hiddenPositions0(handle, pose.xM, pose.yM, nowMs))?.let { pairs(it) }

        /** [ObstacleMemory.lastingPositions], or [ObstacleMemory.earlierPositions]. */
        fun lastingPositions(onlyEarlier: Boolean): List<Pair<Float, Float>>? = answer(lastingPositions0(handle, onlyEarlier))?.let { pairs(it) }
    }

    private fun pairs(r: DoubleArray) = List(r.size / 2) { Pair(r[2 * it].toFloat(), r[2 * it + 1].toFloat()) }

    private external fun load0(words: LongArray): Long
    private external fun size0(handle: Long): Int
    private external fun save0(handle: Long, words: LongArray): Boolean
    private external fun free0(handle: Long)
    private external fun add0(handle: Long, shown: FloatArray, cameraAheadM: Float, timestampNs: Long, x: Float, y: Float, yawDeg: Float, nowMs: Long): Boolean
    private external fun addLegs0(handle: Long, legs: FloatArray, x: Float, y: Float, yawDeg: Float, nowMs: Long): Boolean
    private external fun addRange0(handle: Long, distanceM: Float, x: Float, y: Float, yawDeg: Float, nowMs: Long): Boolean
    private external fun floorSeen0(handle: Long, floor: FloatArray, cameraAheadM: Float, timestampNs: Long, x: Float, y: Float, yawDeg: Float, nowMs: Long): Boolean
    private external fun loadEarlier0(handle: Long, places: FloatArray): Boolean
    private external fun clear0(handle: Long): Boolean
    private external fun nearestAhead0(handle: Long, x: Float, y: Float, yawDeg: Float, directionDeg: Float, halfWidthM: Float, nowMs: Long): DoubleArray?
    private external fun positions0(handle: Long, x: Float, y: Float, nowMs: Long): DoubleArray?
    private external fun hiddenPositions0(handle: Long, x: Float, y: Float, nowMs: Long): DoubleArray?
    private external fun lastingPositions0(handle: Long, onlyEarlier: Boolean): DoubleArray?
}

/** Drives past the same made-up things with a memory in Kotlin and one in Rust, and compares everything they say after each step. */
internal object NativeMemoryCheck {
    /** [hits]: how often there was something to compare. */
    class Result(val isSame: Boolean, val text: String, val hits: Map<String, Int>)

    /** Everything a memory says after a step. */
    data class Answers(
        val nearestM: Float?, val measured: List<Pair<Float, Float>>, val hidden: List<Pair<Float, Float>>,
        val earlier: List<Pair<Float, Float>>, val lasting: List<Pair<Float, Float>>,
    )

    /** What happens in one step; the same for every memory. */
    class Step(
        val pose: LocalPose, val nowMs: Long, private val lensM: Float, private val size: RoverSize, private val shown: List<ObstaclePoint>, private val legs: List<ObstaclePoint>?,
        private val distanceM: Float?, private val floor: List<ObstaclePoint>?, private val earlier: List<Pair<Float, Float>>?, private val directionDeg: Float, private val isNewRun: Boolean,
    ) {
        fun on(memory: ObstacleMemory): Answers {
            memory.cameraAheadM = lensM
            memory.roverSize = size
            if (isNewRun) memory.clear()
            earlier?.let(memory::loadEarlier)
            memory.add(shown, pose, nowMs)
            legs?.let { memory.addLegs(it, pose, nowMs) }
            memory.addRange(distanceM, pose, nowMs)
            floor?.let { memory.floorSeen(pose, it, nowMs) }
            return Answers(
                memory.nearestAheadM(pose, directionDeg, nowMs), memory.positions(pose, nowMs), memory.hiddenPositions(pose, nowMs),
                memory.earlierPositions(), memory.lastingPositions(),
            )
        }
    }

    /** On and just beside the ends of what counts as measured. */
    private val LIMITS = listOf(ObstacleMemory.MIN_RANGE_M, ObstacleMemory.MAX_RANGE_M, ObstacleMemory.MAX_SONAR_M, ObstacleMemory.MAX_LEG_RANGE_M)
        .flatMap { listOf(Math.nextAfter(it, 0.0), it, Math.nextUp(it)) }

    private fun Random.between(low: Float, high: Float) = low + nextFloat() * (high - low)

    fun drive(seed: Long, steps: Int, each: (Step) -> Unit) {
        val random = Random(seed * 7919L + 13)
        val lens = random.between(-0.05f, 0.30f)
        val size = RoverSize(random.between(0.1f, 0.8f), random.between(0.1f, 0.8f))
        // Things that stand still, so that the same places are measured again and again.
        val things = List(12) { Pair(random.between(-1.2f, 1.2f), random.between(-1.2f, 1.2f)) }
        var pose = LocalPose()
        var now = 1_000_000L
        repeat(steps) {
            now += when (random.nextInt(50)) {
                0 -> random.nextInt(200_000).toLong()
                1 -> -random.nextInt(5_000).toLong() // the clock was set
                else -> 60L
            }
            pose = when (random.nextInt(15)) {
                0 -> LocalPose(xM = random.between(-1.2f, 1.2f), yM = random.between(-1.2f, 1.2f), yawDeg = random.between(-180f, 180f))
                in 1..3 -> pose.copy(yawDeg = pose.yawDeg + random.between(-5f, 5f))
                in 4..7 -> pose.copy(xM = pose.xM + random.between(-0.05f, 0.05f), yM = pose.yM + random.between(-0.05f, 0.05f))
                else -> pose
            }.copy(timestampNs = now * 1_000_000L)
            val yaw = Math.toRadians(pose.yawDeg.toDouble())
            val inFront = things.map { (x, y) ->
                val dx = x - pose.xM
                val dy = y - pose.yM
                ObstaclePoint((dx * cos(yaw) + dy * sin(yaw)).toFloat() - lens, (-dx * sin(yaw) + dy * cos(yaw)).toFloat())
            }
            fun about(p: ObstaclePoint) = ObstaclePoint(p.aheadM + random.between(-0.03f, 0.03f), p.leftM + random.between(-0.03f, 0.03f))
            fun atLimits() = LIMITS.filter { random.nextInt(8) == 0 }.map { ObstaclePoint(it, random.between(-0.3f, 0.3f)) }
            each(
                Step(
                    pose, now, lens, size,
                    shown = inFront.flatMap { p -> List(random.nextInt(4)) { about(p) } } +
                        List(random.nextInt(4)) { ObstaclePoint(random.between(-0.1f, 1f), random.between(-0.6f, 0.6f)) } + atLimits(),
                    legs = if (random.nextInt(3) != 0) null else inFront.take(3).map { about(it.copy(aheadM = it.aheadM + lens)) } + atLimits(),
                    distanceM = when (random.nextInt(6)) {
                        0 -> null
                        1 -> LIMITS[random.nextInt(LIMITS.size)]
                        2 -> Float.NaN
                        else -> random.between(0f, 0.8f)
                    },
                    floor = if (random.nextInt(4) != 0) null else List(random.nextInt(60)) { ObstaclePoint(random.between(0.2f, 2f), random.between(-0.5f, 0.5f)) },
                    earlier = if (random.nextInt(20) != 0) null else List(5) { Pair(random.between(-1.5f, 1.5f), random.between(-1.5f, 1.5f)) } + Pair(Float.NaN, 0f),
                    directionDeg = random.between(-90f, 90f),
                    isNewRun = random.nextInt(150) == 0,
                ),
            )
        }
    }

    fun run(drives: Int = 4, steps: Int = 80): Result {
        val hits = linkedMapOf("ahead" to 0, "measured" to 0, "hidden" to 0, "earlier" to 0, "lasting" to 0)
        var different: String? = null
        val ns = longArrayOf(0, 0)
        for (seed in 0 until drives) {
            val memories = listOf(ObstacleMemory(), ObstacleMemory())
            var n = 0
            drive(seed.toLong(), steps) { step ->
                n++
                val (kotlin, rust) = memories.mapIndexed { i, memory ->
                    val start = System.nanoTime()
                    NativeMemory.using(rust = i == 1) { step.on(memory) }.also { ns[i] += System.nanoTime() - start }
                }
                if (different == null && kotlin != rust) different = "other results than Kotlin in drive $seed, step $n"
                if (different == null && !memories[1].isInRust) different = "refused in drive $seed, step $n"
                fun hit(name: String, isHit: Boolean) { if (isHit) hits[name] = hits.getValue(name) + 1 }
                hit("ahead", kotlin.nearestM != null)
                hit("measured", kotlin.measured.isNotEmpty())
                hit("hidden", kotlin.hidden.isNotEmpty())
                hit("earlier", kotlin.earlier.isNotEmpty())
                hit("lasting", kotlin.lasting.isNotEmpty())
            }
        }
        if (different == null && hits.values.any { it == 0 }) different = "nothing to compare: $hits"
        val ms = ns.map { it / (drives * steps) / 1_000 / 1000f }
        val time = "ms per step Kotlin -> Rust: ${ms[0]} -> ${ms[1]}"
        return Result(different == null, if (different == null) "Rust memory in use, same numbers as Kotlin on this phone. $time" else "Rust memory not used, $different. $time", hits)
    }
}
