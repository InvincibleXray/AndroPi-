package io.github.invinciblexray.andropi.rust

import io.github.invinciblexray.andropi.core.PerceptionObjectType
import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.core.model.SafetyLevel
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.arbiter.CommandArbiter
import io.github.invinciblexray.andropi.nav.control.BackingOff
import io.github.invinciblexray.andropi.nav.control.LookAround
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.model.WorldObject
import io.github.invinciblexray.andropi.nav.safety.BodyRoom
import io.github.invinciblexray.andropi.nav.safety.NavigationSafetyGate
import io.github.invinciblexray.andropi.nav.safety.SafetyGateAction
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.NativeVision
import java.util.Random
import java.util.concurrent.atomic.AtomicInteger
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/** The numbers of one call, in the order in which Rust takes them. */
internal class Sent {
    private var all = DoubleArray(64)
    private var size = 0

    fun put(v: Double): Sent {
        if (size == all.size) all = all.copyOf(size * 2)
        all[size++] = v
        return this
    }

    fun put(v: Float) = put(v.toDouble())
    fun put(v: Long) = put(v.toDouble())
    fun put(v: Int) = put(v.toDouble())
    fun put(v: Boolean) = put(if (v) 1.0 else 0.0)

    /** A flag, and the value or 0. */
    fun maybe(v: Long?) = put(v != null).put(v ?: 0L)
    fun maybe(v: Float?) = put(v != null).put(v ?: 0f)
    fun maybe(v: Double?) = put(v != null).put(v ?: 0.0)

    fun numbers(): DoubleArray = all.copyOf(size)
}

/** The numbers of an answer, taken one after the other. Its size was looked at before. */
internal class Got(private val all: DoubleArray) {
    private var at = 0
    val left: Int get() = all.size - at

    fun double(): Double = all[at++]
    fun float(): Float = all[at++].toFloat()
    fun long(): Long = all[at++].toLong()
    fun int(): Int = all[at++].toInt()
    fun flag(): Boolean = all[at++] != 0.0
    fun longOrNull(): Long? {
        val isSet = flag()
        val v = long()
        return if (isSet) v else null
    }
}

/**
 * The deciding of [NavigationSafetyGate] and [CommandArbiter] in Rust (`gate.rs`), as a second opinion. Both work
 * everything out in Kotlin every time. When the two differ, the stricter one is sent, and Rust is not asked
 * again until the app starts anew ([problem]). So Rust can stop the rover, never let it go. Emergency stops and a lost
 * link never get here.
 */
internal object NativeGate {
    /** Set to false to leave Rust out. */
    @Volatile
    var isOn = true

    private val comparison = RustComparison("NativeGate") { NativeGateCheck.run().let { it.isSame to it.text } }

    /** Why Rust is not asked any more, or null. */
    @Volatile
    var problem: String? = null
        private set

    private val differenceCount = AtomicInteger()
    private val lateCount = AtomicInteger()

    /** How often an answer came too late while driving. */
    val late: Int get() = lateCount.get()

    /** How often the two came to different results while driving. */
    val differences: Int get() = differenceCount.get()

    /** For the operator: what became of Rust in the safety gate. */
    val report: String get() = problem ?: comparison.report

    /** For tests and replays only: waits until the comparison is done, see [RustComparison]. */
    fun awaitComparison(): Boolean = NativeVision.problem == null && comparison.await()

    /** For tests only: answers in place of the library. */
    @Volatile
    internal var fake: ((Question) -> DoubleArray?)? = null

    val isAvailable: Boolean
        get() = isOn && problem == null && (fake != null || NativeVision.problem == null && comparison.hasPassed())

    /** What Rust gets: only [numbers] for the arbiter, everything for the gate. */
    class Question(
        val numbers: DoubleArray, val answerSize: Int,
        val things: DoubleArray? = null, val solid: FloatArray = NOTHING, val walls: FloatArray = NOTHING, val cells: ByteArray = ByteArray(0),
    ) {
        val isForArbiter: Boolean get() = things == null

        /** Rust takes no other numbers. With one that is none, Kotlin decides alone as it always has. */
        val isFinite: Boolean
            get() = numbers.all { it.isFinite() } && things?.all { it.isFinite() } != false && solid.all { it.isFinite() } && walls.all { it.isFinite() }
    }

    /** [numbers] null: there is no second opinion. [isLate]: it took so long that the first one is too old as well. */
    class Answer(val numbers: DoubleArray?, val isLate: Boolean = false)

    private val NO_ANSWER = Answer(null)

    /** Nothing that goes wrong in here may keep the caller from sending what Kotlin has decided. */
    fun ask(put: () -> Question): Answer {
        if (!isAvailable) return NO_ANSWER
        val start = System.nanoTime()
        val question = runCatching(put).getOrElse {
            turnOff("the question failed: $it")
            return NO_ANSWER
        }
        if (!question.isFinite) return NO_ANSWER
        val stand = fake
        val r = runCatching { if (stand != null) stand(question) else answerNow(question) }.getOrNull()
        val tookMs = (System.nanoTime() - start) / 1_000_000L
        if (tookMs > LATE_MS) {
            // One pause of a phone (memory being cleaned up) makes Kotlin just as late: that tick stands still, no more.
            if (lateCount.incrementAndGet() >= MOST_LATE) turnOff("$MOST_LATE answers were late, the last one took $tookMs ms")
            return Answer(null, isLate = true)
        }
        if (r == null || !isUsable(r, question)) {
            turnOff("an answer was missing or of no use")
            return NO_ANSWER
        }
        return Answer(r)
    }

    /** For the comparison: the library itself, whatever became of it while driving. */
    internal fun answerNow(q: Question): DoubleArray? =
        if (q.things == null) arbitrate0(q.numbers) else vet0(q.numbers, q.things, q.solid, q.walls, q.cells)

    internal fun isUsable(r: DoubleArray, q: Question) = r.size == q.answerSize && r.all { it.isFinite() }

    /** The two came to different results: [what] each of them said. */
    fun differs(what: String) {
        differenceCount.incrementAndGet()
        turnOff("it came to another result than Kotlin: $what")
    }

    fun turnOff(why: String) {
        problem = "Rust left out of the safety gate, Kotlin decides alone: $why"
        android.util.Log.w("NativeGate", problem.orEmpty())
    }

    /** For tests only. */
    internal fun startAnew() {
        problem = null
        fake = null
        differenceCount.set(0)
        lateCount.set(0)
    }

    /** True when [a] is no motion, or the same way as [b] and not faster. */
    fun isWithin(a: Float, b: Float): Boolean = a == 0f || a > 0f && a <= b || a < 0f && a >= b

    /**
     * Puts where the rover stands and how big it is, and returns the states of the cells right around it. They are only looked
     * at when [withCells]: that a place was seen free is only asked for motions straight back or ahead. [withPoints]: the
     * solid points of the map go along with it.
     */
    fun putBody(to: Sent, world: NavigationWorldModel, withCells: Boolean, withPoints: Boolean = true): ByteArray {
        val map = world.spatialMap
        val size = world.roverSize
        val middleX = map.gridWidth / 2
        val middleY = map.gridHeight / 2
        // As far as a corner gets on these motions, and a cell more for the rounding.
        val reach = ceil((hypot(size.widthM, size.lengthM) / 2 + BodyRoom.BACK_AHEAD_M) / map.resolutionM).toInt().coerceIn(0, MAX_REACH) + 2
        val firstX = Math.round(world.pose.xM / map.resolutionM) + middleX - reach
        val firstY = Math.round(world.pose.yM / map.resolutionM) + middleY - reach
        val side = if (withCells) 2 * reach + 1 else 0
        to.put(world.pose.xM).put(world.pose.yM).put(Math.toRadians(world.pose.yawDeg.toDouble())).put(size.widthM).put(size.lengthM)
            .put(map.resolutionM).put(middleX).put(middleY).put(firstX).put(firstY).put(side)
            .put(if (withPoints) map.obstaclePoints.size else 0)
        val stood = if (withCells) map.stood else emptyList()
        to.put(stood.size)
        for (p in stood) to.put(p.xM).put(p.yM).put(Math.toRadians(p.yawDeg.toDouble()))
        return ByteArray(side * side) { i ->
            val gx = firstX + i % side
            val gy = firstY + i / side
            if (gx in 0 until map.gridWidth && gy in 0 until map.gridHeight) map.cells[gx][gy].state.ordinal.toByte() else OUTSIDE
        }
    }

    fun putLimits(to: Sent, safety: SafetyState) {
        to.put(safety.level == SafetyLevel.CAUTION).put(safety.speedLimitMps).put(safety.forwardBlocked).put(safety.forwardSpeedLimitMps)
    }

    /** x, y of the feet of walls and of where those go on. */
    fun walls(map: LocalSpatialMap): FloatArray = NativeBrain.flat(map.wallFeet + map.wallEnds)

    const val DISAGREE = "The two safety checks do not agree: standing still"
    const val LATE = "The safety check took too long: standing still"
    /** The source of a command that neither of the two asked for. */
    const val SOURCE = "SAFETY_CHECKS_DISAGREE"

    /** Half a tick of the navigator. Usually an answer takes far less than one millisecond. */
    private const val LATE_MS = 50L
    /** So many late answers since the app started, and Rust is left out. */
    const val MOST_LATE = 5
    private const val MAX_REACH = 100
    /** No state of a cell: outside of the map nothing is free. */
    private const val OUTSIDE: Byte = 3
    private val NOTHING = FloatArray(0)

    private external fun vet0(numbers: DoubleArray, things: DoubleArray, solid: FloatArray, walls: FloatArray, cells: ByteArray): DoubleArray?
    private external fun arbitrate0(numbers: DoubleArray): DoubleArray?
}

internal fun Random.between(low: Float, high: Float) = low + nextFloat() * (high - low)

internal fun <T> Random.oneOf(all: List<T>): T = all[nextInt(all.size)]

/**
 * Lets the gate and the arbiter decide about made-up commands in made-up places, in Kotlin and in Rust, and compares
 * everything they say, see [NativeGate]. Here Rust also gets the emergency stops and lost links.
 */
internal object NativeGateCheck {
    /** [hits]: how often each outcome came up. */
    class Result(val isSame: Boolean, val text: String, val hits: Map<String, Int>)

    fun run(rounds: Int = 60): Result {
        val hits = LinkedHashMap<String, Int>()
        val different = LinkedHashSet<String>()
        var asked = 0
        fun count(name: String, isSame: Boolean) {
            hits[name] = (hits[name] ?: 0) + 1
            if (!isSame) different.add(name)
        }
        for (seed in 0 until rounds) {
            val random = Random(seed * 7919L + 13)
            val gate = NavigationSafetyGate()
            val arbiter = CommandArbiter()
            val map = map(random)
            val size = RoverSize(random.between(0.1f, 0.4f), random.between(0.1f, 0.45f))
            var now = 1_700_000_000_000L + seed
            // Several ticks with one gate: it remembers how long it has turned without seeing, and for how long it saw again.
            val turnsBlind = seed % 4 == 0
            repeat(if (turnsBlind) 230 else 30) { tick ->
                val isBlind = turnsBlind && tick % 200 < 180
                asked++
                now += random.nextInt(200)
                val world = world(random, map, size, isBlind, now)
                val safety = safety(random, isBlind)
                val isConnected = random.nextInt(20) != 0
                val command = command(random, isBlind)
                val (verdict, isSame) = gate.compareWithRust(command, world, safety, isConnected, now)
                count("${verdict.action}", isSame)
                verdict.reasons.filter { it in OWN_REASONS }.forEach { count(it, isSame) }
                if (gate.isBlindTurnUsedUp) count("turned long enough without seeing", isSame)
                val (arbitrated, isSameChoice) = arbiter.compareWithRust(
                    random.nextInt(15) == 0, safety, isConnected, world.pose.trackingState, random.nextInt(15) == 0,
                    if (random.nextBoolean()) command(random, false) else null, if (random.nextInt(4) == 0) null else command(random, false), now,
                )
                count("${arbitrated.activePriority}", isSameChoice)
            }
        }
        return if (different.isEmpty()) Result(true, "Rust checks the safety gate, same results as Kotlin for $asked commands on this phone", hits)
        else Result(false, "Rust left out of the safety gate, other results than Kotlin in: ${different.joinToString()}", hits)
    }

    private val OWN_REASONS = setOf(NavigationSafetyGate.TOO_CLOSE_BESIDE, NavigationSafetyGate.NO_ROOM_TO_TURN, NavigationSafetyGate.NOT_FREE_BEHIND)
    private val SOURCES = listOf("AUTONOMOUS_NAV", "TURN_TO_PATH", LookAround.SOURCE, BackingOff.SOURCE, "MANUAL_DRIVE", "manual", "IDLE")

    /** 4 m by 4 m, mostly seen free. */
    fun map(random: Random): LocalSpatialMap {
        val map = LocalSpatialMap(gridWidth = 40, gridHeight = 41)
        val holes = random.nextInt(40)
        for (gx in 0 until map.gridWidth) for (gy in 0 until map.gridHeight) {
            val state = if (random.nextInt(200) >= holes) MapCellState.FREE else if (random.nextBoolean()) MapCellState.OCCUPIED else continue
            map.updateCell(gx, gy, state, 0.9f, 1L)
        }
        return map
    }

    /** The rover somewhere on [map], now and then at its edge, with things right beside it. */
    fun world(random: Random, map: LocalSpatialMap, size: RoverSize, isBlind: Boolean, nowMs: Long): NavigationWorldModel {
        val reach = if (random.nextInt(10) == 0) 2.1f else 1.5f
        val x = random.between(-reach, reach)
        val y = random.between(-reach, reach)
        val isAlone = isBlind && random.nextInt(5) != 0
        fun things(most: Int) = List(if (isAlone) 0 else random.nextInt(most + 1)) {
            val a = random.between(-3.2f, 3.2f)
            val d = random.between(0f, if (random.nextBoolean()) 0.35f else 1f)
            Pair(x + d * cos(a), y + d * sin(a))
        }
        map.obstaclePoints = things(4)
        map.hiddenPoints = things(2)
        map.wallFeet = things(2)
        map.wallEnds = things(1)
        map.stood = stood(random, x, y)
        val isUntrusted = isBlind || random.nextInt(12) == 0
        return NavigationWorldModel(
            pose = LocalPose(
                timestampNs = nowMs * 1_000_000L, xM = x, yM = y, yawDeg = random.between(-180f, 180f), confidence = random.nextFloat(),
                trackingState = if (random.nextInt(25) == 0) TrackingQuality.LOST else random.oneOf(listOf(TrackingQuality.TRACKING, TrackingQuality.DEGRADED)),
            ),
            spatialMap = map,
            geometryTrust = if (isUntrusted) GeometryTrustLevel.UNTRUSTED else random.oneOf(listOf(GeometryTrustLevel.TRUSTED, GeometryTrustLevel.DEGRADED)),
            timestampMs = nowMs - (if (random.nextInt(20) == 0) 1_001L else random.nextInt(1_001).toLong()),
            roverSize = size,
            semanticObjects = List(maxOf(0, random.nextInt(5) - 2)) { recognized(random, it, nowMs) },
            visionProblem = if (random.nextInt(15) == 0) "too dark" else null,
            isNothingToFollow = isBlind || random.nextInt(5) == 0,
        )
    }

    /** Now and then it was already there or a little behind. */
    fun stood(random: Random, x: Float, y: Float): List<LocalPose> = List(maxOf(0, random.nextInt(5) - 2)) {
        LocalPose(xM = x + random.between(-0.1f, 0.1f), yM = y + random.between(-0.1f, 0.1f), yawDeg = random.between(-180f, 180f))
    }

    private fun recognized(random: Random, id: Int, nowMs: Long): WorldObject {
        val isKnown = random.nextInt(4) != 0
        return WorldObject(
            trackId = id, label = random.oneOf(listOf("chair", "Person", "box")), objectType = random.oneOf(PerceptionObjectType.values().toList()),
            confidence = 0.8f, timestampMs = nowMs + 100L - random.nextInt(1_300), roverBearingDeg = random.between(-40f, 40f),
            roverXM = if (isKnown) random.between(0f, 2f) else random.oneOf(listOf(null, Float.NaN)), roverYM = if (isKnown) random.between(-1f, 1f) else null,
            widthM = random.oneOf(listOf(null, Float.NaN, 0.3f, 2f)),
        )
    }

    fun safety(random: Random, isBlind: Boolean): SafetyState {
        val level = if (isBlind || random.nextInt(3) != 0) SafetyLevel.NOMINAL else random.oneOf(listOf(SafetyLevel.CAUTION, SafetyLevel.CAUTION, SafetyLevel.EMERGENCY_STOP))
        return SafetyState(
            level = level, isEmergencyStop = level == SafetyLevel.EMERGENCY_STOP,
            speedLimitMps = random.oneOf(listOf(0f, 0.1f, 0.2f, 1f)), reasons = List(random.nextInt(3)) { "reason $it" },
            forwardBlocked = random.nextInt(10) == 0,
            forwardSpeedLimitMps = random.oneOf(listOf(Float.MAX_VALUE, Float.MAX_VALUE, 0f, 0.05f, 0.15f)),
            holdStill = random.nextInt(20) == 0,
        )
    }

    fun command(random: Random, isBlind: Boolean): MotionCommand {
        val turn = random.oneOf(listOf(0.6f, -0.6f, random.between(-2f, 2f)))
        if (isBlind && random.nextInt(8) != 0) return MotionCommand(0f, turn, source = "TURN_TO_PATH")
        return MotionCommand(
            linearVelocityMps = random.oneOf(listOf(0f, -0f, -0.12f, 0.12f, 0.35f, random.between(-0.4f, 0.4f), random.between(0f, 0.4f))),
            angularVelocityRadS = random.oneOf(listOf(0f, turn, turn)), emergencyStop = random.nextInt(25) == 0, source = random.oneOf(SOURCES),
        )
    }
}
