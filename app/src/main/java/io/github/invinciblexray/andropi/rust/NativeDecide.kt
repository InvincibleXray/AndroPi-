package io.github.invinciblexray.andropi.rust

import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.fusion.Point2D
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.nav.control.BackingOff
import io.github.invinciblexray.andropi.nav.control.BlindStarts
import io.github.invinciblexray.andropi.nav.control.DifferentialDriveController
import io.github.invinciblexray.andropi.nav.control.LookAround
import io.github.invinciblexray.andropi.nav.control.RefusedWays
import io.github.invinciblexray.andropi.nav.control.SteerInSteps
import io.github.invinciblexray.andropi.nav.control.TurnSteps
import io.github.invinciblexray.andropi.nav.model.LocalGoal
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.planner.PlannedPath
import io.github.invinciblexray.andropi.nav.planner.Waypoint
import io.github.invinciblexray.andropi.nav.safety.HoldStill
import io.github.invinciblexray.andropi.nav.safety.LosingSight
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.NativeVision
import io.github.invinciblexray.andropi.vision.RecommendedCorridor
import io.github.invinciblexray.andropi.vision.WallFoot
import java.util.Random
import java.util.concurrent.atomic.AtomicInteger
import kotlin.math.abs
import kotlin.math.atan
import kotlin.math.cos
import kotlin.math.sin

/**
 * When the rover turns, stops or goes back, in Rust (`decide.rs`): [BackingOff], [BlindStarts], [RefusedWays],
 * [SteerInSteps], [DifferentialDriveController], [HoldStill], [LosingSight], and in `turns.rs` [TurnSteps] and [LookAround]. Each keeps in Kotlin what it remembers and hands it
 * over with every call, so Kotlin can go on at any tick. Whatever comes out still passes the arbiter and
 * the safety gate, which always decide in Kotlin too ([NativeGate]). Only [HoldStill] is no proposal: the gate goes by
 * it, so Kotlin itself looks again before it lets the rover go on.
 *
 * Used only once both versions gave equal results on this very phone, see [NativeDecideCheck].
 */
internal object NativeDecide {
    /** Set to false to compare with the Kotlin versions. */
    @Volatile
    var isOn = true

    private val comparison = RustComparison("NativeDecide") { NativeDecideCheck.run().let { it.isSame to it.text } }

    /** What the comparison on this phone said. */
    val report: String get() = comparison.report

    /** For tests and replays only: waits until the comparison is done, see [RustComparison]. */
    fun awaitComparison(): Boolean = NativeVision.problem == null && comparison.await()

    /** What this thread is to use while the two versions are compared, else null. */
    private val chosen = ThreadLocal<Boolean?>()

    /** Does [work] with the Rust versions or with the Kotlin ones, whatever the comparison said. */
    fun <T> using(rust: Boolean, work: () -> T): T {
        val before = chosen.get()
        chosen.set(rust)
        try {
            return work()
        } finally {
            chosen.set(before)
        }
    }

    /** Does [work] in Kotlin alone when [isStopping]: nothing in front of an emergency stop waits for Rust. */
    fun <T> unless(isStopping: Boolean, work: () -> T): T = if (isStopping) using(false, work) else work()

    /** For tests only: answers in place of the library. */
    @Volatile
    internal var fake: ((what: Int, numbers: DoubleArray) -> DoubleArray?)? = null

    val isAvailable: Boolean
        get() {
            val choice = chosen.get()
            if (!isOn || choice == false) return false
            if (fake != null) return true
            return NativeVision.problem == null && (choice ?: comparison.hasPassed())
        }

    // The same numbers stand in `decide` of `decide.rs`.
    const val BACK_OFF = 0
    private const val OTHER_WAY = 1
    const val BLIND_IS_USED_UP = 2
    const val BLIND_NOTE = 3
    const val STEER = 4
    const val REFUSED_IS_CLOSED = 5
    const val REFUSED_NOTE = 6
    const val MOTION = 7
    const val FORWARD_SPEED = 8
    const val TURN_TOWARDS = 9
    const val IS_OPEN = 10
    const val HOLD_STILL = 11
    const val SIGHT_LOOK = 12
    const val SIGHT_SPOTS = 13
    const val TURN_STEP = 14
    const val LOOK_NEXT = 15
    const val LOOK_FACING_BLIND = 16
    const val LOOK_TURNS_LEFT = 17
    const val LOOK_AT_FEET = 18

    private val refusals = AtomicInteger()

    /** How often there was no answer of use so that Kotlin had to do it. */
    val refused: Int get() = refusals.get()

    private val NO_POINTS = FloatArray(0)
    private val NO_CELLS = ByteArray(0)

    /** The answer, [fixed] numbers and any number of times [each] more, or null: then the caller does it in Kotlin. */
    fun ask(
        what: Int, sent: Sent, fixed: Int, each: Int = 0, points: FloatArray = NO_POINTS, others: FloatArray = NO_POINTS, cells: ByteArray = NO_CELLS,
    ): Got? {
        val stand = fake
        val numbers = sent.numbers()
        val r = runCatching { if (stand != null) stand(what, numbers) else decide0(what, numbers, points, others, cells) }.getOrNull()
        val isUsable = r != null && r.all { it.isFinite() } && if (each == 0) r.size == fixed else r.size >= fixed && (r.size - fixed) % each == 0
        if (r == null || !isUsable) {
            refusals.incrementAndGet()
            return null
        }
        return Got(r)
    }

    /** For an answer whose size was right but that makes no sense: it counts as refused. */
    fun notUsed(): Nothing? {
        refusals.incrementAndGet()
        return null
    }

    /** See [BackingOff.needsOtherWay]. */
    fun isNoRoomForLong(sinceMs: Long, nowMs: Long): Boolean? =
        if (isAvailable) ask(OTHER_WAY, Sent().put(sinceMs).put(nowMs), fixed = 1)?.flag() else null

    private external fun decide0(what: Int, numbers: DoubleArray, points: FloatArray, others: FloatArray, cells: ByteArray): DoubleArray?
}

/**
 * Lets each of the classes of [NativeDecide] decide through made-up drives: once in Kotlin, once in Rust, and once with the
 * two taking turns, so that what is remembered goes from one to the other in the middle of it.
 */
internal object NativeDecideCheck {
    /** [hits]: how often each outcome came up. */
    class Result(val isSame: Boolean, val text: String, val hits: Map<String, Int>)

    /** What came out of one drive, and [inTurn], which does the next thing with the version whose turn it is. */
    class Drive(val random: Random, private val isRust: () -> Boolean) {
        val all = ArrayList<Any?>()
        val hits = ArrayList<String>()
        fun <T> inTurn(work: () -> T): T = NativeDecide.using(isRust(), work)
        fun <T> note(work: () -> T): T = inTurn(work).also { all.add(it) }
        fun hit(name: String, isHit: Boolean) { if (isHit) hits.add(name) }
    }

    val DRIVES: Map<String, (Drive) -> Unit> = linkedMapOf(
        "backing off" to ::backingOff, "blind starts" to ::blindStarts, "refused ways" to ::refusedWays, "steering" to ::steering,
        "driving" to ::driving, "holding still" to ::holdingStill, "losing sight" to ::losingSight,
        "turning in steps" to ::turningInSteps, "looking around" to ::lookingAround,
    )

    fun drive(seed: Long, work: (Drive) -> Unit, isRust: () -> Boolean): Drive = Drive(Random(seed), isRust).also(work)

    fun run(rounds: Int = 12): Result {
        val hits = LinkedHashMap<String, Int>()
        val different = LinkedHashSet<String>()
        val refusedBefore = NativeDecide.refused
        for ((name, work) in DRIVES) for (round in 0 until rounds) {
            val seed = round * 7919L + 13
            val kotlin = drive(seed, work) { false }
            kotlin.hits.forEach { hits[it] = (hits[it] ?: 0) + 1 }
            if (drive(seed, work) { true }.all != kotlin.all) different.add(name)
            val turns = Random(seed + 1)
            if (drive(seed, work) { turns.nextBoolean() }.all != kotlin.all) different.add("$name (in turns)")
        }
        val refused = NativeDecide.refused - refusedBefore
        if (refused > 0) different.add("$refused tasks refused")
        return if (different.isEmpty()) Result(true, "Rust decides about turning, stopping and going back, same results as Kotlin on this phone", hits)
        else Result(false, "Rust does not decide about turning, stopping and going back, other results than Kotlin in: ${different.joinToString()}", hits)
    }

    private const val START_MS = 1_700_000_000_000L

    /** It wants to turn beside things, and does what it is told; now and then its wheels only spin. */
    private fun backingOff(d: Drive) {
        val random = d.random
        val b = BackingOff()
        val map = NativeGateCheck.map(random)
        val size = RoverSize(random.between(0.12f, 0.3f), random.between(0.15f, 0.35f))
        var x = random.between(-1.4f, 1.4f)
        var y = random.between(-1.4f, 1.4f)
        var yaw = random.between(-180f, 180f)
        val placeX = x
        val placeY = y
        fun things(most: Int) = List(random.nextInt(most + 1)) {
            val a = random.between(-3.2f, 3.2f)
            val r = random.between(0.08f, 0.4f)
            Pair(placeX + r * cos(a), placeY + r * sin(a))
        }
        map.obstaclePoints = things(5)
        map.hiddenPoints = things(1)
        map.wallFeet = things(1)
        map.wallEnds = things(1)
        map.stood = NativeGateCheck.stood(random, x, y)
        val spins = random.nextInt(4) == 0
        val side = if (random.nextBoolean()) 0.6f else -0.6f
        var now = START_MS
        repeat(80) {
            now += when (random.nextInt(60)) { 0 -> 31_000; 1 -> -500; 2, 3 -> 700; else -> 60 + random.nextInt(80) }
            val wanted = when (random.nextInt(12)) {
                0 -> MotionCommand(0.1f, 0f, source = "AUTONOMOUS_NAV", timestampNs = now)
                1 -> MotionCommand(0f, 0f, source = "TURN_PAUSE", timestampNs = now)
                2 -> MotionCommand(0f, -side, source = "TURN_TO_PATH", timestampNs = now)
                else -> MotionCommand(0f, side, source = "TURN_TO_PATH", timestampNs = now)
            }
            val world = NavigationWorldModel(LocalPose(xM = x, yM = y, yawDeg = yaw), map, roverSize = size, timestampMs = now)
            val told = d.note { b.check(wanted, world, now) }
            d.all.add(b.doing)
            d.hit("${b.doing}", true)
            if (b.doing == BackingOff.Doing.NO_ROOM) d.hit("other way", d.note { b.needsOtherWay(now) })
            if (spins) return@repeat
            val a = Math.toRadians(yaw.toDouble()).toFloat()
            x += told.linearVelocityMps * 0.1f * cos(a)
            y += told.linearVelocityMps * 0.1f * sin(a)
            yaw += told.angularVelocityRadS * random.between(0f, 6f)
        }
    }

    /** A pose that stays near the last one, mostly. */
    private fun Drive.near(p: LocalPose) = LocalPose(
        xM = p.xM + random.between(-0.02f, 0.02f), yM = p.yM + random.between(-0.02f, 0.02f),
        yawDeg = if (random.nextInt(6) == 0) random.between(-180f, 180f) else p.yawDeg + random.between(-3f, 3f),
    )

    private fun blindStarts(d: Drive) {
        val b = BlindStarts()
        var pose = LocalPose()
        var now = START_MS
        repeat(80) {
            now += when (d.random.nextInt(40)) { 0 -> -500; in 1..5 -> 3_000; else -> 60 + d.random.nextInt(300) }
            pose = d.near(pose)
            val isUsedUp = d.note { b.isUsedUp(pose, false, now) }
            d.hit("allowance used up", isUsedUp)
            d.hit("more starts over seen floor", !d.note { b.isUsedUp(pose, true, now) } && isUsedUp)
            val (drives, isAllowance, isFree) = List(3) { d.random.nextInt(3) != 0 }
            val isMeasuredFree = isFree && d.random.nextInt(4) == 0
            d.inTurn { b.note(pose, drives, isAllowance, isMeasuredFree, now) }
        }
    }

    private fun refusedWays(d: Drive) {
        val r = RefusedWays()
        var pose = LocalPose()
        var now = START_MS
        var isRefused = false
        repeat(200) {
            now += if (d.random.nextInt(60) == 0) -500 else 60 + d.random.nextInt(80)
            // Mostly standing: only then the same heading is refused for a second.
            if (d.random.nextInt(12) == 0) pose = d.near(pose)
            if (d.random.nextInt(15) == 0) isRefused = !isRefused
            d.hit("way closed", d.note { r.isClosed(pose, now) })
            d.inTurn { r.note(pose, isRefused, now) }
            if (d.random.nextInt(40) == 0) r.wentBack(pose)
        }
    }

    private fun steering(d: Drive) {
        val s = SteerInSteps(d.random.between(0.1f, 0.3f))
        var at = START_MS
        val heading = d.random.between(-3.2f, 3.2f)
        repeat(80) {
            at += d.random.nextInt(200) - 10
            val v = d.random.oneOf(listOf(0f, 0.06f, 0.12f, d.random.between(0f, 0.35f)))
            val rate = d.note { s.turnRate(v, heading, heading + d.random.between(-0.5f, 0.5f), at) }
            d.hit(if (rate == 0f) "straight on" else "steers", true)
        }
    }

    private fun driving(d: Drive) {
        val random = d.random
        val c = DifferentialDriveController(lookaheadDistanceM = random.between(0.1f, 0.5f))
        repeat(40) {
            val pose = LocalPose(xM = random.between(-1f, 1f), yM = random.between(-1f, 1f), yawDeg = random.between(-180f, 180f), confidence = random.nextFloat())
            var x = pose.xM + random.between(-0.3f, 0.3f)
            var y = pose.yM + random.between(-0.3f, 0.3f)
            val a = if (random.nextBoolean()) Math.toRadians(pose.yawDeg.toDouble()).toFloat() + random.between(-0.6f, 0.6f) else random.between(-3.2f, 3.2f)
            val waypoints = List(random.nextInt(7)) {
                // Twice the same place is a piece of the path without a length.
                if (random.nextInt(8) != 0) {
                    x += 0.2f * cos(a) + random.between(-0.05f, 0.05f)
                    y += 0.2f * sin(a) + random.between(-0.05f, 0.05f)
                }
                Waypoint(x, y)
            }
            val path = PlannedPath(waypoints, 1f, generatedAtMs = START_MS)
            val goal = LocalGoal(x, y, positionToleranceM = random.between(0.05f, 0.3f))
            val limit = random.oneOf(listOf(0f, 0.05f, 0.12f, 0.35f, 1f))
            val motion = d.note { c.computeMotion(path, pose, goal, limit, START_MS) }
            d.hit(if (motion.source == "AUTONOMOUS_NAV") "${motion.direction}" else motion.source, true)
            d.note { c.forwardSpeed(limit, random.between(-2f, 2f), random.between(0f, 2f)) }
            val things = List(random.nextInt(5)) { Pair(pose.xM + random.between(-0.6f, 0.6f), pose.yM + random.between(-0.6f, 0.6f)) }
            d.hit("turns to the path", d.note { c.turnTowards(path, pose, START_MS, things, 0.11f) } != null)
            d.hit("open", d.note { c.isOpen(pose, a, things, 0.5f, 0.11f) })
        }
    }

    private fun holdingStill(d: Drive) {
        val random = d.random
        val h = HoldStill()
        var now = START_MS
        var telemetry = now
        var picture = now
        var isTrouble = false
        repeat(200) {
            now += if (random.nextInt(80) == 0) -500 else 50 + random.nextInt(100)
            if (random.nextInt(4) != 0) telemetry = now
            if (random.nextInt(4) != 0) picture = now
            if (random.nextInt(if (isTrouble) 4 else 25) == 0) isTrouble = !isTrouble
            val safety = SafetyState(
                isEmergencyStop = random.nextInt(80) == 0, holdStill = isTrouble, reasons = if (isTrouble) listOf("bump $it") else emptyList(),
                evaluatedAtMs = now, telemetryTimestampMs = if (random.nextInt(30) == 0) null else telemetry,
            )
            val isVerified = !isTrouble && random.nextInt(12) != 0
            val next = d.note { h.next(safety, isVerified, picture, now) }
            d.all.add(h.lastsMs(now))
            d.all.add(h.isRepeated)
            d.hit("holds still", next.holdStill && !isTrouble)
            d.hit("holds still again", next.holdStill && h.isRepeated)
        }
    }

    private fun losingSight(d: Drive) {
        val random = d.random
        val s = LosingSight()
        val map = NativeGateCheck.map(random)
        var now = START_MS
        var usual = random.between(0.4f, 0.9f)
        repeat(150) {
            now += when (random.nextInt(60)) { 0 -> 121_000; 1 -> -500; else -> random.nextInt(400) }
            if (random.nextInt(15) == 0) usual = random.between(0.1f, 0.9f)
            d.inTurn { s.look((usual + random.between(-0.05f, 0.05f)).takeIf { random.nextInt(20) != 0 }, now) }
            map.earlierPoints = emptyList()
            val pose = LocalPose(xM = random.between(-1f, 1f), yM = random.between(-1f, 1f), yawDeg = random.between(-180f, 180f))
            val world = NavigationWorldModel(pose, map, timestampMs = now)
            val droveForward = random.nextBoolean()
            d.all.add(d.inTurn { s.applyTo(world, droveForward, now) }.wayClosedBy)
            d.all.add(map.earlierPoints)
            d.all.add(s.isLosing)
            d.all.add(s.limit)
            d.hit("losing sight", s.isLosing)
            d.hit("place remembered", map.earlierPoints.isNotEmpty())
        }
    }

    /** It turns as it is told, further to one side than to the other; headings come late, and now and then there is none. */
    private fun turningInSteps(d: Drive) {
        val random = d.random
        val t = TurnSteps()
        val leftDeg = random.between(1f, 16f)
        val rightDeg = random.between(1f, 16f)
        var now = START_MS
        var yaw = random.between(-180f, 180f)
        var seenYaw = yaw
        var seenMs = now
        var side = 0.6f
        repeat(300) {
            now += when (random.nextInt(80)) {
                0 -> 700
                1 -> -300
                else -> 60 + random.nextInt(80)
            }
            if (random.nextInt(40) == 0) side = -side
            if (random.nextInt(5) != 0) {
                seenYaw = yaw
                seenMs = now - 30
            }
            val wanted = when (random.nextInt(90)) {
                0 -> null
                1 -> MotionCommand(0.1f, side, source = "AUTONOMOUS_NAV", timestampNs = now)
                2 -> MotionCommand(0f, Float.NaN, source = "TURN_TO_PATH", timestampNs = now)
                else -> MotionCommand(0f, side, source = "TURN_TO_PATH", timestampNs = now)
            }
            val errorDeg = when (random.nextInt(12)) {
                0 -> null
                1 -> Double.NaN
                else -> random.between(-120f, 120f).toDouble()
            }
            val heading = if (random.nextInt(60) == 0) Float.NaN else seenYaw
            val told = d.note { t.next(wanted, errorDeg, heading, seenMs, now) }
            val learned = t.learned
            d.all.add(learned)
            d.hit("turns for a step", told?.source == "TURN_TO_PATH")
            d.hit("stands after a step", told?.source == "TURN_PAUSE")
            d.hit("learned a short step", "1:" in learned)
            d.hit("learned a longer step", "2:" in learned || "3:" in learned)
            if (told?.source == "TURN_TO_PATH") {
                val turned = if (told.angularVelocityRadS > 0f) leftDeg else if (told.angularVelocityRadS < 0f) -rightDeg else 0f
                yaw = Math.IEEEremainder((yaw + turned * random.between(0.8f, 1.2f)).toDouble(), 360.0).toFloat()
            }
        }
    }

    /** It stands among walls, some of them plain, and looks for a way: it turns as it is told, and now and then it is moved. */
    private fun lookingAround(d: Drive) {
        val random = d.random
        val look = LookAround()
        val map = LocalSpatialMap(gridWidth = 40, gridHeight = 41)
        val size = RoverSize(random.between(0.12f, 0.3f), random.between(0.15f, 0.35f))
        // Seen in these directions, so far away, until that tick.
        class Wall(val towardsDeg: Float, val wideDeg: Float, val farM: Float, val until: Int)
        val walls = List(random.nextInt(4)) {
            Wall(random.between(-180f, 180f), random.between(20f, 90f), random.between(0.35f, 0.9f), if (random.nextBoolean()) random.nextInt(60) else 200)
        }
        val isPlain = random.nextBoolean()
        // No room to turn to any side; then it is moved more often.
        val isShutIn = random.nextInt(5) == 0
        val noRoomRad = random.between(-3.2f, 3.2f)
        val noRoomWideRad = random.oneOf(listOf(0f, 0.4f, 1.2f))
        fun newGoal() = LocalGoal(random.between(-3f, 3f), random.between(-3f, 3f), timestampMs = START_MS)
        fun picture(yawDeg: Float, tick: Int): WallFoot.Seen {
            val feet = ArrayList<Point2D>()
            val bare = ArrayList<Point2D>()
            val joined = ArrayList<Point2D>()
            for (column in 0 until WallFoot.COLUMNS) {
                val slope = 0.42f - 0.056f * column
                val deg = yawDeg + Math.toDegrees(atan(slope).toDouble())
                val wall = walls.firstOrNull { tick < it.until && abs(Math.IEEEremainder(deg - it.towardsDeg, 360.0)) <= it.wideDeg / 2 }
                if (wall == null || random.nextInt(8) == 0) {
                    bare.add(Point2D(0.95f, 0.95f * slope))
                } else {
                    val shown = if (column % 5 == 4) joined else feet
                    shown.add(Point2D(wall.farM, wall.farM * slope))
                }
            }
            return WallFoot.Seen(feet, bare, joined)
        }
        var pose = LocalPose(yawDeg = random.between(-180f, 180f))
        var goal = newGoal()
        var seen: WallFoot.Seen? = null
        var now = START_MS
        repeat(200) { tick ->
            now += 100 + random.nextInt(250)
            if (random.nextInt(60) == 0) goal = newGoal()
            if (random.nextInt(if (isShutIn) 10 else 100) == 0) pose = pose.copy(xM = pose.xM + random.between(-0.3f, 0.3f), yM = pose.yM + random.between(-0.3f, 0.3f))
            else if (random.nextInt(25) == 0) pose = d.near(pose)
            // Now and then the last picture comes once more.
            if (random.nextInt(5) != 0) seen = picture(pose.yawDeg, tick)
            val world = NavigationWorldModel(
                pose, map, timestampMs = now, roverSize = size, wallFeet = seen, wallFeetPose = pose,
                geometryTrust = if (isPlain && random.nextInt(4) != 0) GeometryTrustLevel.UNTRUSTED else GeometryTrustLevel.TRUSTED,
                recommendedCorridor = if (random.nextInt(6) == 0) RecommendedCorridor.NONE_AVAILABLE else RecommendedCorridor.CENTER,
                isStandingAllowance = random.nextInt(3) == 0, isNothingToFollow = isPlain && random.nextInt(3) != 0,
                wayClosedBy = if (isPlain && random.nextInt(8) == 0) LosingSight.LOSING_SIGHT else null,
            )
            d.inTurn { look.applyTo(world) }
            d.all.add(map.wallFeet)
            d.all.add(map.wallEnds)
            d.all.add(map.deadEnds)
            d.hit("wall remembered", map.wallFeet.isNotEmpty())
            d.hit("wall goes on", map.wallEnds.isNotEmpty())
            d.hit("way ends by a guess", map.deadEnds.size > map.wallFeet.size)

            val errorDeg = random.between(-180f, 180f).toDouble()
            val isLeft = d.note { look.isTurnLeft(errorDeg, pose) }
            d.hit("the long way round", isLeft != errorDeg > 0)
            val way = if (random.nextInt(4) == 0) null else random.between(-3.2f, 3.2f)
            val told = d.note {
                look.next(world, goal, now, wayOn = { way }) { heading ->
                    !isShutIn && abs(Math.IEEEremainder((heading - noRoomRad).toDouble(), 2 * Math.PI)) >= noRoomWideRad
                }
            }
            val yawRad = Math.toRadians(pose.yawDeg.toDouble()).toFloat()
            d.all.add(listOf(look.isDone, look.hadNoRoom, look.isUnderWay(pose, goal), look.isCircling(pose, goal), look.sawOpen(yawRad, pose), look.sawClosed(yawRad, pose)))
            d.all.add(look.lookedFrom())
            d.hit("looks further left", told != null && told.angularVelocityRadS > 0f)
            d.hit("looks further right", told != null && told.angularVelocityRadS < 0f)
            d.hit("looks all the way round", look.isCircling(pose, goal))
            d.hit("saw a way", look.sawOpen(yawRad, pose))
            d.hit("looked everywhere", look.isDone)
            d.hit("looked from too many places", look.isGivenUp)
            if (told != null && random.nextInt(10) == 0) {
                d.hit("no room for a look", look.skipForNoRoom(now))
            } else if (told != null) {
                val turned = random.between(4f, 15f) * if (told.angularVelocityRadS > 0f) 1 else -1
                pose = pose.copy(yawDeg = Math.IEEEremainder((pose.yawDeg + turned).toDouble(), 360.0).toFloat())
            }
            if (isPlain && random.nextInt(40) == 0) {
                val facing = Math.toRadians((pose.yawDeg + random.between(-16f, 16f)).toDouble()).toFloat()
                repeat(15) {
                    now += 60 + random.nextInt(60)
                    d.note { look.isFacingBlind(facing, pose, now) }
                }
                val isClosed = look.sawClosed(Math.toRadians(pose.yawDeg.toDouble()).toFloat(), pose)
                d.all.add(isClosed)
                d.hit("closed what it cannot see", isClosed)
            }
            when (random.nextInt(150)) {
                0 -> look.reset()
                in 1..4 -> look.interrupt()
                in 5..8 -> look.closeFacing(pose)
            }
        }
    }
}
