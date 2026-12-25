package io.github.invinciblexray.andropi.rust

import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.vision.NativeVision
import java.util.concurrent.atomic.AtomicInteger

/**
 * The computing for the way, the map and the place of the rover in Rust (`rust/robobrain`). It gives the same
 * numbers as the Kotlin versions. What is remembered stays in Kotlin: every call gets all it needs and
 * keeps nothing. Where the library is missing, or it refuses, every function here returns null and the
 * caller does the work in Kotlin, at any moment of a drive.
 *
 * The safety gate, the arbiter and [io.github.invinciblexray.andropi.nav.planner.PathValidator] are not here: they
 * check in Kotlin what comes out of it.
 *
 * Before the first use both versions do the same tasks on this very phone, see [NativeBrainCheck]. Only
 * when every result is equal is the library used.
 */
internal object NativeBrain {
    /** Set to false to compare with the Kotlin versions. */
    @Volatile
    var isOn = true

    private val comparison = RustComparison("NativeBrain") { NativeBrainCheck.run().let { it.isSame to it.text } }

    /** What the comparison on this phone said, with the time both versions took. */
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

    val isAvailable: Boolean
        get() {
            if (!isOn || NativeVision.problem != null) return false
            chosen.get()?.let { return it }
            return comparison.hasPassed()
        }

    /** x, y, x, y ... */
    fun flat(points: List<Pair<Float, Float>>): FloatArray {
        val out = FloatArray(points.size * 2)
        points.forEachIndexed { i, (x, y) ->
            out[2 * i] = x
            out[2 * i + 1] = y
        }
        return out
    }

    private fun flag(b: Boolean) = if (b) 1.0 else 0.0

    /** How a search ended, see [plan]; the same numbers stand in `plan.rs`. */
    const val FOUND = 0
    const val GOAL_OUTSIDE = 1
    const val GOAL_ON_OBSTACLE = 2
    const val GOAL_NEAR_OBSTACLE = 3
    const val GOAL_WALLED_OFF = 4
    const val NO_WAY = 5
    const val TOO_LONG = 6
    const val WAITING = 7

    class Plan(val code: Int, val expanded: Int, val way: List<Pair<Int, Int>>)

    /** The way to the goal, or [partly] as far towards it as the cells were seen free. */
    fun plan(
        partly: Boolean, map: LocalSpatialMap, withEarlier: Boolean, pose: LocalPose, goalX: Float, goalY: Float, toleranceM: Float,
        inflationCells: Int, maxIterations: Int, lastEnd: Pair<Float, Float>?,
    ): Plan? {
        if (!isAvailable) return null
        val measured = map.obstaclePoints
        val r = answer(plan0(
            partly, map.states(), flat(if (withEarlier) measured + map.earlierPoints else measured), flat(map.guessedPoints),
            doubleArrayOf(
                map.gridWidth.toDouble(), map.gridHeight.toDouble(), map.resolutionM.toDouble(), measured.size.toDouble(),
                pose.xM.toDouble(), pose.yM.toDouble(), pose.yawDeg.toDouble(), goalX.toDouble(), goalY.toDouble(), toleranceM.toDouble(),
                inflationCells.toDouble(), map.clearanceM.toDouble(), maxIterations.toDouble(),
                flag(lastEnd != null), (lastEnd?.first ?: 0f).toDouble(), (lastEnd?.second ?: 0f).toDouble(),
            ),
        )) ?: return null
        return Plan(r[0].toInt(), r[1].toInt(), List(r.size / 2 - 1) { Pair(r[2 + 2 * it].toInt(), r[3 + 2 * it].toInt()) })
    }

    class Way(val isFacing: Boolean, val closesYaw: Boolean, val headingRad: Float?, val drive: Boolean)

    /** The direction for the next decimetres; [path] and [closed] as in the way chooser. */
    fun choose(
        map: LocalSpatialMap, things: List<Pair<Float, Float>>, path: FloatArray, closed: FloatArray, pose: LocalPose, yawRad: Float, halfWidthM: Float, mayDrive: Boolean, lastHeading: Float?,
    ): Way? {
        if (!isAvailable) return null
        val r = answer(choose0(
            map.states(), flat(things), path, closed,
            doubleArrayOf(
                map.gridWidth.toDouble(), map.gridHeight.toDouble(), map.resolutionM.toDouble(), pose.xM.toDouble(), pose.yM.toDouble(), yawRad.toDouble(),
                map.clearanceM.toDouble(), halfWidthM.toDouble(), flag(mayDrive), flag(lastHeading != null), (lastHeading ?: 0f).toDouble(),
            ),
        )) ?: return null
        return Way(r[0] != 0.0, r[1] != 0.0, if (r[2] != 0.0) r[3].toFloat() else null, r[4] != 0.0)
    }

    /**
     * Puts one picture into the map. Writes over [states], [confidence], [touched] (cells that were updated),
     * [floorLines] and [floorLinesMs]; returns the numbers of occupied, free and unknown cells and
     * the sum of the confidence. After null nothing was written.
     */
    fun addToMap(
        map: LocalSpatialMap, nowMs: Long, states: ByteArray, confidence: FloatArray, touched: ByteArray, floorLines: IntArray, floorLinesMs: LongArray,
        stretches: FloatArray, floor: FloatArray, solidBefore: IntArray, solid: IntArray,
        minConfidence: Float, pose: LocalPose, footprintM: Float, cameraAheadM: Float, cameraHeightM: Float, fade: Float?,
    ): DoubleArray? = if (!isAvailable) null else answer(map0(
        nowMs, states, confidence, touched, floorLines, floorLinesMs, stretches, floor, solidBefore, solid,
        doubleArrayOf(
            map.gridWidth.toDouble(), map.gridHeight.toDouble(), map.resolutionM.toDouble(), minConfidence.toDouble(),
            pose.xM.toDouble(), pose.yM.toDouble(), pose.yawDeg.toDouble(), footprintM.toDouble(), cameraAheadM.toDouble(), cameraHeightM.toDouble(),
            flag(fade != null), (fade ?: 0f).toDouble(),
        ),
    ))

    /** How many lines of sight to the places [floor] went through each of [places] (nearer than [nearM]), left and right of it ([sideFromM] to [sideToM]). */
    fun seenThrough(
        places: FloatArray, floor: FloatArray, pose: LocalPose, cameraAheadM: Float, cellM: Float, nearM: Float, sideFromM: Float, sideToM: Float,
    ): DoubleArray? =
        if (!isAvailable) null else answer(seenThrough0(
            places, floor, doubleArrayOf(pose.xM.toDouble(), pose.yM.toDouble(), pose.yawDeg.toDouble(), cameraAheadM.toDouble(), cellM.toDouble(), nearM.toDouble(), sideFromM.toDouble(), sideToM.toDouble()),
        ))

    /** Step over the floor, points that agree, points, spread, confidence, then angle and step of single points; empty = not measured. */
    fun floorStep(rows: FloatArray, pitchDeg: Float, fy: Float, cy: Float, heightM: Float, dtSec: Float, isCompensated: Boolean): DoubleArray? =
        if (!isAvailable) null else answer(floorStep0(
            rows, doubleArrayOf(pitchDeg.toDouble(), fy.toDouble(), cy.toDouble(), heightM.toDouble(), dtSec.toDouble(), flag(isCompensated)),
        ))

    /** x, y, yaw (deg), confidence, that of the pictures, that of the gyro, 0 tracking / 1 degraded / 2 lost. */
    fun nextPose(numbers: DoubleArray): DoubleArray? = if (isAvailable) answer(pose0(numbers)) else null

    /** Numbers of one landmark in the answer of [landmarks]. */
    const val LANDMARK_SIZE = 22

    /** [known]: x, y, quality; [points]: place before, place now, confidence. New ones only with [luma]. */
    fun landmarks(known: FloatArray, points: FloatArray, luma: ByteArray?, w: Int, h: Int, pose: LocalPose, max: Int, groundM: Float): DoubleArray? =
        if (!isAvailable) null else answer(landmarks0(
            known, points, luma, w, h, doubleArrayOf(pose.xM.toDouble(), pose.yM.toDouble(), pose.yawDeg.toDouble(), max.toDouble(), groundM.toDouble()),
        ))

    /** Number of the keyframe that shows what is [visible], and how much of it; empty = none. */
    fun keyframe(visible: ByteArray, stored: ByteArray, sizes: IntArray, maxDistance: Int, minMatches: Int): DoubleArray? =
        if (isAvailable) answer(keyframe0(visible, stored, sizes, maxDistance, minMatches)) else null

    /** Error of the camera's tilt (rad) from angle and step of floor points; empty = they do not tell it. */
    fun tiltError(points: DoubleArray): DoubleArray? = if (isAvailable) answer(tilt0(points)) else null

    private val refusals = AtomicInteger()

    /** How often the library refused a task so that Kotlin had to do it. */
    val refused: Int get() = refusals.get()

    private fun answer(result: DoubleArray?): DoubleArray? = result.also { if (it == null) refusals.incrementAndGet() }

    private external fun plan0(partly: Boolean, states: ByteArray, points: FloatArray, guesses: FloatArray, numbers: DoubleArray): DoubleArray?
    private external fun choose0(states: ByteArray, solid: FloatArray, path: FloatArray, closed: FloatArray, numbers: DoubleArray): DoubleArray?
    private external fun map0(
        nowMs: Long, states: ByteArray, confidence: FloatArray, touched: ByteArray, floorLines: IntArray, floorLinesMs: LongArray,
        stretches: FloatArray, floor: FloatArray, solidBefore: IntArray, solid: IntArray, numbers: DoubleArray,
    ): DoubleArray?
    private external fun seenThrough0(places: FloatArray, floor: FloatArray, numbers: DoubleArray): DoubleArray?
    private external fun floorStep0(rows: FloatArray, numbers: DoubleArray): DoubleArray?
    private external fun pose0(numbers: DoubleArray): DoubleArray?
    private external fun landmarks0(known: FloatArray, points: FloatArray, luma: ByteArray?, w: Int, h: Int, numbers: DoubleArray): DoubleArray?
    private external fun keyframe0(visible: ByteArray, stored: ByteArray, sizes: IntArray, maxDistance: Int, minMatches: Int): DoubleArray?
    private external fun tilt0(points: DoubleArray): DoubleArray?
}
