package io.github.invinciblexray.andropi.rust

import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.core.model.CameraGeometry
import io.github.invinciblexray.andropi.mapping.ObstaclePoint
import io.github.invinciblexray.andropi.vision.FlowVector
import io.github.invinciblexray.andropi.vision.GeometricVisionPipeline
import io.github.invinciblexray.andropi.vision.NativeVision
import java.nio.ByteBuffer
import java.util.Random

/**
 * Tells the floor from what stands on it in Rust (`split.rs`): [GeometricVisionPipeline.splitFloor] with
 * [io.github.invinciblexray.andropi.vision.Expansion], for all points of a picture in one call. It gives bit for bit
 * the same numbers as the Kotlin version. Where the library is missing, or it refuses, Kotlin does the work.
 *
 * Before the first use both versions do the same tasks on this very phone, see [NativeSplitCheck].
 */
internal object NativeSplit {
    /** Set to false to compare with the Kotlin version. */
    @Volatile
    var isOn = true

    private val comparison = RustComparison("NativeSplit") { NativeSplitCheck.run().let { it.isSame to it.text } }

    /** What the comparison on this phone said, with the time both versions took. */
    val report: String get() = comparison.report

    /** For tests and replays only: waits until the comparison is done, see [RustComparison]. */
    fun awaitComparison(): Boolean = NativeVision.problem == null && comparison.await()

    val isAvailable: Boolean
        get() = isOn && NativeVision.problem == null && comparison.hasPassed()

    /**
     * Whatever the comparison said; null = Kotlin has to do it. [picture] is the one the points were followed from,
     * [radius] that of the patch they were followed by.
     */
    fun splitNow(
        picture: CameraFrame, vectors: List<FlowVector>, geometry: CameraGeometry, pitchDeg: Float, speedMps: Float, dtSec: Float,
        foeX: Float, foeY: Float, width: Int, height: Int, minMovePx: Float, grainy: Boolean, radius: Int,
    ): GeometricVisionPipeline.FloorSplit? {
        if (NativeVision.problem != null || picture.width != width || picture.height != height) return null
        val luma = picture.luma ?: return null
        val points = FloatArray(vectors.size * 4)
        vectors.forEachIndexed { i, v ->
            points[4 * i] = v.prevX
            points[4 * i + 1] = v.prevY
            points[4 * i + 2] = v.currX
            points[4 * i + 3] = v.currY
        }
        // Angles are made here: not every Java turns degrees into the same last bit.
        val drive = doubleArrayOf(
            Math.toRadians(pitchDeg.toDouble()), Math.toRadians(3.0), geometry.focalPxX(width).toDouble(), geometry.focalPxY(height).toDouble(), geometry.heightM.toDouble(),
            speedMps.toDouble(), dtSec.toDouble(), foeX.toDouble(), foeY.toDouble(), minMovePx.toDouble(),
        )
        val r = split0(luma, width, height, points, drive, radius, grainy) ?: return null
        val above = r[6].toInt()
        val obstacles = r[7].toInt()
        val floor = (r.size - 8 - above) / 2 - obstacles
        fun emptyUpTo(sector: Int) = if (r[2 * sector] != 0.0) r[2 * sector + 1].toFloat() else null
        fun places(from: Int, count: Int) = List(count) { ObstaclePoint(r[from + 2 * it].toFloat(), r[from + 2 * it + 1].toFloat()) }
        return GeometricVisionPipeline.FloorSplit(
            List(above) { vectors[r[8 + it].toInt()] }, emptyUpTo(0), emptyUpTo(1), emptyUpTo(2),
            places(8 + above, obstacles), places(8 + above + 2 * obstacles, floor),
        )
    }

    private external fun split0(luma: ByteArray, w: Int, h: Int, points: FloatArray, drive: DoubleArray, radius: Int, grainy: Boolean): DoubleArray?
}

/** Does the same made-up tasks with both versions and compares every number, see [NativeSplit]. */
internal object NativeSplitCheck {
    /** [withFloor], [withObstacles]: in how many tasks floor and things were found. */
    data class Result(val isSame: Boolean, val text: String, val withFloor: Int, val withObstacles: Int)

    /** One picture with its points, and all that is known about the drive. */
    class Task(
        val picture: CameraFrame, val vectors: List<FlowVector>, val geometry: CameraGeometry, val pitchDeg: Float, val speedMps: Float, val dtSec: Float,
        val foeX: Float, val foeY: Float, val grainy: Boolean,
    ) {
        private val minMovePx = if (grainy) 1.2f else 0.5f

        /** By the function the app uses, in Kotlin while [NativeSplit.isAvailable] is false. */
        fun inApp(pipeline: GeometricVisionPipeline) =
            pipeline.splitFloor(picture, vectors, geometry, pitchDeg, speedMps, dtSec, foeX, foeY, picture.width, picture.height, minMovePx, grainy)

        /** The patches are as wide as those of the pipeline. */
        fun inRust() =
            NativeSplit.splitNow(picture, vectors, geometry, pitchDeg, speedMps, dtSec, foeX, foeY, picture.width, picture.height, minMovePx, grainy, if (grainy) 7 else 4)
    }

    private fun Random.between(low: Float, high: Float) = low + nextFloat() * (high - low)

    /** A floor with tiles before a wall and boxes, with grain; seen while driving on, by points of which some jump. */
    fun task(random: Random, w: Int, h: Int): Task {
        val geometry = CameraGeometry(heightM = random.between(0.1f, 0.3f), mountPitchDeg = 0f, hfovDeg = 68f, vfovDeg = 54f, isCalibrated = true)
        val tile = 3 + random.nextInt(20)
        val contrast = random.nextInt(120)
        val grain = 1 + random.nextInt(12)
        val foot = IntArray(4) { h / 2 + random.nextInt(h / 2 + 10) }
        val light = ByteArray(w * h)
        for (y in 0 until h) for (x in 0 until w) {
            val isWall = y < foot[x * 4 / w]
            val pattern = if ((x / tile + y / (if (isWall) 2 * tile else tile)) % 2 == 0) contrast else 0
            light[y * w + x] = ((if (isWall) 90 else 60) + pattern + random.nextInt(grain)).toByte()
        }
        val speed = random.between(0.05f, 0.5f)
        val dt = random.between(0.03f, 0.2f)
        val pitchDeg = random.between(-3f, 12f)
        val foeX = w / 2f + random.between(-5f, 5f)
        val foeY = h / 2f + random.between(-5f, 5f)
        val noise = if (random.nextBoolean()) 0.05f else 0.6f
        val fy = geometry.focalPxY(h)
        val vectors = List(20 + random.nextInt(130)) {
            val x = random.between(0f, w - 1f)
            val y = random.between(if (random.nextInt(4) == 0) 0f else h * 0.5f, h - 1f)
            val down = kotlin.math.tan(Math.toRadians(pitchDeg.toDouble()) + kotlin.math.atan(((y - h / 2f) / fy).toDouble())).toFloat()
            val floorM = if (down > 0.04f) geometry.heightM / down else 5f
            val farM = if (random.nextInt(4) == 0) random.between(0.2f, 1.5f) else floorM
            val k = speed * dt / farM
            val jump = if (random.nextInt(12) == 0) 15f else noise
            FlowVector(x, y, x + (x - foeX) * k + random.between(-jump, jump), y + (y - foeY) * k + random.between(-jump, jump), confidence = random.nextFloat())
        }
        val picture = CameraFrame(sequenceNumber = 1, timestampNs = 1, width = w, height = h, yBuffer = ByteBuffer.wrap(light))
        return Task(picture, vectors, geometry, pitchDeg, speed, dt, foeX, foeY, random.nextInt(3) == 0)
    }

    /** Must be called while [NativeSplit.isAvailable] is false, so that the normal function runs in Kotlin. */
    fun run(rounds: Int = 40, w: Int = 320, h: Int = 240): Result {
        val pipeline = GeometricVisionPipeline()
        val ns = longArrayOf(0, 0)
        var different = 0
        var withFloor = 0
        var withObstacles = 0
        for (seed in 0 until rounds) {
            val task = task(Random(seed * 7919L + 13), w, h)
            // Copied once for both; the app has it from following the points.
            task.picture.luma
            val start = System.nanoTime()
            val kotlin = task.inApp(pipeline)
            val middle = System.nanoTime()
            val rust = task.inRust()
            ns[0] += middle - start
            ns[1] += System.nanoTime() - middle
            if (kotlin != rust) different++
            if (kotlin.floorPoints.isNotEmpty()) withFloor++
            if (kotlin.obstacles.isNotEmpty()) withObstacles++
        }
        val ms = "ms Kotlin -> Rust: ${ns[0] / rounds / 10_000 / 100f} -> ${ns[1] / rounds / 10_000 / 100f}"
        val problem = when {
            different > 0 -> "other results than Kotlin in $different of $rounds pictures"
            withFloor == 0 || withObstacles == 0 -> "nothing to compare"
            else -> null
        }
        return if (problem == null) Result(true, "Rust floor split in use, same numbers as Kotlin on this phone. $ms", withFloor, withObstacles)
        else Result(false, "Rust floor split not used, $problem. $ms", withFloor, withObstacles)
    }
}
