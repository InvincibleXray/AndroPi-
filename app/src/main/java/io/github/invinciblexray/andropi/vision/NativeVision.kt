package io.github.invinciblexray.andropi.vision

import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.rust.RustComparison

/**
 * The heavy loops of the vision in Rust (`rust/robobrain`). They give bit for bit the same numbers as the
 * Kotlin versions, only sooner. Where the library is missing, or it refuses, every function here returns
 * null and the caller does the work in Kotlin.
 *
 * Before the first use both versions work on the same made-up pictures on this very phone. Only when every
 * number is equal is the library used.
 */
internal object NativeVision {
    /** Set to false to compare with the Kotlin versions. */
    @Volatile
    var isOn = true

    /** Why the library is not in use, or null. */
    val problem: String? = try {
        // On a PC (tests) the file is named; in the app it is part of the APK.
        val file = System.getProperty("robobrain.library") ?: System.getenv("ROBOBRAIN_LIBRARY")
        if (file != null) System.load(file) else System.loadLibrary("robobrain")
        null
    } catch (e: Throwable) {
        e.message ?: e.javaClass.simpleName
    }

    private val comparison = RustComparison("NativeVision") { NativeVisionCheck.run().let { it.isSame to it.text } }

    /** What the comparison on this phone said, with the time both versions took. */
    val report: String get() = comparison.report

    /** For tests and replays only: waits until the comparison is done, see [RustComparison]. */
    fun awaitComparison(): Boolean = problem == null && comparison.await()

    val isAvailable: Boolean
        get() {
            if (!isOn || problem != null) return false
            return comparison.hasPassed()
        }

    fun corners(
        luma: ByteArray, width: Int, height: Int, maxFeatures: Int, minQuality: Float, minDistance: Int, patchRadius: Int, borderMargin: Int, sampleStep: Int,
    ): List<FeaturePoint>? {
        if (!isAvailable) return null
        return cornersNow(luma, width, height, maxFeatures, minQuality, minDistance, patchRadius, borderMargin, sampleStep)
    }

    internal fun cornersNow(
        luma: ByteArray, width: Int, height: Int, maxFeatures: Int, minQuality: Float, minDistance: Int, patchRadius: Int, borderMargin: Int, sampleStep: Int,
    ): List<FeaturePoint>? {
        val c = corners0(luma, width, height, maxFeatures, minQuality, minDistance, patchRadius, borderMargin, sampleStep) ?: return null
        return List(c.size / 3) { FeaturePoint(c[it * 3], c[it * 3 + 1], c[it * 3 + 2]) }
    }

    fun small(luma: ByteArray, width: Int, height: Int): FloatArray? = if (isAvailable) small0(luma, width, height) else null

    internal fun smallNow(luma: ByteArray, width: Int, height: Int) = small0(luma, width, height)

    fun noise(luma: ByteArray, width: Int, height: Int): Float? = if (isAvailable) noiseNow(luma, width, height) else null

    internal fun noiseNow(luma: ByteArray, width: Int, height: Int): Float? = noise0(luma, width, height)?.firstOrNull()

    /** What [io.github.invinciblexray.andropi.sensors.VisibilityEstimator] makes its number of. */
    fun clearness(luma: ByteArray, width: Int, height: Int): DoubleArray? = if (isAvailable) clearnessNow(luma, width, height) else null

    internal fun clearnessNow(luma: ByteArray, width: Int, height: Int): DoubleArray? = clearness0(luma, width, height)

    fun average(luma: ByteArray, width: Int, height: Int): ByteArray? = if (isAvailable) average0(luma, width, height) else null

    internal fun averageNow(luma: ByteArray, width: Int, height: Int) = average0(luma, width, height)

    /** Follows [points], each search starting in the small pictures at the motion ([guessX], [guessY]) of the turn. */
    fun track(
        tracker: LucasKanadeOpticalFlow, prev: CameraFrame, now: CameraFrame, smallPrev: SmallImage, smallNow: SmallImage, points: List<FeaturePoint>,
        guessX: (Float, Float) -> Float, guessY: (Float, Float) -> Float,
    ): List<FlowVector>? = if (isAvailable) trackNow(tracker, prev, now, smallPrev, smallNow, points, guessX, guessY) else null

    internal fun trackNow(
        tracker: LucasKanadeOpticalFlow, prev: CameraFrame, now: CameraFrame, smallPrev: SmallImage, smallNow: SmallImage, points: List<FeaturePoint>,
        guessX: (Float, Float) -> Float, guessY: (Float, Float) -> Float,
    ): List<FlowVector>? {
        if (prev.width != now.width || prev.height != now.height) return null
        val a = prev.luma ?: return null
        val b = now.luma ?: return null
        val at = FloatArray(points.size * 2)
        val guess = FloatArray(points.size * 2)
        points.forEachIndexed { i, p ->
            at[2 * i] = p.x
            at[2 * i + 1] = p.y
            guess[2 * i] = guessX(p.x, p.y)
            guess[2 * i + 1] = guessY(p.x, p.y)
        }
        val r = track0(
            a, b, prev.width, prev.height, smallPrev.px, smallNow.px, at, guess, tracker.windowRadius, tracker.maxIterations, tracker.minEigThreshold, tracker.maxErrorSsd,
        ) ?: return null
        return List(points.size) { i ->
            FlowVector(points[i].x, points[i].y, r[4 * i], r[4 * i + 1], r[4 * i + 2], isValid = r[4 * i + 3] != 0f)
        }
    }

    private external fun corners0(
        luma: ByteArray, w: Int, h: Int, max: Int, quality: Float, distance: Int, radius: Int, border: Int, step: Int,
    ): FloatArray?

    private external fun small0(luma: ByteArray, w: Int, h: Int): FloatArray?
    private external fun noise0(luma: ByteArray, w: Int, h: Int): FloatArray?
    private external fun clearness0(luma: ByteArray, w: Int, h: Int): DoubleArray?
    private external fun average0(luma: ByteArray, w: Int, h: Int): ByteArray?
    private external fun track0(
        prev: ByteArray, now: ByteArray, w: Int, h: Int, smallPrev: FloatArray, smallNow: FloatArray, points: FloatArray, guess: FloatArray,
        radius: Int, iterations: Int, minEig: Float, maxError: Float,
    ): FloatArray?
}
