package io.github.invinciblexray.andropi.rust

import io.github.invinciblexray.andropi.localization.KnownPlaces
import io.github.invinciblexray.andropi.localization.Place
import io.github.invinciblexray.andropi.vision.NativeVision

/** The computing of [KnownPlaces] in Rust (`floor_match.rs`, `pose_graph.rs`). There is no Kotlin version: null = do without. */
internal object NativePlaces : KnownPlaces.Finder {
    override val isAvailable: Boolean get() = NativeVision.problem == null

    override fun view(picture: KnownPlaces.Picture, at: Place): ByteArray? =
        if (isAvailable) view0(picture.luma, numbers(picture, at), picture.freeToM) else null

    override fun match(known: ByteArray, picture: KnownPlaces.Picture, at: Place, searchM: Double, searchDeg: Double): KnownPlaces.Match? {
        if (!isAvailable) return null
        val r = match0(known, picture.luma, numbers(picture, at) + doubleArrayOf(searchM, searchDeg), picture.freeToM) ?: return null
        return KnownPlaces.Match(Place(at.x + r[0], at.y + r[1], at.yaw + Math.toRadians(r[2])), score = r[3], second = r[4], isSure = r[7] != 0.0)
    }

    override fun spread(places: List<Place>, steps: List<KnownPlaces.Step>): Pair<List<Place>, List<Boolean>>? {
        if (!isAvailable) return null
        val nodes = DoubleArray(places.size * 3) { places[it / 3].run { when (it % 3) { 0 -> x; 1 -> y; else -> yaw } } }
        val edges = DoubleArray(steps.size * EDGE)
        steps.forEachIndexed { i, s ->
            doubleArrayOf(s.from.toDouble(), s.to.toDouble(), s.by.x, s.by.y, s.by.yaw, if (s.isLoop) -s.unsureM else s.unsureM, s.unsureRad).copyInto(edges, i * EDGE)
        }
        val r = spread0(nodes, edges) ?: return null
        if (r[0] == 0.0) return null
        return Pair(List(places.size) { Place(r[1 + 3 * it], r[2 + 3 * it], r[3 + 3 * it]) }, List(steps.size) { r[1 + nodes.size + it] != 0.0 })
    }

    private fun numbers(p: KnownPlaces.Picture, at: Place) =
        doubleArrayOf(p.width.toDouble(), p.height.toDouble(), p.fx, p.fy, p.heightM, p.pitchDeg, p.aheadM, at.x, at.y, Math.toDegrees(at.yaw))

    private const val EDGE = 7

    private external fun view0(luma: ByteArray, numbers: DoubleArray, freeToM: FloatArray): ByteArray?
    private external fun match0(known: ByteArray, luma: ByteArray, numbers: DoubleArray, freeToM: FloatArray): DoubleArray?
    private external fun spread0(nodes: DoubleArray, edges: DoubleArray): DoubleArray?
}
