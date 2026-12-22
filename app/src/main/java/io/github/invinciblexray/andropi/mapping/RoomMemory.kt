package io.github.invinciblexray.andropi.mapping

import io.github.invinciblexray.andropi.core.model.CameraFrame
import io.github.invinciblexray.andropi.localization.LocalPose
import java.io.File
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import kotlinx.serialization.Serializable
import kotlinx.serialization.encodeToString
import kotlinx.serialization.json.Json

/** What stood around a place where the rover once started. x ahead, y left of that start, metres. */
@Serializable
data class SavedRoom(val savedAtMs: Long, val w: Int, val h: Int, val hfovDeg: Float, val view: String, val x: List<Float>, val y: List<Float>) {
    fun placeView() = PlaceView(w, h, view.chunked(2) { it.toString().toInt(16).toByte() }.toByteArray(), hfovDeg)
}

/**
 * Keeps the obstacles of a drive for the next one. They count again only when the camera recognises the
 * place the rover starts from, and only as "something stood here": the map never says that a place
 * is free because it once was.
 */
class RoomMemory(private val file: File?) {
    private var rooms: List<SavedRoom> = runCatching {
        Json.decodeFromString<List<SavedRoom>>(file!!.readText()).onEach { it.placeView(); require(it.x.size == it.y.size) }
    }.getOrDefault(emptyList())
    private var start: PlaceView? = null
    private var recognised: SavedRoom? = null
    private var waiting = true

    /**
     * Give it every picture: the first one of a run tells the place. Returns what stood around it in
     * an earlier run, null when there is nothing new to say.
     */
    fun look(frame: CameraFrame, pose: LocalPose, hfovDeg: Float?): List<Pair<Float, Float>>? {
        if (!waiting || hfovDeg == null) return null
        // Seen from elsewhere the picture would not belong to the origin of the map.
        val atStart = hypot(pose.xM, pose.yM) < 0.03f && abs(pose.yawDeg) < 3f
        val view = if (atStart) PlaceView.of(frame, hfovDeg) ?: return null else null
        synchronized(this) { waiting = false }
        return view?.let { begin(it) }
    }

    @get:Synchronized
    val size: Int get() = rooms.size

    /** The rover starts here. Returns what is remembered around it (x, y in the new map), null = unknown place. */
    @Synchronized
    fun begin(view: PlaceView): List<Pair<Float, Float>>? {
        // A dark or blank picture could never be recognised again.
        start = view.takeIf { it.hasContrast }
        recognised = null
        val (room, match) = rooms.mapNotNull { r -> view.compare(r.placeView())?.let { r to it } }.maxByOrNull { it.second.similarity } ?: return null
        if (match.similarity < MIN_SIMILARITY) return null
        recognised = room
        // The rover may be turned a little against the last time.
        val a = Math.toRadians(-match.turnDeg.toDouble())
        return room.x.zip(room.y) { x, y -> Pair((x * cos(a) - y * sin(a)).toFloat(), (x * sin(a) + y * cos(a)).toFloat()) }
    }

    /** Keeps [obstacles] for the place this run started from, instead of what was known about it. */
    @Synchronized
    fun save(obstacles: List<Pair<Float, Float>>, nowMs: Long) {
        val view = start ?: return
        val near = obstacles.sortedBy { (x, y) -> x * x + y * y }.take(MAX_POINTS)
        val room = SavedRoom(
            nowMs, view.w, view.h, view.hfovDeg, view.px.joinToString("") { b -> "%02x".format(b) }, near.map { it.first }, near.map { it.second },
        )
        rooms = (rooms.filter { it !== recognised } + room).takeLast(MAX_ROOMS)
        recognised = room
        write()
    }

    /** A new run begins somewhere: until [begin] nothing is known about it. */
    @Synchronized
    fun leave() {
        waiting = true
        start = null
        recognised = null
    }

    @Synchronized
    fun forgetAll() {
        rooms = emptyList()
        recognised = null
        write()
    }

    private fun write() {
        val file = file ?: return
        runCatching {
            // Never leaves half a file behind when the phone dies.
            val part = File(file.path + ".part")
            part.writeText(Json.encodeToString(rooms))
            if (!part.renameTo(file)) { file.delete(); part.renameTo(file) }
        }
    }

    companion object {
        /**
         * In six simulated drives the same start gave 0.79 to 1.00, pictures from 5 cm and more beside it at
         * most 0.64 (1371 pairs). So the rover must be put back to within about 5 cm; rather that than a wrong room.
         */
        const val MIN_SIMILARITY = 0.72f
        const val MAX_ROOMS = 5
        const val MAX_POINTS = 400
    }
}
