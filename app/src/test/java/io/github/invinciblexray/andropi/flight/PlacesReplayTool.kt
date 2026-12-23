package io.github.invinciblexray.andropi.flight

import io.github.invinciblexray.andropi.localization.GyroLearner
import io.github.invinciblexray.andropi.localization.KnownPlaces
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.Place
import io.github.invinciblexray.andropi.rust.NativePlaces
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.io.DataInputStream
import java.io.DataOutputStream
import java.io.File
import java.util.Locale
import kotlin.math.abs
import kotlin.math.hypot

/**
 * ANDROPI_PLACES_REPLAY=<recording from the simulator>: where the start of the drive is believed to be, with and without
 * knowing places again, against where it really is. The first time takes as long as the drive, later ones some seconds. ANDROPI_PLACES_GYRO="0.02,0.03": the gyro reads 2 % too much and
 * drifts 0.03 degrees a second. ANDROPI_PLACES_SAY=1: every place it compared.
 */
class PlacesReplayTool {
    private class Told(val say: Boolean) : KnownPlaces.Finder {
        var views = 0; var noView = 0; var asked = 0; var noAnswer = 0; var sure = 0; var spreads = 0; var believed = 0
        var viewMs = 0.0; var matchMs = 0.0; var spreadMs = 0.0
        override val isAvailable get() = NativePlaces.isAvailable
        /** Where the rover really was, and where each kept floor was really seen from. */
        var real = Place()
        private val seenFrom = java.util.IdentityHashMap<ByteArray, Pair<Place, Place>>()
        val offM = ArrayList<Double>()
        val offDeg = ArrayList<Double>()
        private inline fun <T> timed(add: (Double) -> Unit, what: () -> T): T { val t = System.nanoTime(); return what().also { add((System.nanoTime() - t) / 1e6) } }

        override fun view(picture: KnownPlaces.Picture, at: Place) = timed({ viewMs += it }) { NativePlaces.view(picture, at) }.also {
            if (it == null) noView++ else { views++; seenFrom[it] = Pair(at, real) }
            if (say) println("  VIEW %.2f %.2f %s free %s".format(Locale.US, at.x, at.y, it?.size, picture.freeToM.joinToString(" ") { f -> "%.1f".format(Locale.US, f) }))
        }

        override fun match(known: ByteArray, picture: KnownPlaces.Picture, at: Place, searchM: Double, searchDeg: Double) =
            timed({ matchMs += it }) { NativePlaces.match(known, picture, at, searchM, searchDeg) }.also { m ->
                asked++
                if (say && m != null) seenFrom[known]!!.let { (measured, then) ->
                    println("  TOLD %.3f %.3f %.3f %s".format(Locale.US, m.score, m.second, (measured + then.stepTo(real)).awayFrom(m.at), m.isSure))
                }
                if (m == null) noAnswer++ else if (m.isSure) {
                    sure++
                    val (measured, then) = seenFrom[known]!!
                    val really = measured + then.stepTo(real)
                    offM += really.awayFrom(m.at)
                    offDeg += abs(Math.toDegrees(Place.wrap(really.yaw - m.at.yaw)))
                }
                if (say) println("  MATCH at %.2f %.2f %.0f search %.2f m %.0f deg: %s".format(Locale.US, at.x, at.y, Math.toDegrees(at.yaw), searchM, searchDeg,
                    m?.let { "%.3f %.3f %.2f score %.2f second %.2f sure %s".format(Locale.US, it.at.x - at.x, it.at.y - at.y, Math.toDegrees(Place.wrap(it.at.yaw - at.yaw)), it.score, it.second, it.isSure) }))
            }

        override fun spread(places: List<Place>, steps: List<KnownPlaces.Step>) = timed({ spreadMs = maxOf(spreadMs, it) }) { NativePlaces.spread(places, steps) }.also {
            spreads++
            if (it?.second?.lastOrNull() == true) believed++
        }
    }

    /** What a drive gave, once and for all: the pictures with their positions, and the positions with the truth. */
    private class Kept(val file: File) {
        private var out: DataOutputStream? = null
        private var tickMs = 0L
        private var pictureMs = 0L

        fun write() { out = DataOutputStream(file.outputStream().buffered(1 shl 20)) }
        fun close() { out?.close() }

        fun tick(ms: Long, measured: Place, real: Place) = out!!.run {
            tickMs = ms
            writeByte(1); writeLong(ms)
            for (p in listOf(measured, real)) { writeDouble(p.x); writeDouble(p.y); writeDouble(p.yaw) }
        }

        fun picture(measured: Place, make: () -> KnownPlaces.Picture?) {
            if (tickMs - pictureMs < EVERY_MS) return
            val p = make() ?: return
            pictureMs = tickMs
            out!!.run {
                writeByte(2)
                for (v in doubleArrayOf(measured.x, measured.y, measured.yaw, p.fx, p.fy, p.heightM, p.pitchDeg, p.aheadM)) writeDouble(v)
                writeInt(p.width); writeInt(p.height)
                p.freeToM.forEach { writeFloat(it) }
                write(p.luma)
            }
        }

        fun read(onTick: (Long, Place, Place) -> Unit, onPicture: (Place, KnownPlaces.Picture) -> Unit) = DataInputStream(file.inputStream().buffered(1 shl 20)).use { s ->
            fun place() = Place(s.readDouble(), s.readDouble(), s.readDouble())
            while (true) {
                when (s.read()) {
                    1 -> onTick(s.readLong(), place(), place())
                    2 -> {
                        val at = place()
                        val n = DoubleArray(5) { s.readDouble() }
                        val w = s.readInt(); val h = s.readInt()
                        val free = FloatArray(16) { s.readFloat() }
                        onPicture(at, KnownPlaces.Picture(ByteArray(w * h).also { s.readFully(it) }, w, h, n[0], n[1], n[2], n[3], n[4], free))
                    }
                    else -> return@use
                }
            }
        }
    }

    private val file = System.getenv("ANDROPI_PLACES_REPLAY")?.let { File(it) }

    /** Runs the whole vision over the recording, and keeps what knowing places needs of it. */
    private fun keep(into: File) {
        val kept = Kept(into).apply { write() }
        val replay = FlightReplay()
        replay.places = object : KnownPlaces(NativePlaces, { it.run() }) {
            override fun look(pose: LocalPose, nowMs: Long, picture: () -> Picture?) = kept.picture(Place.of(pose), picture)
        }
        replay.onTick = { t, localizer, _ -> kept.tick(t.ms, Place.of(localizer.localPoseFlow.value), Place(t.x.toDouble(), t.y.toDouble(), Math.toRadians(t.yawDeg.toDouble()))) }
        file!!.inputStream().buffered().use { replay.run(it) }
        kept.close()
    }

    @Test
    fun replay() {
        assumeTrue("set ANDROPI_PLACES_REPLAY to replay a drive", file != null)
        val kept = File(file!!.path + ".places")
        if (!kept.exists()) File(kept.path + ".part").let { keep(it); it.renameTo(kept) }
        for (gyro in (System.getenv("ANDROPI_PLACES_GYRO") ?: "0,0").split(" ")) {
            val (scale, degPerS) = gyro.split(",").map { it.toDouble() }
            val learner = GyroLearner()
            // "0.006,0.028": what was learned on another drive.
            System.getenv("ANDROPI_PLACES_LEARNED")?.split(",")?.map { it.toDouble() }?.let { learner.use(GyroLearner.Correction(it[0], it[1])) }
            drive(Kept(kept), scale, degPerS, learner)
            // The same rover on its next drive, with what it has learned on this one.
            learner.learned()?.let { learner.use(it) }
            println("LEARNED gyro %.4f,%.4f of %s,%s".format(Locale.US, learner.inUse.scale, learner.inUse.degPerS, scale, degPerS))
            drive(Kept(kept), scale, degPerS, learner)
        }
    }

    private fun drive(kept: Kept, scale: Double, degPerS: Double, learner: GyroLearner) {
        val finder = Told(System.getenv("ANDROPI_PLACES_SAY") == "1")
        val places = KnownPlaces(finder) { it.run() }
        places.gyroLearner = learner
        learner.turn(null, 0, 0)
        // The way as this gyro would have measured it: the same steps, each turned a little too far.
        var was: Place? = null
        var drifted = Place()
        var nowMs = 0L
        var wasMs = 0L
        fun drifted(measured: Place): Place {
            val step = (was ?: measured).stepTo(measured)
            val seconds = if (was == null) 0.0 else (nowMs - wasMs) / 1000.0
            drifted = if (was == null) measured else drifted + step.copy(yaw = learner.turn(step.yaw * (1 + scale) + Math.toRadians(degPerS) * seconds, wasMs * 1_000_000, nowMs * 1_000_000)!!)
            was = measured
            wasMs = nowMs
            return drifted
        }
        var first: Place? = null
        var saidMs = 0L
        var drivenM = 0.0
        var before: Place? = null
        val without = ArrayList<Double>()
        val with = ArrayList<Double>()
        kept.read({ ms, pose, real ->
            nowMs = ms
            val start = first ?: real.also { first = it }
            // The truth is of now, the position of the picture before: only while it does not turn can the two be compared.
            val isTurning = before?.let { abs(Place.wrap(real.yaw - it.yaw)) > STILL_RAD } ?: false
            before?.let { drivenM += it.awayFrom(real) }
            before = real
            finder.real = real
            val measured = drifted(pose)
            // The start as the rover really sees it from here, in the frame of the measured position.
            val really = measured + real.stepTo(start)
            val known = places.where(0f, 0f, 0)
            if (finder.say && hypot(really.x, really.y) > 0.3) println("  FAR %d ms %.2f m turning %s yaw %.1f real %.1f at %.2f %.2f".format(Locale.US, ms, hypot(really.x, really.y), isTurning, Math.toDegrees(measured.yaw), Math.toDegrees(start.stepTo(real).yaw), measured.x, measured.y))
            if (isTurning) return@read
            without += hypot(really.x, really.y)
            with += hypot(really.x - known.first, really.y - known.second)
            if (ms - saidMs >= 20_000) {
                saidMs = ms
                println("AT %.1f m: start off by %.3f m, with known places %.3f m (known %d of %d places, yaw off %.1f)".format(Locale.US,
                    drivenM, without.last(), with.last(), places.timesKnown, places.placesKept, Math.toDegrees(Place.wrap(measured.yaw - start.stepTo(real).yaw))))
            }
        }, { pose, picture ->
            val p = drifted(pose)
            places.look(LocalPose(xM = p.x.toFloat(), yM = p.y.toFloat(), yawDeg = Math.toDegrees(p.yaw).toFloat()), nowMs) { picture }
        })
        println("PLACES %s gyro %s,%s: %.1f m, start off at the end %.3f -> %.3f m, middle %.3f -> %.3f, worst %.3f -> %.3f".format(Locale.US, file!!.name, scale, degPerS, drivenM,
            without.last(), with.last(), without.sorted()[without.size / 2], with.sorted()[with.size / 2], without.max(), with.max()))
        with(finder) {
            println("  views %d (none %d), asked %d (no answer %d, sure %d), solved %d (believed %d); ms: view %.1f match %.1f longest solve %.1f".format(Locale.US,
                views, noView, asked, noAnswer, sure, spreads, believed, viewMs / maxOf(1, views + noView), matchMs / maxOf(1, asked), spreadMs))
            if (sure > 0) println("  sure ones off: middle %.3f m %.2f deg, one in 20 over %.3f m %.2f deg, worst %.3f m %.2f deg; wrong by over 10 cm: %d".format(Locale.US,
                offM.sorted()[sure / 2], offDeg.sorted()[sure / 2], offM.sorted()[sure * 19 / 20], offDeg.sorted()[sure * 19 / 20], offM.max(), offDeg.max(), offM.count { it > 0.10 }))
        }
    }

    private companion object {
        const val EVERY_MS = 200L
        val STILL_RAD = Math.toRadians(0.2)
    }
}
