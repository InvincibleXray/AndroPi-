package io.github.invinciblexray.andropi.localization

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.concurrent.Executor
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.hypot

/** A rover whose measured position drifts, and a floor that is always recognised for what it is (or, on purpose, wrongly). */
class KnownPlacesTest {
    private class World {
        var truth = Place()
        /** What the position is off: it turns a little too far on every metre. */
        var measured = Place()
        var isWrong: (Int) -> Boolean = { false }
        var offBy = Place(0.4, 0.1, 0.0)
        var looks = 0
        var nowMs = 1_000L
        val shown = ArrayList<Place>()

        val finder = object : KnownPlaces.Finder {
            override val isAvailable = true
            override fun view(picture: KnownPlaces.Picture, at: Place): ByteArray {
                shown.add(truth)
                measuredAt.add(at)
                return byteArrayOf((shown.size - 1).toByte())
            }

            override fun match(known: ByteArray, picture: KnownPlaces.Picture, at: Place, searchM: Double, searchDeg: Double): KnownPlaces.Match {
                val i = known[0].toInt() and 255
                var step = shown[i].stepTo(truth)
                if (isWrong(looks++)) step = Place(step.x + offBy.x, step.y + offBy.y, step.yaw + offBy.yaw)
                val real = measuredAt[i] + step
                val isFound = real.awayFrom(at) <= searchM && abs(Place.wrap(real.yaw - at.yaw)) <= Math.toRadians(searchDeg)
                return KnownPlaces.Match(real, 0.9, 0.2, isFound)
            }

            /** All of the error goes evenly over the nodes: enough for one loop. */
            override fun spread(places: List<Place>, steps: List<KnownPlaces.Step>): Pair<List<Place>, List<Boolean>> {
                val loop = steps.last()
                val end = places[loop.from] + loop.by
                val now = places[loop.to]
                val n = (loop.to - loop.from).coerceAtLeast(1)
                val out = places.mapIndexed { i, p ->
                    val part = ((i - loop.from).toDouble() / n).coerceIn(0.0, 1.0)
                    if (i == loop.to) end else Place(p.x + (end.x - now.x) * part, p.y + (end.y - now.y) * part, p.yaw + Place.wrap(end.yaw - now.yaw) * part)
                }
                return Pair(out, steps.map { it.isLoop })
            }
        }
        private val measuredAt = ArrayList<Place>()
        val places = KnownPlaces(finder, Executor { it.run() })

        private fun look() {
            nowMs += 300
            places.look(pose(), nowMs) { KnownPlaces.Picture(ByteArray(1), 1, 1, 1.0, 1.0, 0.2, 0.0, 0.0, FloatArray(16)) }
        }

        fun pose() = LocalPose(xM = measured.x.toFloat(), yM = measured.y.toFloat(), yawDeg = Math.toDegrees(measured.yaw).toFloat())

        fun drive(m: Double) = repeat((m / 0.1).toInt()) {
            truth += Place(0.1)
            measured += Place(0.101, 0.0, 0.0003)
            look()
        }

        fun turn(rad: Double) = repeat(9) {
            truth += Place(yaw = rad / 9)
            measured += Place(yaw = rad / 9 * 1.004)
            look()
        }

        fun round() = repeat(4) { drive(3.0); turn(PI / 2) }

        /** How far off the start is believed to lie from the rover. */
        fun startOff(): Double {
            val (x, y) = places.where(0f, 0f, 0)
            val believed = measured.stepTo(Place(x.toDouble(), y.toDouble()))
            val real = truth.stepTo(Place())
            return hypot(believed.x - real.x, believed.y - real.y)
        }
    }

    @Test
    fun onceRound_theStartIsWhereItWas() {
        val w = World()
        w.round()
        val drifted = hypot(w.measured.x - w.truth.x, w.measured.y - w.truth.y)
        w.drive(1.5)
        assertTrue("the test needs a drift, it is $drifted m", drifted > 0.08)
        assertTrue("known again", w.places.timesKnown >= 1)
        assertTrue("the start is off by ${w.startOff()} m", w.startOff() < 0.03)
    }

    @Test
    fun beforeAnythingIsKnownAgain_nothingChanges() {
        val w = World()
        w.drive(2.5)
        assertEquals(0, w.places.timesKnown)
        val (x, y) = w.places.where(1f, 2f, 0)
        assertEquals(1f, x, 1e-4f)
        assertEquals(2f, y, 1e-4f)
    }

    @Test
    fun oneWrongAnswerAmongRightOnes_isNotBelieved() {
        val w = World()
        w.isWrong = { it % 2 == 0 }
        w.offBy = Place(0.10, 0.05)
        w.round()
        w.drive(1.5)
        assertTrue("the start is off by ${w.startOff()} m", w.startOff() < 0.16)
    }

    @Test
    fun anErrorTooLargeForTheWayDriven_isNotBelieved() {
        val w = World()
        w.isWrong = { true }
        w.offBy = Place(0.0, 0.35, 0.0)
        w.round()
        val before = w.startOff()
        w.drive(1.5)
        assertTrue("known ${w.places.timesKnown}, off by $before then ${w.startOff()} m", w.startOff() < before + 0.05)
    }

    @Test
    fun aGoalSetLater_movesOnlyByWhatWasWrongSinceThen() {
        val w = World()
        w.round()
        val mark = w.places.mark()
        val goal = w.measured + Place(1.0)
        w.drive(1.2)
        val (x, y) = w.places.where(goal.x.toFloat(), goal.y.toFloat(), mark)
        assertTrue("moved by ${hypot(x - goal.x, y - goal.y)} m", hypot(x - goal.x, y - goal.y) < 0.03)
    }

    @Test
    fun aNewStart_forgetsAll() {
        val w = World()
        w.round()
        w.drive(1.5)
        w.places.clear()
        assertEquals(0, w.places.placesKept)
        assertEquals(Pair(1f, 1f), w.places.where(1f, 1f, 0))
    }

    @Test
    fun placeAndStep_undoEachOther() {
        val a = Place(1.0, -2.0, 2.5)
        val b = Place(-0.5, 0.7, -2.9)
        val c = a + a.stepTo(b)
        assertEquals(b.x, c.x, 1e-9)
        assertEquals(b.y, c.y, 1e-9)
        assertEquals(0.0, Place.wrap(b.yaw - c.yaw), 1e-9)
    }
}
