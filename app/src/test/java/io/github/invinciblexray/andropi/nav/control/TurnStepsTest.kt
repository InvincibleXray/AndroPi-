package io.github.invinciblexray.andropi.nav.control

import io.github.invinciblexray.andropi.core.model.MotionCommand
import org.junit.Assert.assertEquals
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

class TurnStepsTest {
    private fun turnCmd(radS: Float, nowMs: Long) = MotionCommand(
        linearVelocityMps = 0f,
        angularVelocityRadS = radS,
        source = "TURN_TO_PATH",
        timestampNs = nowMs * 1_000_000L,
    )

    private class TodayRule {
        private var startMs: Long? = null
        private var fromDeg = 0f
        private var ticks = 1

        fun next(command: MotionCommand?, yawDeg: Float, nowMs: Long): MotionCommand? {
            if (command == null || command.linearVelocityMps != 0f || command.angularVelocityRadS == 0f) return command
            val sinceMs = startMs?.let { nowMs - it }
            val stepMs = TurnSteps.TURN_STEP_MS + (ticks - 1) * 100L
            if (sinceMs == null || sinceMs !in 0L until stepMs + TurnSteps.TURN_PAUSE_MS) {
                if (sinceMs != null && sinceMs in 0L until stepMs + TurnSteps.TURN_PAUSE_MS + 300L) {
                    val turned = abs(Math.IEEEremainder(yawDeg.toDouble() - fromDeg.toDouble(), 360.0))
                    if (turned < 9.0) ticks = minOf(ticks + 1, 3)
                    else if (turned > 25.0) ticks = maxOf(ticks - 1, 1)
                }
                startMs = nowMs
                fromDeg = yawDeg
                return command
            }
            return if (sinceMs < stepMs) command
            else MotionCommand.STOP.copy(source = "TURN_PAUSE", timestampNs = nowMs * 1_000_000L)
        }
    }

    private inner class SimRover(
        private val leftDegPerS: Double = 200.0,
        private val rightDegPerS: Double = 200.0,
        private val startDelayMs: Long = 60L,
        private val swingDeg: Double = 5.0,
        private val yawDelayMs: Long = 150L,
        private val picturePeriodMs: Long = 66L,
        private val hasPictures: Boolean = true,
        private val timeOffsetMs: Long = 0L,
    ) {
        var simMs = 0L
            private set
        var yawDeg = 0.0
            private set
        private var cmdDir = 0
        private var movingDir = 0
        private var cmdStartMs = 0L
        private var swingDir = 0
        private var swingLeftDeg = 0.0
        private val history = ArrayList<Double>().apply { add(0.0) }

        val nowMs: Long get() = timeOffsetMs + simMs
        val isStopped: Boolean get() = cmdDir == 0 && movingDir == 0 && swingLeftDeg <= 0.0

        fun applyCommand(cmd: MotionCommand?) {
            val dir = when {
                cmd == null || cmd.linearVelocityMps != 0f || cmd.angularVelocityRadS == 0f -> 0
                cmd.angularVelocityRadS > 0f -> 1
                else -> -1
            }
            if (dir == cmdDir) return
            if (cmdDir != 0 && movingDir == cmdDir) {
                swingLeftDeg = swingDeg
                swingDir = cmdDir
            }
            cmdDir = dir
            cmdStartMs = simMs
            if (dir == 0) {
                movingDir = 0
            } else if (startDelayMs == 0L) {
                movingDir = dir
                swingLeftDeg = 0.0
            }
        }

        fun advanceBy(dtMs: Long) {
            val targetMs = simMs + dtMs
            while (simMs < targetMs) {
                simMs++
                if (cmdDir != 0 && movingDir != cmdDir && simMs - cmdStartMs >= startDelayMs) {
                    movingDir = cmdDir
                    swingLeftDeg = 0.0
                }
                val dirToMove = when {
                    movingDir != 0 -> movingDir
                    swingLeftDeg > 0.0 -> swingDir
                    else -> 0
                }
                if (dirToMove != 0) {
                    val speed = if (dirToMove > 0) leftDegPerS else rightDegPerS
                    val stepDeg = speed / 1000.0
                    val delta = if (movingDir != 0) stepDeg else minOf(stepDeg, swingLeftDeg)
                    yawDeg += dirToMove * delta
                    if (movingDir == 0) swingLeftDeg = maxOf(0.0, swingLeftDeg - delta)
                }
                history.add(yawDeg)
            }
        }

        fun latestPose(): Pair<Long, Float> {
            if (!hasPictures) return timeOffsetMs to 0f
            val available = simMs - yawDelayMs
            if (available < 0L) return timeOffsetMs to wrapDeg(history[0]).toFloat()
            val poseSimMs = (available / picturePeriodMs) * picturePeriodMs
            return (timeOffsetMs + poseSimMs) to wrapDeg(history[poseSimMs.toInt()]).toFloat()
        }
    }

    private data class TurnOutcome(val elapsedMs: Long, val finalErrorDeg: Double)

    private fun runTurn(
        rover: SimRover,
        targetDeg: Double,
        ticksMs: IntArray,
        stepFn: (MotionCommand?, Double, Float, Long, Long) -> MotionCommand?,
    ): TurnOutcome {
        var tickIdx = 0
        while (rover.simMs < 15_000L) {
            val (poseMs, poseYaw) = rover.latestPose()
            val error = wrapDeg(targetDeg - poseYaw)
            val cmd = if (abs(error) <= 6.0) null else turnCmd(if (error > 0.0) 0.6f else -0.6f, rover.nowMs)
            val out = stepFn(cmd, abs(error), poseYaw, poseMs, rover.nowMs)
            rover.applyCommand(out)
            if (cmd == null) {
                assertTrue("Expected null passthrough on arrival", out == null)
                val seenMs = rover.simMs
                // It may still be turning when the picture shows it there: what counts is where it comes to rest.
                rover.advanceBy(500L)
                assertTrue("Rover should come to rest", rover.isStopped)
                return TurnOutcome(seenMs, abs(wrapDeg(targetDeg - rover.yawDeg)))
            }
            rover.advanceBy(ticksMs[tickIdx % ticksMs.size].toLong())
            tickIdx++
        }
        throw AssertionError("Turn to $targetDeg did not finish in time (yaw=${rover.yawDeg})")
    }

    private fun wrapDeg(deg: Double): Double = Math.IEEEremainder(deg, 360.0)

    @Test
    fun turnsFasterThanTodayAndWithinSixDegFor90And30And12() {
        val jitterTicks = intArrayOf(102, 112, 95, 118, 92, 108, 122, 98, 105, 115)
        val angles = doubleArrayOf(90.0, 30.0, 12.0)
        val learnedSteps = TurnSteps()
        val today = TodayRule()

        angles.forEachIndexed { idx, angle ->
            val offset = idx * 10_000L
            val newRover = SimRover(timeOffsetMs = offset)
            val oldRover = SimRover(timeOffsetMs = offset)
            val newResult = runTurn(newRover, angle, jitterTicks) { c, e, y, p, n -> learnedSteps.next(c, e, y, p, n) }
            val oldResult = runTurn(oldRover, angle, jitterTicks) { c, _, y, _, n -> today.next(c, y, n) }
            assertTrue("Turn $angle deg error ${newResult.finalErrorDeg} > 6", newResult.finalErrorDeg <= 6.0)
            assertTrue(
                "Turn $angle deg was not faster: new=${newResult.elapsedMs} old=${oldResult.elapsedMs}",
                // The smallest turn is one step for both.
                newResult.elapsedMs < oldResult.elapsedMs || angle == 12.0 && newResult.elapsedMs == oldResult.elapsedMs,
            )
        }
        assertTrue("Expected learned output for left side: ${learnedSteps.learned}", learnedSteps.learned.startsWith("left 1:"))
    }

    @Test
    fun weakMotorsRampToThreeTicksAndFinishWithinSixDeg() {
        val ts = TurnSteps()
        val rover = SimRover(leftDegPerS = 30.0, rightDegPerS = 30.0, swingDeg = 1.0)
        val result = runTurn(rover, 30.0, intArrayOf(100)) { c, e, y, p, n -> ts.next(c, e, y, p, n) }
        assertTrue("Weak motor error ${result.finalErrorDeg} > 6", result.finalErrorDeg <= 6.0)
        assertEquals("left 3:8", ts.learned)
    }

    @Test
    fun learnsLeftAndRightSeparately() {
        val ts = TurnSteps()
        val leftRover = SimRover(leftDegPerS = 200.0, rightDegPerS = 50.0, swingDeg = 2.0, timeOffsetMs = 0L)
        val rightRover = SimRover(leftDegPerS = 200.0, rightDegPerS = 50.0, swingDeg = 2.0, timeOffsetMs = 10_000L)
        val leftRes = runTurn(leftRover, 40.0, intArrayOf(100)) { c, e, y, p, n -> ts.next(c, e, y, p, n) }
        val rightRes = runTurn(rightRover, -40.0, intArrayOf(100)) { c, e, y, p, n -> ts.next(c, e, y, p, n) }
        assertTrue("Left error ${leftRes.finalErrorDeg} > 6", leftRes.finalErrorDeg <= 6.0)
        assertTrue("Right error ${rightRes.finalErrorDeg} > 6", rightRes.finalErrorDeg <= 6.0)
        assertEquals("left 1:10, right 2:9", ts.learned)
    }

    @Test
    fun clockJumpFallsBackWithoutLearningOrHanging() {
        val ts = TurnSteps()
        val cmd1 = turnCmd(0.6f, 1000L)
        assertSame(cmd1, ts.next(cmd1, 40.0, 0f, 1000L, 1000L))
        // Backward jump during an active step resets safely without learning bogus delta.
        val cmd2 = turnCmd(0.6f, 200L)
        assertSame(cmd2, ts.next(cmd2, 40.0, 50f, 200L, 200L))
        assertEquals("TURN_PAUSE", ts.next(turnCmd(0.6f, 300L), 40.0, 50f, 250L, 300L)!!.source)
        val cmd3 = turnCmd(0.6f, 700L)
        assertSame(cmd3, ts.next(cmd3, 40.0, 70f, 650L, 700L))
        // Forward clock jump during an active step also resets safely.
        val cmd4 = turnCmd(0.6f, 50_000L)
        assertSame(cmd4, ts.next(cmd4, 40.0, 80f, 50_000L, 50_000L))
        assertEquals("", ts.learned)
    }

    @Test
    fun nanYawNeverHangsOrPoisonsLearnedValues() {
        val ts = TurnSteps()
        val cmdStart = turnCmd(0.6f, 0L)
        assertSame(cmdStart, ts.next(cmdStart, Double.NaN, Float.NaN, 0L, 0L))
        for (t in listOf(100L, 200L, 300L, 400L)) {
            val out = ts.next(turnCmd(0.6f, t), 30.0, Float.NaN, t, t)!!
            assertEquals("TURN_PAUSE", out.source)
            assertEquals(0f, out.angularVelocityRadS, 0f)
        }
        val cmdNext = turnCmd(0.6f, 500L)
        assertSame(cmdNext, ts.next(cmdNext, 30.0, Float.NaN, 500L, 500L))
        assertEquals("", ts.learned)

        val tsMid = TurnSteps()
        tsMid.next(turnCmd(0.6f, 0L), 30.0, 0f, 0L, 0L)
        assertEquals("TURN_PAUSE", tsMid.next(turnCmd(0.6f, 100L), 30.0, Float.NaN, 100L, 100L)!!.source)
        tsMid.next(turnCmd(0.6f, 500L), 30.0, 15f, 500L, 500L)
        assertEquals("", tsMid.learned)
    }

    @Test
    fun frozenPoseMsUsesFullPauseAndNeverLearns() {
        val ts = TurnSteps()
        val cmd0 = turnCmd(0.6f, 0L)
        assertSame(cmd0, ts.next(cmd0, 40.0, 0f, 0L, 0L))
        for (t in listOf(100L, 200L, 300L, 400L)) {
            assertEquals("TURN_PAUSE", ts.next(turnCmd(0.6f, t), 40.0, 0f, 0L, t)!!.source)
        }
        val cmd500 = turnCmd(0.6f, 500L)
        assertSame(cmd500, ts.next(cmd500, 40.0, 0f, 0L, 500L))
        for (t in listOf(600L, 700L, 800L, 900L)) {
            assertEquals("TURN_PAUSE", ts.next(turnCmd(0.6f, t), 40.0, 0f, 0L, t)!!.source)
        }
        assertEquals("", ts.learned)
    }

    @Test
    fun sideChangeDriveOrNullEndsActiveStepAndDiscardsMeasurement() {
        val ts = TurnSteps()
        ts.next(turnCmd(0.6f, 0L), 40.0, 0f, 0L, 0L)
        assertEquals("TURN_PAUSE", ts.next(turnCmd(0.6f, 100L), 40.0, 5f, 100L, 100L)!!.source)
        val rightCmd = turnCmd(-0.6f, 200L)
        assertSame(rightCmd, ts.next(rightCmd, 40.0, 10f, 200L, 200L))
        assertEquals("TURN_PAUSE", ts.next(turnCmd(-0.6f, 300L), 40.0, 0f, 300L, 300L)!!.source)
        val drive = MotionCommand(linearVelocityMps = 0.2f, angularVelocityRadS = 0.3f, source = "AUTONOMOUS_NAV", timestampNs = 350_000_000L)
        assertSame(drive, ts.next(drive, 40.0, -5f, 350L, 350L))
        val afterDrive = turnCmd(0.6f, 400L)
        assertSame(afterDrive, ts.next(afterDrive, 40.0, -5f, 400L, 400L))
        assertEquals("TURN_PAUSE", ts.next(turnCmd(0.6f, 500L), 40.0, 5f, 500L, 500L)!!.source)
        assertSame(null, ts.next(null, 40.0, 5f, 550L, 550L))
        val afterNull = turnCmd(0.6f, 600L)
        assertSame(afterNull, ts.next(afterNull, 40.0, 5f, 600L, 600L))
        assertEquals("", ts.learned)
    }

    @Test
    fun pauseRespectsMinPauseAndNeedsTwoDistinctPictures() {
        val ts = TurnSteps()
        ts.next(turnCmd(0.6f, 0L), 20.0, 0f, 0L, 0L)
        assertEquals("TURN_PAUSE", ts.next(turnCmd(0.6f, 100L), 20.0, 12f, 100L, 100L)!!.source)
        assertEquals("TURN_PAUSE", ts.next(turnCmd(0.6f, 240L), 20.0, 12f, 240L, 240L)!!.source)
        assertEquals("TURN_PAUSE", ts.next(turnCmd(0.6f, 249L), 20.0, 12f, 249L, 249L)!!.source)
        val cmd250 = turnCmd(0.6f, 250L)
        assertSame(cmd250, ts.next(cmd250, 20.0, 12.4f, 250L, 250L))
        assertEquals("", ts.learned)

        val tsSamePose = TurnSteps()
        tsSamePose.next(turnCmd(0.6f, 0L), 20.0, 0f, 0L, 0L)
        assertEquals("TURN_PAUSE", tsSamePose.next(turnCmd(0.6f, 100L), 20.0, 0f, 100L, 100L)!!.source)
        assertEquals("TURN_PAUSE", tsSamePose.next(turnCmd(0.6f, 250L), 20.0, 12f, 250L, 250L)!!.source)
        assertEquals("TURN_PAUSE", tsSamePose.next(turnCmd(0.6f, 300L), 20.0, 12f, 250L, 300L)!!.source)
        val cmd350 = turnCmd(0.6f, 350L)
        assertSame(cmd350, tsSamePose.next(cmd350, 20.0, 12.3f, 300L, 350L))
    }

    private fun runMeasuredStep(ts: TurnSteps, fromDeg: Float, toDeg: Float, startMs: Long, radS: Float = 0.6f): Long {
        var t = startMs
        ts.next(turnCmd(radS, t), null, fromDeg, t, t)
        t += 100L
        while (ts.next(turnCmd(radS, t), null, fromDeg, t, t)!!.source == "TURN_TO_PATH") t += 100L
        val pauseEnd = t + 400L
        ts.next(turnCmd(radS, pauseEnd), null, toDeg, pauseEnd, pauseEnd)
        ts.next(null, null, toDeg, pauseEnd + 50L, pauseEnd + 50L)
        return pauseEnd + 100L
    }

    @Test
    fun ignoresWrongSignTinyOrHugeTurnsUsesSecondSampleWrapsAndForgets() {
        val ts = TurnSteps()
        var t = 0L
        t = runMeasuredStep(ts, 0f, -15f, t)
        t = runMeasuredStep(ts, 0f, 95f, t)
        assertEquals("", ts.learned)

        t = runMeasuredStep(ts, 0f, 15f, t)
        assertEquals("", ts.learned)
        t = runMeasuredStep(ts, 175f, -170f, t)
        assertEquals("left 1:15", ts.learned)
        ts.forget()
        assertEquals("", ts.learned)

        // Four 0.3 deg steps ramp fallbackTicks 1->2->3->3 so the last two hit bucket 3.
        t = runMeasuredStep(ts, 0f, 0.3f, t)
        t = runMeasuredStep(ts, 0.3f, 0.6f, t)
        t = runMeasuredStep(ts, 0.6f, 0.9f, t)
        runMeasuredStep(ts, 0.9f, 1.2f, t)
        assertEquals("", ts.learned)
    }

    @Test
    fun singleStepNeverExceedsThreePlusOneTicksUnderFastJitter() {
        val ts = TurnSteps()
        var t = 0L
        t = runMeasuredStep(ts, 0f, 4f, t)
        t = runMeasuredStep(ts, 4f, 8f, t)
        t = runMeasuredStep(ts, 8f, 12f, t)

        var cmdCount = 0
        val endMs = t + 400L
        while (t <= endMs) {
            val out = ts.next(turnCmd(0.6f, t), 90.0, 12f, t, t)!!
            if (out.source == "TURN_PAUSE") break
            cmdCount++
            t += 80L
        }
        assertEquals(4, cmdCount)
    }
}
