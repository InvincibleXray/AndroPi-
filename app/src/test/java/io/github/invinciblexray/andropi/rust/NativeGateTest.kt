package io.github.invinciblexray.andropi.rust

import io.github.invinciblexray.andropi.core.model.MotionCommand
import io.github.invinciblexray.andropi.core.model.RoverSize
import io.github.invinciblexray.andropi.core.model.SafetyLevel
import io.github.invinciblexray.andropi.core.model.SafetyState
import io.github.invinciblexray.andropi.localization.LocalPose
import io.github.invinciblexray.andropi.localization.TrackingQuality
import io.github.invinciblexray.andropi.mapping.LocalSpatialMap
import io.github.invinciblexray.andropi.mapping.MapCellState
import io.github.invinciblexray.andropi.nav.arbiter.ArbitratedCommand
import io.github.invinciblexray.andropi.nav.arbiter.CommandArbiter
import io.github.invinciblexray.andropi.nav.arbiter.CommandPriority
import io.github.invinciblexray.andropi.nav.model.NavigationWorldModel
import io.github.invinciblexray.andropi.nav.safety.NavigationSafetyGate
import io.github.invinciblexray.andropi.nav.safety.SafetyGateAction
import io.github.invinciblexray.andropi.nav.safety.SafetyGateVerdict
import io.github.invinciblexray.andropi.vision.GeometryTrustLevel
import io.github.invinciblexray.andropi.vision.NativeVision
import java.util.Random
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Before
import org.junit.Test

/**
 * Rust as the second opinion in the safety gate and the arbiter. The comparisons need the library for this PC
 * (ROBOBRAIN_LIBRARY, see rust/README.md) and are skipped without it; that a wrong answer never lets anything through is
 * checked with made-up answers and needs none.
 */
class NativeGateTest {
    private val now = 1_700_000_000_000L
    private val size = RoverSize(widthM = 0.16f, lengthM = 0.22f)

    @Before
    @After
    fun startAnew() = NativeGate.startAnew()

    private fun library() = assumeTrue("no library: ${NativeVision.problem}", NativeVision.problem == null)

    private fun world(vararg things: Pair<Float, Float>, x: Float = 0f, y: Float = 0f, yawDeg: Float = 0f) = NavigationWorldModel(
        LocalPose(xM = x, yM = y, yawDeg = yawDeg, trackingState = TrackingQuality.TRACKING),
        LocalSpatialMap().apply {
            for (gx in 10..58) for (gy in 10..50) updateCell(gx, gy, MapCellState.FREE, 0.9f, 1L)
            obstaclePoints = things.toList()
        },
        geometryTrust = GeometryTrustLevel.TRUSTED, roverSize = size, timestampMs = now,
    )

    private fun auto(v: Float, w: Float) = MotionCommand(linearVelocityMps = v, angularVelocityRadS = w, source = "AUTONOMOUS_NAV")

    private fun vet(c: MotionCommand, w: NavigationWorldModel = world(), s: SafetyState = SafetyState.NOMINAL, connected: Boolean = true) =
        NavigationSafetyGate().vetCommand(c, w, s, connected, now)

    private fun arbitrate(manual: MotionCommand? = null, auto: MotionCommand? = null, s: SafetyState = SafetyState.NOMINAL, estop: Boolean = false, connected: Boolean = true) =
        CommandArbiter().arbitrate(false, s, connected, TrackingQuality.TRACKING, estop, manual, auto, now)

    /** What the gate of Kotlin alone says; the same with and without the library. */
    private fun <T> kotlinAlone(work: () -> T): T {
        NativeGate.isOn = false
        try {
            return work()
        } finally {
            NativeGate.isOn = true
        }
    }

    private fun gateAnswer(action: Int, v: Float, w: Float, kind: Int = 6, why: Int = 0) =
        doubleArrayOf(kind.toDouble(), action.toDouble(), v.toDouble(), w.toDouble(), why.toDouble(), 0.0, 0.0, 1.0, now.toDouble())

    // ---- The same results ----

    @Test
    fun thousandsOfMadeUpPlaces_haveTheSameVerdictsAndChoices() {
        library()
        val r = NativeGateCheck.run(rounds = 1_000)
        println(r.text)
        println(r.hits)
        assertTrue(r.text, r.isSame)
        // Each outcome must really have come up, or the comparison says nothing about it.
        val expected = SafetyGateAction.values().map { "$it" } + CommandPriority.values().map { "$it" } + listOf(
            NavigationSafetyGate.TOO_CLOSE_BESIDE, NavigationSafetyGate.NO_ROOM_TO_TURN, NavigationSafetyGate.NOT_FREE_BEHIND, "turned long enough without seeing",
        )
        for (name in expected) assertTrue("$name: ${r.hits}", (r.hits[name] ?: 0) >= 20)
    }

    @Test
    fun theAppAsksRust_afterTheComparison_andBothAgree() {
        library()
        assertTrue(NativeGate.report, NativeGate.awaitComparison())
        assertTrue(NativeGate.isAvailable)
        val gate = NavigationSafetyGate()
        val random = Random(5)
        val map = NativeGateCheck.map(random)
        var at = now
        repeat(3_000) {
            at += random.nextInt(200)
            val world = NativeGateCheck.world(random, map, size, isBlind = it % 500 < 100, nowMs = at)
            gate.vetCommand(NativeGateCheck.command(random, it % 500 < 100), world, NativeGateCheck.safety(random, false), true, at)
        }
        assertNull(NativeGate.problem)
        assertEquals(0, NativeGate.differences)
    }

    @Test
    fun atTheVeryLimits_bothSayTheSame() {
        library()
        val gate = NavigationSafetyGate()
        val worlds = listOf(
            world(), world(Pair(0f, 0f)), world(Pair(0.074f, 0.126f)), world(Pair(0.05f, 0.135f)), world(Pair(0.08f, 0.11f)), world(Pair(-0.17f, 0f)),
            world(x = 2.95f, y = 2.95f, yawDeg = 180f), world(x = -3.05f, yawDeg = -180f), world(x = 50f), world(yawDeg = 1e6f),
            world().copy(timestampMs = now - 1_000), world().copy(timestampMs = now - 1_001), world().copy(timestampMs = now + 5_000),
        )
        val states = listOf(
            SafetyState.NOMINAL, SafetyState.NOMINAL.copy(forwardBlocked = true), SafetyState.NOMINAL.copy(forwardSpeedLimitMps = 0f),
            SafetyState(level = SafetyLevel.CAUTION, speedLimitMps = 0f, reasons = listOf("slow")), SafetyState(level = SafetyLevel.CAUTION, speedLimitMps = 0.05f),
        )
        for (w in worlds) for (s in states) for (v in listOf(0f, -0f, 0.05f, -0.05f, 0.049999997f, 0.12f, -0.12f, 1f, -1f)) for (turn in listOf(0f, -0f, 0.1f, 0.10000001f, -0.6f, 2f)) {
            val (verdict, isSame) = gate.compareWithRust(auto(v, turn), w, s, true, now)
            assertTrue("v $v, w $turn, ${w.pose}, $s: $verdict", isSame)
        }
    }

    // ---- A wrong or missing answer ----

    /** [sent] lets nothing move that [kotlin] alone would not. */
    private fun assertNotWeaker(kotlin: SafetyGateVerdict, sent: SafetyGateVerdict, what: String) {
        assertTrue("$what: $sent", sent.action >= kotlin.action)
        assertNotWeaker(kotlin.safeCommand, sent.safeCommand, what)
    }

    private fun assertNotWeaker(kotlin: MotionCommand, sent: MotionCommand, what: String) {
        assertTrue("$what: $sent", sent.emergencyStop || !kotlin.emergencyStop)
        // Another motion was looked at by nobody: it is the one of Kotlin or none.
        val isStill = sent.linearVelocityMps == 0f && sent.angularVelocityRadS == 0f
        val isSame = sent.linearVelocityMps == kotlin.linearVelocityMps && sent.angularVelocityRadS == kotlin.angularVelocityRadS
        assertTrue("$what: $sent instead of $kotlin", isStill || isSame)
    }

    @Test
    fun randomAnswers_neverGiveAWeakerVerdict() {
        val random = Random(1)
        val map = NativeGateCheck.map(random)
        var stops = 0
        repeat(5_000) {
            NativeGate.startAnew()
            val world = NativeGateCheck.world(random, map, size, isBlind = false, nowMs = now)
            val safety = NativeGateCheck.safety(random, false)
            val command = NativeGateCheck.command(random, false)
            val isConnected = random.nextInt(10) != 0
            val kotlin = kotlinAlone { vet(command, world, safety, isConnected) }
            NativeGate.fake = { q ->
                DoubleArray(q.answerSize) { i ->
                    when (i) {
                        0 -> random.nextInt(9) - 1.0
                        1 -> random.nextInt(6) - 1.0
                        2 -> random.oneOf(listOf(0f, command.linearVelocityMps, 1f, -1f)).toDouble()
                        3 -> random.oneOf(listOf(0f, command.angularVelocityRadS, 2f, -2f)).toDouble()
                        4 -> random.nextInt(64).toDouble()
                        else -> random.nextInt(5).toDouble()
                    }
                }
            }
            val sent = vet(command, world, safety, isConnected)
            assertNotWeaker(kotlin, sent, "case $it")
            if (sent.safeCommand.source == NativeGate.SOURCE) stops++
        }
        assertTrue("$stops", stops > 500)
    }

    @Test
    fun randomChoices_neverGiveAWeakerCommand() {
        val random = Random(2)
        var stops = 0
        repeat(5_000) {
            NativeGate.startAnew()
            val safety = NativeGateCheck.safety(random, false)
            val manual = if (random.nextBoolean()) NativeGateCheck.command(random, false) else null
            val auto = if (random.nextInt(4) != 0) NativeGateCheck.command(random, false) else null
            val isEstop = random.nextInt(10) == 0
            val kotlin = kotlinAlone { arbitrate(manual, auto, safety, isEstop) }
            NativeGate.fake = { doubleArrayOf(random.nextInt(11) - 1.0, random.oneOf(listOf(0f, 0.05f, 1f, -1f)).toDouble()) }
            val sent = arbitrate(manual, auto, safety, isEstop)
            assertNotWeaker(kotlin.command, sent.command, "case $it")
            if (sent.command.source == NativeGate.SOURCE) stops++
        }
        assertTrue("$stops", stops > 500)
    }

    @Test
    fun aLooserAnswer_changesNothing_andRustIsOutForTheRestOfTheRun() {
        var asked = 0
        // Kotlin finds no room to turn; Rust would let it.
        NativeGate.fake = { asked++; gateAnswer(action = 0, v = 0f, w = 0.6f) }
        val beside = world(Pair(0.074f, 0.126f))
        val v = vet(auto(0f, 0.6f), beside)
        assertEquals(SafetyGateAction.STOP, v.action)
        assertEquals(0f, v.safeCommand.angularVelocityRadS)
        assertEquals(listOf(NavigationSafetyGate.NO_ROOM_TO_TURN), v.reasons)
        assertEquals(1, NativeGate.differences)
        assertNotNull(NativeGate.problem)
        assertEquals(NativeGate.problem, NativeGate.report)
        assertFalse(NativeGate.isAvailable)
        vet(auto(0.1f, 0f))
        assertEquals("not asked again", 1, asked)
    }

    @Test
    fun aStricterAnswer_isFollowed() {
        NativeGate.fake = { gateAnswer(action = 2, v = 0f, w = 0f, why = 4) }
        val stopped = vet(auto(0.1f, 0f))
        assertEquals(SafetyGateAction.STOP, stopped.action)
        assertEquals(0f, stopped.safeCommand.linearVelocityMps)
        assertEquals(listOf(NativeGate.DISAGREE), stopped.reasons)
        assertFalse(stopped.safeCommand.emergencyStop)

        NativeGate.startAnew()
        NativeGate.fake = { gateAnswer(action = 3, v = 0f, w = 0f, kind = 0) }
        val estop = vet(auto(0.1f, 0f))
        assertEquals(SafetyGateAction.ESTOP, estop.action)
        assertTrue(estop.safeCommand.emergencyStop)

        // Slower, in a curve nobody else has looked at: it stands still.
        NativeGate.startAnew()
        NativeGate.fake = { gateAnswer(action = 1, v = 0.06f, w = 1f) }
        assertEquals(0f, vet(auto(0.12f, 1f)).safeCommand.angularVelocityRadS)

        NativeGate.startAnew()
        NativeGate.fake = { doubleArrayOf(0.0, 0.0) }
        val choice = arbitrate(auto = auto(0.1f, 0.5f))
        assertTrue(choice.command.emergencyStop)
        assertEquals(CommandPriority.PRIORITY_2_SAFETY_FAULT, choice.activePriority)
    }

    @Test
    fun noAnswerOrOneOfNoUse_leavesTheVerdictOfKotlin() {
        val useless = listOf<(NativeGate.Question) -> DoubleArray?>(
            { null }, { throw UnsatisfiedLinkError("gone") }, { DoubleArray(0) }, { DoubleArray(it.answerSize + 1) },
            { q -> DoubleArray(q.answerSize) { Double.NaN } }, { q -> DoubleArray(q.answerSize) { Double.POSITIVE_INFINITY } },
            { q -> DoubleArray(q.answerSize) { 99.0 } },
        )
        val beside = world(Pair(0.074f, 0.126f))
        for ((i, answer) in useless.withIndex()) for ((command, world) in listOf(auto(0.1f, 0f) to world(), auto(0f, 0.6f) to beside)) {
            NativeGate.startAnew()
            val kotlin = kotlinAlone { vet(command, world) }
            NativeGate.fake = answer
            assertEquals("answer $i", kotlin, vet(command, world))
            assertNotNull("answer $i", NativeGate.problem)

            NativeGate.startAnew()
            val alone: ArbitratedCommand = kotlinAlone { arbitrate(auto = command) }
            NativeGate.fake = answer
            assertEquals("answer $i", alone, arbitrate(auto = command))
            assertNotNull("answer $i", NativeGate.problem)
        }
    }

    @Test
    fun aSlowAnswer_letsNothingMove() {
        NativeGate.fake = { Thread.sleep(80); gateAnswer(action = 0, v = 0.1f, w = 0f) }
        val v = vet(auto(0.1f, 0f))
        assertEquals(SafetyGateAction.STOP, v.action)
        assertEquals(0f, v.safeCommand.linearVelocityMps)
        assertEquals(listOf(NativeGate.LATE), v.reasons)
        assertNull("one pause is no reason to leave Rust out", NativeGate.problem)
        repeat(NativeGate.MOST_LATE - 1) { assertEquals(0f, vet(auto(0.1f, 0f)).safeCommand.linearVelocityMps) }
        assertNotNull(NativeGate.problem)
        assertEquals("then without Rust", 0.1f, vet(auto(0.1f, 0f)).safeCommand.linearVelocityMps)

        NativeGate.startAnew()
        NativeGate.fake = { Thread.sleep(80); doubleArrayOf(7.0, 0.1f.toDouble()) }
        assertEquals(0f, arbitrate(auto = auto(0.1f, 0.5f)).command.angularVelocityRadS)
    }

    @Test
    fun emergencyStopsAndALostLink_doNotWaitForRust() {
        NativeGate.fake = { error("asked") }
        val estop = SafetyState(level = SafetyLevel.EMERGENCY_STOP, isEmergencyStop = true, reasons = listOf("tilt"))
        assertEquals(SafetyGateAction.ESTOP, vet(auto(0.1f, 0f), s = estop).action)
        assertEquals(SafetyGateAction.ESTOP, vet(MotionCommand.EMERGENCY_STOP).action)
        assertEquals("LINK_DISCONNECTED", vet(auto(0.1f, 0f), connected = false).safeCommand.source)
        assertTrue(arbitrate(auto = auto(0.1f, 0f), estop = true).command.emergencyStop)
        assertTrue(arbitrate(auto = auto(0.1f, 0f), s = estop).command.emergencyStop)
        assertEquals("COMM_FAILURE", arbitrate(auto = auto(0.1f, 0f), connected = false).command.source)
        assertNull("nobody asked", NativeGate.problem)
    }

    @Test
    fun aPlaceThatIsNoNumber_isNotAskedAbout() {
        var asked = 0
        NativeGate.fake = { asked++; null }
        val nowhere = world(x = Float.NaN)
        val kotlin = kotlinAlone { vet(auto(0.1f, 0f), nowhere) }
        assertEquals(kotlin, vet(auto(0.1f, 0f), nowhere))
        assertEquals(0, asked)
        assertNull(NativeGate.problem)
    }
}
