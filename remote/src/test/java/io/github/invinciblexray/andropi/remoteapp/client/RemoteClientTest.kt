package io.github.invinciblexray.andropi.remoteapp.client

import io.github.invinciblexray.andropi.link.ControlMode
import io.github.invinciblexray.andropi.link.Pairing
import io.github.invinciblexray.andropi.link.RemoteMessage
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.FilterOutputStream
import java.io.OutputStream
import java.net.Socket
import java.util.concurrent.CopyOnWriteArrayList
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicLong

class RemoteClientTest {
    private val loopback = "127.0.0.1"

    private fun newKeys() = Pairing.generateCode().let { code ->
        val roverKey = Pairing.deriveKey(code)
        val clientKey = Pairing.deriveKey(code)
        code.clear()
        roverKey to clientKey
    }

    private fun waitUntil(description: String, timeoutMs: Long = 3_000L, condition: () -> Boolean) {
        val deadline = System.nanoTime() / 1_000_000L + timeoutMs
        while (System.nanoTime() / 1_000_000L < deadline) {
            if (condition()) return
            Thread.sleep(10L)
        }
        assertTrue("Timed out waiting for: $description", condition())
    }

    private fun sampleJpeg(tag: Byte = 1): ByteArray =
        byteArrayOf(0xFF.toByte(), 0xD8.toByte(), tag, 0x10, 0x20, 0xFF.toByte(), 0xD9.toByte())

    @Test
    fun estopReachesRoverWhileVideoHangs() {
        val (roverKey, clientKey) = newKeys()
        try {
            FakeRover(roverKey).use { rover ->
                rover.setHangVideo(true)
                RemoteClient(remoteId = "phone-test", backoffInitialMs = 100L, backoffMaxMs = 200L).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = true)
                    waitUntil("control and video connected") {
                        val s = client.snapshot()
                        s.linkPhase == LinkPhase.CONNECTED && s.videoPhase == LinkPhase.CONNECTED
                    }

                    val startMs = System.nanoTime() / 1_000_000L
                    assertTrue(client.sendEmergencyStop())

                    waitUntil("rover got EmergencyStop and client confirmed stopped", timeoutMs = 1_500L) {
                        val gotStop = rover.recordedMessages().any { it.message is RemoteMessage.EmergencyStop }
                        val s = client.snapshot()
                        gotStop &&
                            s.estopDelivery == EstopDelivery.CONFIRMED_STOPPED &&
                            s.latestStatus?.status?.isStopped == true
                    }
                    val elapsedMs = System.nanoTime() / 1_000_000L - startMs
                    assertTrue("E-STOP took too long: ${elapsedMs}ms", elapsedMs < 1_000L)
                }
            }
        } finally {
            roverKey.clear()
        }
    }

    @Test
    fun estopWithoutLinkReportsNotSentNoLink() {
        RemoteClient(remoteId = "phone-test").use { client ->
            val sent = client.sendEmergencyStop()
            val snap = client.snapshot()
            assertFalse(sent)
            assertEquals(EstopDelivery.NOT_SENT_NO_LINK, snap.estopDelivery)
            assertEquals("NOT SENT: no link", snap.estopMessage)
            assertNotEquals(EstopDelivery.CONFIRMED_STOPPED, snap.estopDelivery)
        }
    }

    @Test
    fun estopRepeatsUntilFreshStatusSaysStopped() {
        val (roverKey, clientKey) = newKeys()
        try {
            FakeRover(roverKey, autoConfirmStop = false).use { rover ->
                RemoteClient(
                    remoteId = "phone-test",
                    estopRepeatMs = 80L,
                    backoffInitialMs = 100L,
                    backoffMaxMs = 200L,
                ).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = false)
                    waitUntil("fresh non-stopped status") {
                        val s = client.snapshot()
                        s.linkPhase == LinkPhase.CONNECTED && s.latestStatus?.status?.isStopped == false
                    }

                    assertTrue(client.sendEmergencyStop())
                    val immediate = client.snapshot()
                    assertEquals(EstopDelivery.ASKED, immediate.estopDelivery)
                    assertTrue(immediate.estopPending)

                    waitUntil("at least 3 repeated EmergencyStop messages", timeoutMs = 2_000L) {
                        rover.recordedMessages().count { it.message is RemoteMessage.EmergencyStop } >= 3
                    }
                    assertEquals(EstopDelivery.ASKED, client.snapshot().estopDelivery)
                    assertTrue(client.snapshot().estopPending)

                    rover.pushCurrentStatus(text = "Stopped now")
                    waitUntil("client confirms stopped") {
                        val s = client.snapshot()
                        s.estopDelivery == EstopDelivery.CONFIRMED_STOPPED && !s.estopPending
                    }

                    Thread.sleep(60L)
                    val settledCount = rover.recordedMessages().count { it.message is RemoteMessage.EmergencyStop }
                    Thread.sleep(280L)
                    val afterCount = rover.recordedMessages().count { it.message is RemoteMessage.EmergencyStop }
                    assertEquals("EmergencyStop should stop repeating after fresh stopped status", settledCount, afterCount)
                }
            }
        } finally {
            roverKey.clear()
        }
    }

    @Test
    fun reconnectWithHeldFingerNeverDrivesAndRequiresLift() {
        val (roverKey, clientKey) = newKeys()
        try {
            FakeRover(roverKey).use { rover ->
                RemoteClient(
                    remoteId = "phone-test",
                    driveIntervalMs = 80L,
                    backoffInitialMs = 100L,
                    backoffMaxMs = 200L,
                ).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = false)
                    waitUntil("ready to drive") {
                        val s = client.snapshot()
                        s.linkPhase == LinkPhase.CONNECTED && s.latestStatus != null && s.canDrive
                    }

                    assertTrue(client.beginDrive(0.6, 0.0))
                    waitUntil("rover received non-zero Drive") {
                        rover.recordedMessages().any {
                            val m = it.message
                            m is RemoteMessage.Drive && (m.linear != 0.0 || m.angular != 0.0)
                        }
                    }

                    val connIdBeforeDrop = rover.controlConnectionCount()
                    rover.dropControlNow()

                    waitUntil("client reconnected", timeoutMs = 3_000L) {
                        rover.controlConnectionCount() > connIdBeforeDrop &&
                            client.snapshot().linkPhase == LinkPhase.CONNECTED &&
                            client.snapshot().latestStatus != null
                    }
                    Thread.sleep(300L)

                    val nonZeroAfterReconnect = rover.recordedMessages().filter {
                        val m = it.message
                        it.connId > connIdBeforeDrop &&
                            m is RemoteMessage.Drive &&
                            (m.linear != 0.0 || m.angular != 0.0)
                    }
                    assertTrue("Must not drive after reconnect while finger stayed down", nonZeroAfterReconnect.isEmpty())
                    assertTrue(client.snapshot().mustLiftBeforeDrive)
                    assertFalse(client.snapshot().driveHeld)
                    assertFalse(client.beginDrive(0.6, 0.0))

                    client.releaseDrive(HoldReleaseReason.FINGER_UP, fingerLifted = true)
                    assertFalse(client.snapshot().mustLiftBeforeDrive)

                    val afterLiftIndex = rover.recordedMessages().size
                    assertTrue(client.beginDrive(0.6, 0.0))
                    waitUntil("rover received non-zero Drive after fresh press") {
                        rover.recordedMessages().drop(afterLiftIndex).any {
                            val m = it.message
                            m is RemoteMessage.Drive && m.linear == 0.6 && m.angular == 0.0
                        }
                    }
                }
            }
        } finally {
            roverKey.clear()
        }
    }

    @Test
    fun newConnectionNeverDrivesOrClearsByItself() {
        val (roverKey, clientKey) = newKeys()
        try {
            FakeRover(roverKey).use { rover ->
                val stopId = rover.stopOnRover(push = false)
                RemoteClient(remoteId = "phone-test", backoffInitialMs = 100L, backoffMaxMs = 200L).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = false)
                    waitUntil("connected and saw stopped status") {
                        val s = client.snapshot()
                        s.linkPhase == LinkPhase.CONNECTED &&
                            s.latestStatus?.status?.isStopped == true &&
                            s.latestStatus?.status?.stopId == stopId
                    }
                    Thread.sleep(400L)
                    val forbidden = rover.recordedMessages().filter {
                        it.message is RemoteMessage.Drive ||
                            it.message is RemoteMessage.ClearEmergencyStop ||
                            it.message is RemoteMessage.SetMode ||
                            it.message is RemoteMessage.EmergencyStop
                    }
                    assertTrue("New connection sent forbidden messages: $forbidden", forbidden.isEmpty())
                    assertTrue(rover.currentStatus().isStopped)
                    assertEquals(stopId, rover.currentStatus().stopId)
                }
            }
        } finally {
            roverKey.clear()
        }
    }

    @Test
    fun staleStatusBlocksDriveAndSendsZero() {
        val fakeClock = AtomicLong(10_000L)
        val (roverKey, clientKey) = newKeys()
        try {
            FakeRover(roverKey).use { rover ->
                RemoteClient(
                    remoteId = "phone-test",
                    clockMs = { fakeClock.get() },
                    driveIntervalMs = 80L,
                    backoffInitialMs = 100L,
                    backoffMaxMs = 200L,
                ).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = false)
                    waitUntil("fresh status at 10000") {
                        client.snapshot().canDriveNow(fakeClock.get())
                    }

                    assertTrue(client.beginDrive(0.5, 0.0))
                    waitUntil("non-zero drive arrived") {
                        rover.recordedMessages().any {
                            val m = it.message
                            m is RemoteMessage.Drive && m.linear == 0.5
                        }
                    }
                    val beforeStaleIdx = rover.recordedMessages().size

                    fakeClock.set(11_200L)
                    client.refreshTimers()

                    val snap = client.snapshot()
                    assertFalse(snap.isStatusFresh(11_200L))
                    assertFalse(snap.canDriveNow(11_200L))
                    assertEquals("No fresh status", snap.driveBlockReason(11_200L))
                    assertFalse(snap.driveHeld)
                    assertEquals(HoldReleaseReason.STATUS_STALE, snap.lastReleaseReason)

                    waitUntil("zero Drive sent when status went stale") {
                        rover.recordedMessages().drop(beforeStaleIdx).any {
                            val m = it.message
                            m is RemoteMessage.Drive && m.linear == 0.0 && m.angular == 0.0
                        }
                    }
                    assertFalse(client.beginDrive(0.5, 0.0))
                }
            }
        } finally {
            roverKey.clear()
        }
    }

    @Test
    fun noDriveInAutonomousWhenStoppedOrWatcher() {
        val (roverKey, clientKey) = newKeys()
        try {
            FakeRover(roverKey).use { rover ->
                rover.setModeOnRover(ControlMode.AUTONOMOUS, push = false)
                RemoteClient(remoteId = "phone-test", backoffInitialMs = 100L, backoffMaxMs = 200L).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = false)
                    waitUntil("autonomous status received") {
                        client.snapshot().latestStatus?.status?.mode == ControlMode.AUTONOMOUS
                    }
                    val autoSnap = client.snapshot()
                    val now1 = System.nanoTime() / 1_000_000L
                    assertFalse(autoSnap.canDriveNow(now1))
                    assertEquals("Autonomous mode", autoSnap.driveBlockReason(now1))
                    assertFalse(client.beginDrive(0.5, 0.0))

                    rover.setModeOnRover(ControlMode.MANUAL, push = true)
                    rover.stopOnRover(push = true)
                    waitUntil("stopped status received") {
                        client.snapshot().latestStatus?.status?.isStopped == true
                    }
                    client.releaseDrive(HoldReleaseReason.FINGER_UP, fingerLifted = true)
                    val stoppedSnap = client.snapshot()
                    val now2 = System.nanoTime() / 1_000_000L
                    assertFalse(stoppedSnap.canDriveNow(now2))
                    assertEquals("Stopped", stoppedSnap.driveBlockReason(now2))
                    assertFalse(client.beginDrive(0.5, 0.0))

                    val nonZero = rover.recordedMessages().filter {
                        val m = it.message
                        m is RemoteMessage.Drive && (m.linear != 0.0 || m.angular != 0.0)
                    }
                    assertTrue("Must not send non-zero Drive in Autonomous or Stopped", nonZero.isEmpty())
                }
            }
        } finally {
            roverKey.clear()
        }

        val (watcherRoverKey, watcherClientKey) = newKeys()
        try {
            FakeRover(watcherRoverKey, canDrive = false).use { watcherRover ->
                RemoteClient(remoteId = "watcher-test", backoffInitialMs = 100L, backoffMaxMs = 200L).use { watcher ->
                    watcher.connect(loopback, watcherClientKey, watcherRover.controlPort, watcherRover.videoPort, wantVideo = false)
                    waitUntil("watcher connected with status") {
                        val s = watcher.snapshot()
                        s.linkPhase == LinkPhase.CONNECTED && s.latestStatus != null
                    }
                    val snap = watcher.snapshot()
                    val now = System.nanoTime() / 1_000_000L
                    assertFalse(snap.canDrive)
                    assertFalse(snap.canDriveNow(now))
                    assertEquals("View only", snap.driveBlockReason(now))
                    assertFalse(watcher.beginDrive(0.5, 0.0))

                    Thread.sleep(150L)
                    val nonZero = watcherRover.recordedMessages().filter {
                        val m = it.message
                        m is RemoteMessage.Drive && (m.linear != 0.0 || m.angular != 0.0)
                    }
                    assertTrue("Watcher must never send non-zero Drive", nonZero.isEmpty())
                }
            }
        } finally {
            watcherRoverKey.clear()
        }
    }

    @Test
    fun zeroSentOnEveryReleaseReason() {
        val (roverKey, clientKey) = newKeys()
        try {
            FakeRover(roverKey).use { rover ->
                RemoteClient(
                    remoteId = "phone-test",
                    driveIntervalMs = 80L,
                    backoffInitialMs = 100L,
                    backoffMaxMs = 200L,
                ).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = false)
                    waitUntil("connected and fresh status") {
                        client.snapshot().canDriveNow(System.nanoTime() / 1_000_000L)
                    }

                    for (reason in HoldReleaseReason.entries) {
                        client.releaseDrive(HoldReleaseReason.FINGER_UP, fingerLifted = true)
                        waitUntil("ready for $reason") {
                            client.snapshot().canDriveNow(System.nanoTime() / 1_000_000L)
                        }
                        val holdStartIdx = rover.recordedMessages().size
                        assertTrue("beginDrive failed for $reason", client.beginDrive(0.5, 0.1))
                        waitUntil("non-zero drive sent for $reason") {
                            rover.recordedMessages().drop(holdStartIdx).any {
                                val m = it.message
                                m is RemoteMessage.Drive && m.linear == 0.5 && m.angular == 0.1
                            }
                        }

                        val releaseIdx = rover.recordedMessages().size
                        client.releaseDrive(reason, fingerLifted = (reason == HoldReleaseReason.FINGER_UP))
                        waitUntil("Drive(0,0) sent for $reason") {
                            rover.recordedMessages().drop(releaseIdx).any {
                                val m = it.message
                                m is RemoteMessage.Drive && m.linear == 0.0 && m.angular == 0.0
                            }
                        }
                        assertEquals(reason, client.snapshot().lastReleaseReason)
                        assertFalse(client.snapshot().driveHeld)
                    }
                }
            }
        } finally {
            roverKey.clear()
        }
    }

    @Test
    fun invalidVideoFramesAreDroppedAndValidFrameUsesRemoteClock() {
        val fakeClock = AtomicLong(50_000L)
        val (roverKey, clientKey) = newKeys()
        try {
            FakeRover(roverKey).use { rover ->
                RemoteClient(
                    remoteId = "phone-test",
                    clockMs = { fakeClock.get() },
                    backoffInitialMs = 100L,
                    backoffMaxMs = 200L,
                ).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = true)
                    waitUntil("video connected") {
                        client.snapshot().videoPhase == LinkPhase.CONNECTED
                    }

                    rover.corruptNextVideoHash = true
                    rover.sendVideoFrame(frameId = 1L, jpeg = sampleJpeg(1))
                    rover.emptyNextVideoHash = true
                    rover.sendVideoFrame(frameId = 2L, jpeg = sampleJpeg(2))
                    rover.mismatchNextVideoSize = true
                    rover.sendVideoFrame(frameId = 3L, jpeg = sampleJpeg(3))
                    rover.wrongFormatNextVideo = true
                    rover.sendVideoFrame(frameId = 4L, jpeg = sampleJpeg(4))

                    waitUntil("4 invalid frames dropped") {
                        client.snapshot().droppedVideoFrames >= 4L
                    }
                    assertNull(client.snapshot().latestVideo)

                    rover.sendVideoFrame(frameId = 5L, jpeg = sampleJpeg(5), timestampMs = 999L)
                    waitUntil("valid frame 5 accepted") {
                        client.snapshot().latestVideo?.frameId == 5L
                    }
                    val frame = client.snapshot().latestVideo!!
                    assertEquals(50_000L, frame.arrivedAtMs)
                    assertNotEquals(999L, frame.arrivedAtMs)

                    // Replay and older frameId must be dropped.
                    rover.sendVideoFrame(frameId = 5L, jpeg = sampleJpeg(6))
                    rover.sendVideoFrame(frameId = 4L, jpeg = sampleJpeg(7))
                    waitUntil("replayed and older frames dropped") {
                        client.snapshot().droppedVideoFrames >= 6L
                    }
                    assertEquals(5L, client.snapshot().latestVideo?.frameId)

                    fakeClock.set(50_600L)
                    assertTrue(client.snapshot().isVideoLate(50_600L))
                    assertFalse(client.snapshot().isVideoStale(50_600L))

                    fakeClock.set(51_200L)
                    assertTrue(client.snapshot().isVideoLate(51_200L))
                    assertTrue(client.snapshot().isVideoStale(51_200L))
                }
            }
        } finally {
            roverKey.clear()
        }
    }

    @Test
    fun aliveSentAboutEvery250Ms() {
        val (roverKey, clientKey) = newKeys()
        try {
            FakeRover(roverKey).use { rover ->
                RemoteClient(remoteId = "phone-test", backoffInitialMs = 100L, backoffMaxMs = 200L).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = false)
                    waitUntil("received at least 4 Alive frames", timeoutMs = 3_000L) {
                        rover.recordedMessages().count { it.message is RemoteMessage.Alive } >= 4
                    }
                    val times = rover.recordedMessages()
                        .filter { it.message is RemoteMessage.Alive }
                        .map { it.receivedAtMs }
                    for (i in 1 until times.size) {
                        val gap = times[i] - times[i - 1]
                        assertTrue("Unexpected Alive gap ${gap}ms (times=$times)", gap in 100L..600L)
                    }
                }
            }
        } finally {
            roverKey.clear()
        }
    }

    @Test
    fun backoffScheduleGrowsFrom500MsTo5000MsAndResets() {
        val schedule = BackoffSchedule()
        assertEquals(500L, schedule.nextDelayMs())
        assertEquals(1_000L, schedule.nextDelayMs())
        assertEquals(2_000L, schedule.nextDelayMs())
        assertEquals(4_000L, schedule.nextDelayMs())
        assertEquals(5_000L, schedule.nextDelayMs())
        assertEquals(5_000L, schedule.nextDelayMs())

        schedule.reset()
        assertEquals(500L, schedule.nextDelayMs())

        val overflowSafe = BackoffSchedule(initialMs = Long.MAX_VALUE / 2L, maxMs = Long.MAX_VALUE, factor = 4L)
        assertEquals(Long.MAX_VALUE / 2L, overflowSafe.nextDelayMs())
        assertEquals(Long.MAX_VALUE, overflowSafe.nextDelayMs())
    }

    @Test
    fun askedModeAndStartWaitForRoverStatus() {
        val (roverKey, clientKey) = newKeys()
        try {
            FakeRover(roverKey, autoConfirmMode = false, autoConfirmClear = false).use { rover ->
                RemoteClient(remoteId = "phone-test", backoffInitialMs = 100L, backoffMaxMs = 200L).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = false)
                    waitUntil("connected in MANUAL") {
                        client.snapshot().latestStatus?.status?.mode == ControlMode.MANUAL
                    }

                    assertTrue(client.requestMode(ControlMode.AUTONOMOUS))
                    assertEquals(ControlMode.AUTONOMOUS, client.snapshot().pendingMode?.mode)
                    assertEquals(ControlMode.MANUAL, client.snapshot().latestStatus?.status?.mode)

                    waitUntil("rover received SetMode(AUTONOMOUS)") {
                        rover.recordedMessages().any {
                            it.message == RemoteMessage.SetMode(ControlMode.AUTONOMOUS)
                        }
                    }
                    rover.pushCurrentStatus()
                    waitUntil("client shows confirmed AUTONOMOUS") {
                        val s = client.snapshot()
                        s.latestStatus?.status?.mode == ControlMode.AUTONOMOUS && s.pendingMode == null
                    }

                    val stopId = rover.stopOnRover(push = true)
                    waitUntil("client sees stopped status with stopId") {
                        val s = client.snapshot().latestStatus?.status
                        s?.isStopped == true && s.stopId == stopId
                    }

                    assertTrue(client.requestClearEmergencyStop(stopId))
                    assertEquals(stopId, client.snapshot().pendingClear?.stopId)
                    assertEquals(true, client.snapshot().latestStatus?.status?.isStopped)

                    waitUntil("rover received ClearEmergencyStop") {
                        rover.recordedMessages().any {
                            it.message == RemoteMessage.ClearEmergencyStop(stopId)
                        }
                    }
                    rover.pushCurrentStatus()
                    waitUntil("client sees cleared status") {
                        val s = client.snapshot()
                        s.latestStatus?.status?.isStopped == false && s.pendingClear == null
                    }
                }
            }
        } finally {
            roverKey.clear()
        }
    }

    @Test
    fun videoLossNeverDisconnectsControl() {
        val (roverKey, clientKey) = newKeys()
        try {
            FakeRover(roverKey).use { rover ->
                RemoteClient(remoteId = "phone-test", backoffInitialMs = 200L, backoffMaxMs = 500L).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = true)
                    waitUntil("both sockets connected") {
                        val s = client.snapshot()
                        s.linkPhase == LinkPhase.CONNECTED && s.videoPhase == LinkPhase.CONNECTED
                    }

                    val ctrlConnsBefore = rover.controlConnectionCount()
                    val sessionIdBefore = client.snapshot().sessionId

                    rover.dropVideoNow()
                    waitUntil("video reconnected independently", timeoutMs = 3_000L) {
                        rover.videoConnectionCount() >= 2 &&
                            client.snapshot().videoPhase == LinkPhase.CONNECTED
                    }

                    val after = client.snapshot()
                    assertEquals(LinkPhase.CONNECTED, after.linkPhase)
                    assertEquals(ctrlConnsBefore, rover.controlConnectionCount())
                    assertEquals(sessionIdBefore, after.sessionId)
                    assertTrue(client.sendEmergencyStop())
                    waitUntil("estop still reaches rover after video drop") {
                        rover.recordedMessages().any { it.message is RemoteMessage.EmergencyStop }
                    }
                }
            }
        } finally {
            roverKey.clear()
        }
    }

    @Test
    fun stoppedStatusBeforeEstopSendDoesNotSwallowStop() {
        val (roverKey, clientKey) = newKeys()
        val blockNextWrite = AtomicBoolean(false)
        val writeEntered = CountDownLatch(1)
        val releaseWrite = CountDownLatch(1)
        val socketFactory: () -> Socket = {
            object : Socket() {
                override fun getOutputStream(): OutputStream {
                    val real = super.getOutputStream()
                    return object : FilterOutputStream(real) {
                        override fun write(b: ByteArray, off: Int, len: Int) {
                            if (blockNextWrite.compareAndSet(true, false)) {
                                writeEntered.countDown()
                                releaseWrite.await(3, TimeUnit.SECONDS)
                            }
                            out.write(b, off, len)
                        }
                    }
                }
            }
        }
        try {
            FakeRover(roverKey, autoConfirmStop = false).use { rover ->
                RemoteClient(
                    remoteId = "phone-test",
                    aliveIntervalMs = 60L,
                    estopRepeatMs = 80L,
                    backoffInitialMs = 100L,
                    backoffMaxMs = 200L,
                    controlSocketFactory = socketFactory,
                ).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = false)
                    waitUntil("connected with non-stopped status") {
                        val s = client.snapshot()
                        s.linkPhase == LinkPhase.CONNECTED && s.latestStatus?.status?.isStopped == false
                    }

                    // Pause the sender inside an Alive write before E-STOP is pressed.
                    blockNextWrite.set(true)
                    assertTrue("Sender did not enter blocked write", writeEntered.await(2, TimeUnit.SECONDS))

                    assertTrue(client.sendEmergencyStop())
                    rover.stopOnRover(push = true)
                    waitUntil("client received old stopped status while sender was blocked") {
                        client.snapshot().latestStatus?.status?.isStopped == true
                    }

                    val beforeSend = client.snapshot()
                    assertTrue("Old stopped status must not clear estopPending", beforeSend.estopPending)
                    assertNotEquals(EstopDelivery.CONFIRMED_STOPPED, beforeSend.estopDelivery)
                    assertTrue(
                        "EmergencyStop should not have reached rover yet",
                        rover.recordedMessages().none { it.message is RemoteMessage.EmergencyStop },
                    )

                    releaseWrite.countDown()
                    waitUntil("EmergencyStop reached rover after unblocking sender") {
                        rover.recordedMessages().any { it.message is RemoteMessage.EmergencyStop }
                    }
                    assertTrue("Must wait for a stopped status after flush", client.snapshot().estopPending)
                    assertNotEquals(EstopDelivery.CONFIRMED_STOPPED, client.snapshot().estopDelivery)

                    // Give the sender a moment to complete post-flush state recording before pushing confirmation.
                    Thread.sleep(30L)
                    rover.pushCurrentStatus(text = "Stopped after EmergencyStop")
                    waitUntil("client confirmed stopped after fresh post-flush status") {
                        val s = client.snapshot()
                        !s.estopPending && s.estopDelivery == EstopDelivery.CONFIRMED_STOPPED
                    }
                }
            }
        } finally {
            releaseWrite.countDown()
            roverKey.clear()
        }
    }

    @Test
    fun estopWithoutAnswerSaysNotConfirmedAndKeepsSending() {
        val (roverKey, clientKey) = newKeys()
        try {
            FakeRover(roverKey, autoConfirmStop = false).use { rover ->
                RemoteClient(
                    remoteId = "phone-test",
                    estopRepeatMs = 100L,
                    estopNoAnswerMs = 1_000L,
                    statusLinkTimeoutMs = 3_000L,
                    backoffInitialMs = 100L,
                    backoffMaxMs = 200L,
                ).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = false)
                    waitUntil("connected with non-stopped status") {
                        val s = client.snapshot()
                        s.linkPhase == LinkPhase.CONNECTED && s.latestStatus?.status?.isStopped == false
                    }

                    // A rover that lives but never says it stopped.
                    val running = client.snapshot().latestStatus!!.status
                    val keepAliveStatus = Thread {
                        repeat(10) {
                            Thread.sleep(200L)
                            rover.pushStatus(running)
                        }
                    }.apply { isDaemon = true; start() }

                    assertTrue(client.sendEmergencyStop())
                    waitUntil("NOT CONFIRMED message after 1 s", timeoutMs = 2_000L) {
                        client.snapshot().estopMessage == "NOT CONFIRMED: rover does not answer"
                    }
                    assertTrue(client.snapshot().estopPending)

                    val countAtNoAnswer = rover.recordedMessages().count { it.message is RemoteMessage.EmergencyStop }
                    waitUntil("client keeps sending EmergencyStop after 1 s", timeoutMs = 1_500L) {
                        rover.recordedMessages().count { it.message is RemoteMessage.EmergencyStop } >= countAtNoAnswer + 2
                    }
                    keepAliveStatus.join(2_000L)
                }
            }
        } finally {
            roverKey.clear()
        }
    }

    @Test
    fun silentRoverClosesAndReconnectsAfterThreeSeconds() {
        val (roverKey, clientKey) = newKeys()
        val seenDisconnected = AtomicBoolean(false)
        try {
            FakeRover(roverKey).use { rover ->
                RemoteClient(
                    remoteId = "phone-test",
                    readTimeoutMs = 1_500,
                    statusLinkTimeoutMs = 3_000L,
                    backoffInitialMs = 100L,
                    backoffMaxMs = 200L,
                    onSnapshot = { snap ->
                        if (snap.linkPhase == LinkPhase.DISCONNECTED) {
                            seenDisconnected.set(true)
                        }
                    },
                ).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = false)
                    waitUntil("first control connection established") {
                        rover.controlConnectionCount() == 1 && client.snapshot().linkPhase == LinkPhase.CONNECTED
                    }

                    val startMs = System.nanoTime() / 1_000_000L
                    waitUntil("silent link closed and reconnected", timeoutMs = 5_000L) {
                        seenDisconnected.get() && rover.controlConnectionCount() >= 2
                    }
                    val elapsedMs = System.nanoTime() / 1_000_000L - startMs
                    assertTrue("Closed too early (${elapsedMs}ms)", elapsedMs >= 2_500L)
                }
            }
        } finally {
            roverKey.clear()
        }
    }

    @Test
    fun blockedWriterDoesNotBlockReaderOrSilentLinkCheck() {
        val (roverKey, clientKey) = newKeys()
        val blockNextWrite = AtomicBoolean(false)
        val writeEntered = CountDownLatch(1)
        val releaseWrite = CountDownLatch(1)
        val seenDisconnected = AtomicBoolean(false)
        val socketFactory: () -> Socket = {
            object : Socket() {
                override fun getOutputStream(): OutputStream {
                    val real = super.getOutputStream()
                    return object : FilterOutputStream(real) {
                        override fun write(b: ByteArray, off: Int, len: Int) {
                            if (blockNextWrite.compareAndSet(true, false)) {
                                writeEntered.countDown()
                                releaseWrite.await(5, TimeUnit.SECONDS)
                            }
                            out.write(b, off, len)
                        }
                    }
                }
            }
        }
        try {
            FakeRover(roverKey).use { rover ->
                RemoteClient(
                    remoteId = "phone-test",
                    aliveIntervalMs = 60L,
                    readTimeoutMs = 200,
                    statusLinkTimeoutMs = 600L,
                    backoffInitialMs = 100L,
                    backoffMaxMs = 200L,
                    controlSocketFactory = socketFactory,
                    onSnapshot = { snap ->
                        if (snap.linkPhase == LinkPhase.DISCONNECTED) {
                            seenDisconnected.set(true)
                        }
                    },
                ).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = false)
                    waitUntil("connected") {
                        client.snapshot().linkPhase == LinkPhase.CONNECTED && client.snapshot().latestStatus != null
                    }

                    blockNextWrite.set(true)
                    assertTrue("Writer did not block", writeEntered.await(2, TimeUnit.SECONDS))

                    rover.pushCurrentStatus(text = "Reader still live")
                    waitUntil("reader processed status while writer stayed blocked", timeoutMs = 400L) {
                        client.snapshot().latestStatus?.status?.text == "Reader still live"
                    }

                    waitUntil("silent-link check closed connection while writer stayed blocked", timeoutMs = 2_000L) {
                        seenDisconnected.get()
                    }
                }
            }
        } finally {
            releaseWrite.countDown()
            roverKey.clear()
        }
    }

    @Test
    fun midFrameTimeoutOnControlClosesAndReconnects() {
        val (roverKey, clientKey) = newKeys()
        val seenDisconnected = AtomicBoolean(false)
        try {
            FakeRover(roverKey).use { rover ->
                RemoteClient(
                    remoteId = "phone-test",
                    readTimeoutMs = 200,
                    statusLinkTimeoutMs = 10_000L,
                    backoffInitialMs = 100L,
                    backoffMaxMs = 200L,
                    onSnapshot = { snap ->
                        if (snap.linkPhase == LinkPhase.DISCONNECTED) {
                            seenDisconnected.set(true)
                        }
                    },
                ).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = false)
                    waitUntil("connected") {
                        rover.controlConnectionCount() == 1 && client.snapshot().linkPhase == LinkPhase.CONNECTED
                    }

                    // Send a partial 4-byte length header (2 bytes), pause past readTimeoutMs, then send rest.
                    rover.sendRawControlBytes(byteArrayOf(0x00, 0x00))
                    Thread.sleep(450L)
                    rover.sendRawControlBytes(byteArrayOf(0x00, 0x02, '{'.code.toByte(), '}'.code.toByte()))

                    waitUntil("control reconnected after mid-frame timeout", timeoutMs = 3_000L) {
                        seenDisconnected.get() && rover.controlConnectionCount() >= 2
                    }
                }
            }
        } finally {
            roverKey.clear()
        }
    }

    @Test
    fun localVideoSeqIncreasesAcrossReconnectAndRoverRestart() {
        val (roverKey, clientKey) = newKeys()
        val seqs = CopyOnWriteArrayList<Long>()
        try {
            FakeRover(roverKey).use { rover ->
                RemoteClient(
                    remoteId = "phone-test",
                    backoffInitialMs = 100L,
                    backoffMaxMs = 200L,
                    onSnapshot = { snap ->
                        val seq = snap.latestVideo?.localSeq ?: return@RemoteClient
                        if (seqs.lastOrNull() != seq) seqs.add(seq)
                    },
                ).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = true)
                    waitUntil("video connected") {
                        client.snapshot().videoPhase == LinkPhase.CONNECTED
                    }

                    rover.sendVideoFrame(frameId = 1L, jpeg = sampleJpeg(1))
                    waitUntil("frame 1 received") { client.snapshot().latestVideo?.frameId == 1L }
                    val seq1 = client.snapshot().latestVideo!!.localSeq

                    rover.sendVideoFrame(frameId = 2L, jpeg = sampleJpeg(2))
                    waitUntil("frame 2 received") { client.snapshot().latestVideo?.frameId == 2L }
                    val seq2 = client.snapshot().latestVideo!!.localSeq
                    assertTrue("Expected seq2 > seq1 ($seq2 vs $seq1)", seq2 > seq1)

                    rover.dropVideoNow()
                    waitUntil("video reconnected", timeoutMs = 3_000L) {
                        rover.videoConnectionCount() >= 2 && client.snapshot().videoPhase == LinkPhase.CONNECTED
                    }

                    // Rover restart: frameId starts at 1 again.
                    rover.sendVideoFrame(frameId = 1L, jpeg = sampleJpeg(3))
                    waitUntil("restarted frameId=1 accepted with higher localSeq") {
                        val v = client.snapshot().latestVideo
                        v != null && v.frameId == 1L && v.localSeq > seq2
                    }
                    assertTrue("localSeq must keep increasing across restarts: $seqs", seqs.size >= 3)
                }
            }
        } finally {
            roverKey.clear()
        }
    }

    @Test
    fun stoppedIsNoLongerSaidOnceTheStopIsCleared() {
        val (roverKey, clientKey) = newKeys()
        try {
            FakeRover(roverKey).use { rover ->
                RemoteClient(remoteId = "phone-test", backoffInitialMs = 100L, backoffMaxMs = 200L).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = false)
                    waitUntil("connected") { client.snapshot().latestStatus?.status?.isStopped == false }
                    client.sendEmergencyStop()
                    waitUntil("stop confirmed") { client.snapshot().estopDelivery == EstopDelivery.CONFIRMED_STOPPED }
                    assertTrue(client.requestClearEmergencyStop(client.snapshot().latestStatus!!.status.stopId))
                    waitUntil("stop cleared") { client.snapshot().latestStatus?.status?.isStopped == false }
                    assertTrue(client.snapshot().estopDelivery == EstopDelivery.NONE)
                    assertTrue(client.snapshot().estopMessage == null)
                }
            }
        } finally {
            roverKey.clear()
        }
    }

    @Test
    fun firstDriveAfterStartMovesTheRoverEvenIfAZeroWentOutWhileItStoodStopped() {
        val (roverKey, clientKey) = newKeys()
        try {
            FakeRover(roverKey).use { rover ->
                val stopId = rover.stopOnRover(push = false)
                RemoteClient(remoteId = "phone-test", backoffInitialMs = 100L, backoffMaxMs = 200L).use { client ->
                    client.connect(loopback, clientKey, rover.controlPort, rover.videoPort, wantVideo = false)
                    waitUntil("connected to a stopped rover") { client.snapshot().latestStatus?.status?.isStopped == true }
                    client.releaseDrive(HoldReleaseReason.WINDOW_UNFOCUSED, fingerLifted = false)
                    waitUntil("the zero went out") {
                        rover.recordedMessages().any { it.message == RemoteMessage.Drive(0.0, 0.0) }
                    }
                    assertTrue(client.requestClearEmergencyStop(stopId))
                    waitUntil("cleared") { client.snapshot().latestStatus?.status?.isStopped == false }
                    assertTrue(client.beginDrive(0.25, 0.0))
                    waitUntil("rover drives", timeoutMs = 500L) { rover.isDriving() }
                }
            }
        } finally {
            roverKey.clear()
        }
    }
}
