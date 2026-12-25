package io.github.invinciblexray.andropi.link

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class RemoteSenderTest {

    @Test
    fun emergencyStopRepeatsEvery100MsUntilStatusSaysStopped() {
        val sender = RemoteSender()
        assertEquals(listOf(RemoteMessage.EmergencyStop), sender.pressEmergencyStop(0L))
        assertTrue(sender.isEstopPending)

        assertFalse(sender.tick(99L).contains(RemoteMessage.EmergencyStop))
        assertTrue(sender.tick(100L).contains(RemoteMessage.EmergencyStop))
        assertFalse(sender.tick(199L).contains(RemoteMessage.EmergencyStop))

        // Status with isStopped=false must not stop repeating E-STOP.
        sender.onStatus(RoverMessage.Status(ControlMode.MANUAL, false, 0L, 80, 0.0, "ok", false))
        assertTrue(sender.isEstopPending)
        assertTrue(sender.tick(200L).contains(RemoteMessage.EmergencyStop))

        // Status confirming stopped cancels repeats.
        sender.onStatus(RoverMessage.Status(ControlMode.MANUAL, true, 4L, 80, 0.0, "stopped", false))
        assertFalse(sender.isEstopPending)
        assertFalse(sender.tick(300L).contains(RemoteMessage.EmergencyStop))
    }

    @Test
    fun driveRepeatsEvery100MsWhileHeldAndSendsZeroThreeTimesOnRelease() {
        val sender = RemoteSender()
        assertEquals(
            listOf(RemoteMessage.Drive(0.0, 0.0), RemoteMessage.Drive(0.5, -0.3)),
            sender.holdDrive(0.5, -0.3, 0L),
        )

        assertFalse(sender.tick(99L).any { it is RemoteMessage.Drive })
        assertTrue(sender.tick(100L).contains(RemoteMessage.Drive(0.5, -0.3)))
        assertTrue(sender.tick(200L).contains(RemoteMessage.Drive(0.5, -0.3)))

        val releaseMessages = sender.releaseDrive(220L)
        assertEquals(
            listOf(
                RemoteMessage.Drive(0.0, 0.0),
                RemoteMessage.Drive(0.0, 0.0),
                RemoteMessage.Drive(0.0, 0.0),
            ),
            releaseMessages,
        )

        assertFalse(sender.tick(320L).any { it is RemoteMessage.Drive })
    }

    @Test
    fun aliveIsSentEvery250Ms() {
        val sender = RemoteSender()
        assertEquals(listOf(RemoteMessage.Alive), sender.tick(0L))
        assertEquals(emptyList<RemoteMessage>(), sender.tick(249L))
        assertEquals(listOf(RemoteMessage.Alive), sender.tick(250L))
        assertEquals(emptyList<RemoteMessage>(), sender.tick(499L))
        assertEquals(listOf(RemoteMessage.Alive), sender.tick(500L))
    }

    @Test
    fun invalidDriveIsRefusedAndPendingEmergencyStopBlocksDriveAndClear() {
        val sender = RemoteSender()
        assertEquals(emptyList<RemoteMessage>(), sender.holdDrive(1.5, 0.0, 0L))
        assertEquals(emptyList<RemoteMessage>(), sender.holdDrive(Double.NaN, 0.0, 10L))

        sender.holdDrive(0.4, 0.0, 20L)
        assertEquals(listOf(RemoteMessage.EmergencyStop), sender.pressEmergencyStop(30L))
        assertEquals(emptyList<RemoteMessage>(), sender.holdDrive(0.4, 0.0, 40L))
        assertEquals(emptyList<RemoteMessage>(), sender.clearEmergencyStop(1L, 50L))
        val at130 = sender.tick(130L)
        assertFalse(at130.any { it is RemoteMessage.Drive })
        assertTrue(at130.contains(RemoteMessage.EmergencyStop))

        sender.onStatus(RoverMessage.Status(ControlMode.MANUAL, true, 1L, 70, 0.0, "stopped", false))
        assertEquals(listOf(RemoteMessage.ClearEmergencyStop(1L)), sender.clearEmergencyStop(1L, 140L))
        assertEquals(emptyList<RemoteMessage>(), sender.clearEmergencyStop(0L, 150L))
    }

    @Test
    fun newPressStartsWithZeroAndUpdatingHeldDriveDoesNot() {
        val sender = RemoteSender()
        assertEquals(
            listOf(RemoteMessage.Drive(0.0, 0.0), RemoteMessage.Drive(0.5, 0.0)),
            sender.holdDrive(0.5, 0.0, 0L),
        )
        assertEquals(
            listOf(RemoteMessage.Drive(0.3, 0.2)),
            sender.holdDrive(0.3, 0.2, 50L),
        )

        sender.releaseDrive(100L)
        assertEquals(
            listOf(RemoteMessage.Drive(0.0, 0.0), RemoteMessage.Drive(0.4, 0.0)),
            sender.holdDrive(0.4, 0.0, 150L),
        )
    }

    @Test
    fun holdDriveGivesNothingUntilReleaseAfterEstopClearOrDisconnect() {
        val sender = RemoteSender()
        sender.pressEmergencyStop(0L)
        sender.onStatus(RoverMessage.Status(ControlMode.MANUAL, true, 1L, 80, 0.0, "stopped", false))
        assertEquals(emptyList<RemoteMessage>(), sender.holdDrive(0.5, 0.0, 10L))
        assertEquals(emptyList<RemoteMessage>(), sender.holdDrive(0.0, 0.0, 15L))
        assertEquals(3, sender.releaseDrive(20L).size)
        assertEquals(
            listOf(RemoteMessage.Drive(0.0, 0.0), RemoteMessage.Drive(0.5, 0.0)),
            sender.holdDrive(0.5, 0.0, 30L),
        )

        // Clear also requires the finger to leave the button.
        assertEquals(listOf(RemoteMessage.ClearEmergencyStop(1L)), sender.clearEmergencyStop(1L, 40L))
        assertEquals(emptyList<RemoteMessage>(), sender.holdDrive(0.5, 0.0, 50L))
        assertEquals(emptyList<RemoteMessage>(), sender.holdDrive(0.0, 0.0, 55L))
        sender.releaseDrive(60L)
        assertEquals(
            listOf(RemoteMessage.Drive(0.0, 0.0), RemoteMessage.Drive(0.4, 0.0)),
            sender.holdDrive(0.4, 0.0, 70L),
        )

        // Disconnect drops the held drive and requires releaseDrive before holdDrive sends again.
        sender.onDisconnected()
        assertFalse(sender.tick(170L).any { it is RemoteMessage.Drive })
        assertEquals(emptyList<RemoteMessage>(), sender.holdDrive(0.4, 0.0, 180L))
        assertEquals(emptyList<RemoteMessage>(), sender.holdDrive(0.0, 0.0, 185L))
        sender.releaseDrive(190L)
        assertEquals(
            listOf(RemoteMessage.Drive(0.0, 0.0), RemoteMessage.Drive(0.4, 0.0)),
            sender.holdDrive(0.4, 0.0, 200L),
        )
    }

    @Test
    fun oldStatusDoesNotEndRepeatsOfNewEmergencyStopAfterClear() {
        val sender = RemoteSender()
        assertEquals(listOf(RemoteMessage.ClearEmergencyStop(7L)), sender.clearEmergencyStop(7L, 0L))
        assertEquals(listOf(RemoteMessage.EmergencyStop), sender.pressEmergencyStop(10L))
        assertTrue(sender.isEstopPending)

        // In-flight Status for cleared id 7 (or older id 6) must not end repeats.
        sender.onStatus(RoverMessage.Status(ControlMode.MANUAL, true, 7L, 80, 0.0, "old stop", false))
        assertTrue(sender.isEstopPending)
        sender.onStatus(RoverMessage.Status(ControlMode.MANUAL, true, 6L, 80, 0.0, "older stop", false))
        assertTrue(sender.isEstopPending)
        assertTrue(sender.tick(110L).contains(RemoteMessage.EmergencyStop))

        // Only a strictly greater stopId ends repeats.
        sender.onStatus(RoverMessage.Status(ControlMode.MANUAL, true, 8L, 80, 0.0, "new stop", false))
        assertFalse(sender.isEstopPending)
        assertFalse(sender.tick(210L).contains(RemoteMessage.EmergencyStop))
    }

    @Test
    fun clockStepBackDropsHeldDriveAndKeepsTimersRunning() {
        val sender = RemoteSender()
        assertEquals(
            listOf(RemoteMessage.Drive(0.0, 0.0), RemoteMessage.Drive(0.5, 0.0)),
            sender.holdDrive(0.5, 0.0, 10_000L),
        )
        val atJump = sender.tick(1_000_000L)
        assertTrue(atJump.contains(RemoteMessage.Drive(0.5, 0.0)))
        assertTrue(atJump.contains(RemoteMessage.Alive))

        // Stepping back drops the held drive and shifts Alive timer to the new base.
        assertEquals(emptyList<RemoteMessage>(), sender.tick(1_000L))
        assertEquals(emptyList<RemoteMessage>(), sender.holdDrive(0.5, 0.0, 1_100L))
        assertEquals(emptyList<RemoteMessage>(), sender.tick(1_249L))
        assertEquals(listOf(RemoteMessage.Alive), sender.tick(1_250L))

        sender.releaseDrive(1_300L)
        assertEquals(
            listOf(RemoteMessage.Drive(0.0, 0.0), RemoteMessage.Drive(0.5, 0.0)),
            sender.holdDrive(0.5, 0.0, 1_300L),
        )
        assertFalse(sender.tick(1_399L).any { it is RemoteMessage.Drive })
        assertTrue(sender.tick(1_400L).contains(RemoteMessage.Drive(0.5, 0.0)))

        // E-STOP repeat timer also keeps running after a step back.
        val estopSender = RemoteSender()
        assertEquals(listOf(RemoteMessage.EmergencyStop), estopSender.pressEmergencyStop(1_000_000L))
        assertFalse(estopSender.tick(1_000L).contains(RemoteMessage.EmergencyStop))
        assertFalse(estopSender.tick(1_099L).contains(RemoteMessage.EmergencyStop))
        assertTrue(estopSender.tick(1_100L).contains(RemoteMessage.EmergencyStop))
    }

    @Test
    fun aClearLostWithTheConnectionDoesNotLockTheNextEmergencyStop() {
        val sender = RemoteSender()
        sender.clearEmergencyStop(7L, 0L)
        sender.onDisconnected()
        sender.pressEmergencyStop(100L)
        sender.onStatus(RoverMessage.Status(mode = ControlMode.MANUAL, isStopped = true, stopId = 7L, battery = null, speed = 0.0, text = "", hasGoal = false))
        assertFalse(sender.isEstopPending)
        assertEquals(listOf(RemoteMessage.ClearEmergencyStop(7L)), sender.clearEmergencyStop(7L, 200L))
    }
}
