package io.github.invinciblexray.andropi.link

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class RemoteControlTest {

    @Test
    fun heldDriveLasts600MsThenStands() {
        val control = RemoteControl()
        assertTrue(control.onSessionEstablished("r1", 0L))

        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 100L))
        assertEquals(
            ControlIntent.Drive(0.5, -0.2),
            control.onMessage("r1", RemoteMessage.Drive(0.5, -0.2), 100L),
        )
        assertEquals(
            ControlIntent.Drive(0.5, -0.2),
            control.tick(699L, canDriveAlone = true, hasGoal = true),
        )
        assertEquals(
            ControlIntent.Stand,
            control.tick(700L, canDriveAlone = true, hasGoal = true),
        )
    }

    @Test
    fun driveWithNonFiniteOrOutOfRangeValuesIsRefusedWithoutClampingOrRefreshingLease() {
        val control = RemoteControl()
        control.onSessionEstablished("r1", 0L)
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(1.5, 0.0), 100L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(Double.NaN, 0.0), 200L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.0, Double.POSITIVE_INFINITY), 300L))

        // Invalid frames must not refresh the 1000 ms connection watchdog.
        val afterLoss = control.tick(1_000L, canDriveAlone = false, hasGoal = false)
        assertTrue("Expected E-STOP after invalid frames failed to refresh watchdog, got $afterLoss", afterLoss is ControlIntent.EmergencyStop)
    }

    @Test
    fun driveOnlyWorksInManualMode() {
        val control = RemoteControl()
        control.onSessionEstablished("r1", 0L)
        control.onMessage("r1", RemoteMessage.SetMode(ControlMode.AUTONOMOUS), 10L)

        val intent = control.onMessage("r1", RemoteMessage.Drive(0.8, 0.0), 20L)
        assertEquals(ControlIntent.Autonomous, intent)
        assertEquals(ControlMode.AUTONOMOUS, control.snapshot(20L).mode)
    }

    @Test
    fun emergencyStopGetsNewIdWorksInEveryModeAndRequiresExactClearThenNewDrive() {
        val control = RemoteControl()
        control.onSessionEstablished("r1", 0L)
        control.onMessage("r1", RemoteMessage.SetMode(ControlMode.AUTONOMOUS), 10L)

        val stop1 = control.onMessage("r1", RemoteMessage.EmergencyStop, 20L) as ControlIntent.EmergencyStop
        assertTrue(stop1.stopId > 0L)
        assertTrue(control.snapshot(20L).isStopped)

        // Cannot drive or switch back into autonomous motion while stopped.
        assertEquals(stop1, control.onMessage("r1", RemoteMessage.Drive(0.5, 0.0), 30L))
        assertEquals(stop1, control.onMessage("r1", RemoteMessage.SetMode(ControlMode.AUTONOMOUS), 40L))

        // Wrong stopId does not clear.
        assertEquals(stop1, control.onMessage("r1", RemoteMessage.ClearEmergencyStop(stop1.stopId + 1), 50L))
        assertTrue(control.snapshot(50L).isStopped)

        // Exact stopId clears and stands until a NEW Drive.
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.ClearEmergencyStop(stop1.stopId), 60L))
        assertFalse(control.snapshot(60L).isStopped)
        assertEquals(ControlMode.MANUAL, control.snapshot(60L).mode)
        assertEquals(ControlIntent.Stand, control.tick(70L))

        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.3, 0.0), 75L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 80L))
        assertEquals(ControlIntent.Drive(0.3, 0.0), control.onMessage("r1", RemoteMessage.Drive(0.3, 0.0), 80L))

        // A second E-STOP gets a new distinct stopId.
        val stop2 = control.onMessage("r1", RemoteMessage.EmergencyStop, 90L) as ControlIntent.EmergencyStop
        assertNotEquals(stop1.stopId, stop2.stopId)
    }

    @Test
    fun roverOwnEmergencyStopCannotBeOpenedByOlderClear() {
        val control = RemoteControl()
        control.onSessionEstablished("r1", 0L)

        val remoteStop = control.onMessage("r1", RemoteMessage.EmergencyStop, 10L) as ControlIntent.EmergencyStop
        val roverStop = control.onRoverEmergencyStop(20L) as ControlIntent.EmergencyStop
        assertNotEquals(remoteStop.stopId, roverStop.stopId)

        // Older Clear for the remote stop must fail against the rover stop.
        assertEquals(roverStop, control.onMessage("r1", RemoteMessage.ClearEmergencyStop(remoteStop.stopId), 30L))
        assertTrue(control.snapshot(30L).isStopped)

        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.ClearEmergencyStop(roverStop.stopId), 40L))
        assertFalse(control.snapshot(40L).isStopped)
    }

    @Test
    fun repeatedEmergencyStopFromSameRemoteKeepsStopIdSoClearIsNotBroken() {
        val control = RemoteControl()
        control.onSessionEstablished("r1", 0L)

        val stop1 = control.onMessage("r1", RemoteMessage.EmergencyStop, 10L) as ControlIntent.EmergencyStop
        val repeat = control.onMessage("r1", RemoteMessage.EmergencyStop, 110L) as ControlIntent.EmergencyStop
        assertEquals(stop1.stopId, repeat.stopId)

        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.ClearEmergencyStop(stop1.stopId), 120L))
    }

    @Test
    fun lossWhileDrivingWithDefaultStopPolicyEmergencyStopsAndStaysUntilClear() {
        val control = RemoteControl(LinkLossPolicy.STOP)
        control.onSessionEstablished("r1", 0L)
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 0L))
        assertEquals(ControlIntent.Drive(0.7, 0.0), control.onMessage("r1", RemoteMessage.Drive(0.7, 0.0), 0L))

        assertEquals(ControlIntent.Drive(0.7, 0.0), control.tick(599L))
        assertEquals(ControlIntent.Stand, control.tick(600L))
        assertEquals(ControlIntent.Stand, control.tick(999L))

        val stopped = control.tick(1_000L) as ControlIntent.EmergencyStop
        assertTrue(control.snapshot(1_000L).linkLost)
        assertTrue(control.snapshot(1_000L).isStopped)

        // Reconnect and Alive do not clear E-STOP.
        assertEquals(stopped, control.onMessage("r1", RemoteMessage.Alive, 2_000L))
        assertEquals(stopped, control.onMessage("r1", RemoteMessage.Drive(0.5, 0.0), 2_100L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.ClearEmergencyStop(stopped.stopId), 2_200L))
    }

    @Test
    fun goOnAloneHandsOver3000MsAfterLossKeepingGoalOrGoingHome() {
        val withGoal = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        withGoal.onSessionEstablished("r1", 0L)
        withGoal.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 0L)
        withGoal.onMessage("r1", RemoteMessage.Drive(0.4, 0.0), 0L)

        assertEquals(ControlIntent.Stand, withGoal.tick(1_000L, canDriveAlone = true, hasGoal = true))
        assertEquals(ControlIntent.Stand, withGoal.tick(3_999L, canDriveAlone = true, hasGoal = true))
        assertEquals(
            ControlIntent.HandOverToAutonomous(HandOverTarget.KEEP_GOAL),
            withGoal.tick(4_000L, canDriveAlone = true, hasGoal = true),
        )

        val noGoal = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        noGoal.onSessionEstablished("r1", 0L)
        noGoal.onMessage("r1", RemoteMessage.Alive, 0L)
        assertEquals(ControlIntent.Stand, noGoal.tick(1_000L, canDriveAlone = true, hasGoal = false))
        assertEquals(
            ControlIntent.HandOverToAutonomous(HandOverTarget.GO_HOME),
            noGoal.tick(4_000L, canDriveAlone = true, hasGoal = false),
        )
    }

    @Test
    fun goOnAloneNeverHandsOverWhenEmergencyStopIsOn() {
        val control = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        control.onSessionEstablished("r1", 0L)
        val stop = control.onMessage("r1", RemoteMessage.EmergencyStop, 0L) as ControlIntent.EmergencyStop

        assertEquals(stop, control.tick(1_000L, canDriveAlone = true, hasGoal = true))
        assertEquals(stop, control.tick(4_000L, canDriveAlone = true, hasGoal = true))
        assertEquals(stop, control.tick(20_000L, canDriveAlone = true, hasGoal = true))
        assertTrue(control.snapshot(20_000L).isStopped)
    }

    @Test
    fun goOnAloneNeverHandsOverWhenNoSessionEverExisted() {
        val control = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        assertEquals(ControlIntent.Stand, control.tick(0L, canDriveAlone = true, hasGoal = true))
        assertEquals(ControlIntent.Stand, control.tick(5_000L, canDriveAlone = true, hasGoal = true))
        assertEquals(ControlIntent.Stand, control.tick(20_000L, canDriveAlone = true, hasGoal = true))
        assertFalse(control.snapshot(20_000L).isStopped)
    }

    @Test
    fun goOnAloneStandsWhileCannotDriveAloneAndEmergencyStopsAfter10Seconds() {
        val control = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        control.onSessionEstablished("r1", 0L)
        control.onMessage("r1", RemoteMessage.Alive, 0L)

        assertEquals(ControlIntent.Stand, control.tick(1_000L, canDriveAlone = false, hasGoal = true))
        assertEquals(ControlIntent.Stand, control.tick(4_000L, canDriveAlone = false, hasGoal = true))
        assertEquals(ControlIntent.Stand, control.tick(11_000L, canDriveAlone = false, hasGoal = true))

        // More than 10 s after loss at t=1000 -> emergency stop, even if canDriveAlone flips true now.
        val stopped = control.tick(11_001L, canDriveAlone = true, hasGoal = true) as ControlIntent.EmergencyStop
        assertTrue(control.snapshot(11_001L).isStopped)
        assertEquals(stopped, control.tick(15_000L, canDriveAlone = true, hasGoal = true))
    }

    @Test
    fun clockStepOfFiveSecondsInOneTickTriggersPolicyCorrectly() {
        val stopControl = RemoteControl(LinkLossPolicy.STOP)
        stopControl.onSessionEstablished("r1", 0L)
        stopControl.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 0L)
        stopControl.onMessage("r1", RemoteMessage.Drive(0.6, 0.0), 0L)
        assertTrue(stopControl.tick(5_000L, canDriveAlone = true, hasGoal = true) is ControlIntent.EmergencyStop)

        // Same 5 s jump directly into onMessage must not accept the Drive before evaluating the gap.
        val stopOnMessage = RemoteControl(LinkLossPolicy.STOP)
        stopOnMessage.onSessionEstablished("r1", 0L)
        stopOnMessage.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 0L)
        stopOnMessage.onMessage("r1", RemoteMessage.Drive(0.6, 0.0), 0L)
        assertTrue(stopOnMessage.onMessage("r1", RemoteMessage.Drive(0.6, 0.0), 5_000L) is ControlIntent.EmergencyStop)

        // GO_ON_ALONE with 5 s jump: loss was at t=1000, now 4000 ms after loss -> hand over immediately.
        val goOnControl = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        goOnControl.onSessionEstablished("r1", 0L)
        goOnControl.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 0L)
        goOnControl.onMessage("r1", RemoteMessage.Drive(0.6, 0.0), 0L)
        assertEquals(
            ControlIntent.HandOverToAutonomous(HandOverTarget.KEEP_GOAL),
            goOnControl.tick(5_000L, canDriveAlone = true, hasGoal = true),
        )
    }

    @Test
    fun samePolicyAppliesWhenAlreadyAutonomousAtLoss() {
        val stopAuto = RemoteControl(LinkLossPolicy.STOP)
        stopAuto.onSessionEstablished("r1", 0L)
        stopAuto.onMessage("r1", RemoteMessage.SetMode(ControlMode.AUTONOMOUS), 0L)
        assertTrue(stopAuto.tick(1_000L, canDriveAlone = true, hasGoal = true) is ControlIntent.EmergencyStop)

        val goOnAuto = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        goOnAuto.onSessionEstablished("r1", 0L)
        goOnAuto.onMessage("r1", RemoteMessage.SetMode(ControlMode.AUTONOMOUS), 0L)
        assertEquals(
            ControlIntent.Autonomous,
            goOnAuto.tick(1_000L, canDriveAlone = true, hasGoal = true),
        )
        assertEquals(
            ControlIntent.Autonomous,
            goOnAuto.tick(20_000L, canDriveAlone = true, hasGoal = true),
        )
    }

    @Test
    fun comingBackAfterHandOverStaysAutonomousAndOldDriveHasNoEffect() {
        val control = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        control.onSessionEstablished("r1", 0L)
        control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 0L)
        control.onMessage("r1", RemoteMessage.Drive(0.6, 0.1), 0L)

        assertEquals(
            ControlIntent.HandOverToAutonomous(HandOverTarget.GO_HOME),
            control.tick(4_500L, canDriveAlone = true, hasGoal = false),
        )

        // Remote returns: mode stays AUTONOMOUS and Drive is ignored.
        assertEquals(
            ControlIntent.HandOverToAutonomous(HandOverTarget.GO_HOME),
            control.onMessage("r1", RemoteMessage.Alive, 5_000L),
        )
        assertEquals(ControlMode.AUTONOMOUS, control.snapshot(5_000L).mode)
        assertEquals(
            ControlIntent.HandOverToAutonomous(HandOverTarget.GO_HOME),
            control.onMessage("r1", RemoteMessage.Drive(0.9, 0.0), 5_100L),
        )

        // Operator chooses MANUAL: stands, old Drive does not resume.
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.SetMode(ControlMode.MANUAL), 5_200L))
        assertEquals(ControlIntent.Stand, control.tick(5_250L))

        // Only a zero followed by a brand-new Drive moves it.
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.3, 0.0), 5_280L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 5_290L))
        assertEquals(
            ControlIntent.Drive(0.3, 0.0),
            control.onMessage("r1", RemoteMessage.Drive(0.3, 0.0), 5_300L),
        )
    }

    @Test
    fun onlyOneRemoteDrivesWhileSecondCanWatchAndEmergencyStop() {
        val control = RemoteControl()
        assertTrue(control.onSessionEstablished("driver", 0L))
        assertFalse(control.onSessionEstablished("watcher", 10L))

        assertEquals(ControlIntent.Stand, control.onMessage("driver", RemoteMessage.Drive(0.0, 0.0), 20L))
        assertEquals(ControlIntent.Drive(0.4, 0.0), control.onMessage("driver", RemoteMessage.Drive(0.4, 0.0), 20L))

        // Watcher cannot drive, change mode, or clear stops.
        assertEquals(ControlIntent.Drive(0.4, 0.0), control.onMessage("watcher", RemoteMessage.Drive(-0.8, 0.0), 30L))
        assertEquals(ControlIntent.Drive(0.4, 0.0), control.onMessage("watcher", RemoteMessage.SetMode(ControlMode.AUTONOMOUS), 40L))

        // Watcher can watch video independently.
        control.onMessage("watcher", RemoteMessage.WatchVideo(true), 50L)
        assertEquals(setOf("watcher"), control.snapshot(50L).watchVideoBy)

        // Watcher's EmergencyStop counts immediately.
        val stop = control.onMessage("watcher", RemoteMessage.EmergencyStop, 60L) as ControlIntent.EmergencyStop
        assertTrue(control.snapshot(60L).isStopped)

        // Watcher cannot clear it, only driver can.
        assertEquals(stop, control.onMessage("watcher", RemoteMessage.ClearEmergencyStop(stop.stopId), 70L))
        assertEquals(ControlIntent.Stand, control.onMessage("driver", RemoteMessage.ClearEmergencyStop(stop.stopId), 80L))
    }

    @Test
    fun watcherAliveDoesNotHideDriverLinkLoss() {
        val control = RemoteControl(LinkLossPolicy.STOP)
        assertTrue(control.onSessionEstablished("driver", 0L))
        assertFalse(control.onSessionEstablished("watcher", 0L))

        control.onMessage("watcher", RemoteMessage.Alive, 500L)
        control.onMessage("watcher", RemoteMessage.Alive, 900L)
        val stopped = control.tick(1_000L) as ControlIntent.EmergencyStop
        assertTrue(stopped.stopId > 0L)
        assertTrue(control.snapshot(1_000L).linkLost)
    }

    @Test
    fun disconnectAndReconnectAllowsNextPairedRemoteToDriveAfterClearingStop() {
        val control = RemoteControl(LinkLossPolicy.STOP)
        assertTrue(control.onSessionEstablished("r1", 0L))
        control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 0L)
        control.onMessage("r1", RemoteMessage.Drive(0.5, 0.0), 0L)
        control.onSessionClosed("r1", 100L)
        assertEquals(ControlIntent.Stand, control.snapshot(100L).intent)

        val stopped = control.tick(1_000L) as ControlIntent.EmergencyStop
        assertTrue(control.onSessionEstablished("r2", 2_000L))
        assertTrue(control.snapshot(2_000L).isStopped)
        assertEquals(ControlIntent.Stand, control.onMessage("r2", RemoteMessage.ClearEmergencyStop(stopped.stopId), 2_100L))
        assertEquals(ControlIntent.Stand, control.onMessage("r2", RemoteMessage.Drive(0.2, 0.0), 2_150L))
        assertEquals(ControlIntent.Stand, control.onMessage("r2", RemoteMessage.Drive(0.0, 0.0), 2_180L))
        assertEquals(ControlIntent.Drive(0.2, 0.0), control.onMessage("r2", RemoteMessage.Drive(0.2, 0.0), 2_200L))
    }

    @Test
    fun autonomousWithGoOnAloneStandsWhenBlindAndEmergencyStopsAfter10Seconds() {
        val control = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        control.onSessionEstablished("r1", 0L)
        control.onMessage("r1", RemoteMessage.SetMode(ControlMode.AUTONOMOUS), 0L)

        assertEquals(ControlIntent.Stand, control.tick(1_000L, canDriveAlone = false, hasGoal = true))
        assertEquals(ControlIntent.Stand, control.tick(11_000L, canDriveAlone = false, hasGoal = true))
        val stopped = control.tick(11_001L, canDriveAlone = true, hasGoal = true) as ControlIntent.EmergencyStop
        assertTrue(control.snapshot(11_001L).isStopped)
        assertEquals(stopped, control.tick(15_000L, canDriveAlone = true, hasGoal = true))
    }

    @Test
    fun watcherEmergencyStopWhileAlreadyStoppedByDriverGetsNewStopId() {
        val control = RemoteControl()
        control.onSessionEstablished("driver", 0L)
        control.onSessionEstablished("watcher", 10L)

        val driverStop = control.onMessage("driver", RemoteMessage.EmergencyStop, 20L) as ControlIntent.EmergencyStop
        val watcherStop = control.onMessage("watcher", RemoteMessage.EmergencyStop, 30L) as ControlIntent.EmergencyStop
        assertNotEquals(driverStop.stopId, watcherStop.stopId)

        assertEquals(watcherStop, control.onMessage("driver", RemoteMessage.ClearEmergencyStop(driverStop.stopId), 40L))
        assertEquals(ControlIntent.Stand, control.onMessage("driver", RemoteMessage.ClearEmergencyStop(watcherStop.stopId), 50L))
    }

    @Test
    fun noHandOverWithoutFreshTickEvenIfLastTickCouldDriveAlone() {
        val aliveReturn = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        aliveReturn.onSessionEstablished("r1", 0L)
        assertEquals(ControlIntent.Stand, aliveReturn.tick(0L, canDriveAlone = true, hasGoal = true))
        assertEquals(ControlIntent.Stand, aliveReturn.onMessage("r1", RemoteMessage.Alive, 5_000L))
        assertEquals(ControlMode.MANUAL, aliveReturn.snapshot(5_000L).mode)

        val driveReturn = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        driveReturn.onSessionEstablished("r1", 0L)
        assertEquals(ControlIntent.Stand, driveReturn.tick(0L, canDriveAlone = true, hasGoal = true))
        assertEquals(ControlIntent.Stand, driveReturn.onMessage("r1", RemoteMessage.Drive(0.5, 0.0), 5_000L))
        assertEquals(ControlMode.MANUAL, driveReturn.snapshot(5_000L).mode)

        val statusCheck = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        statusCheck.onSessionEstablished("r1", 0L)
        assertEquals(ControlIntent.Stand, statusCheck.tick(0L, canDriveAlone = true, hasGoal = true))
        val status = statusCheck.status(5_000L)
        assertEquals(ControlMode.MANUAL, status.mode)
        assertFalse(status.isStopped)

        val snapshotCheck = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        snapshotCheck.onSessionEstablished("r1", 0L)
        assertEquals(ControlIntent.Stand, snapshotCheck.tick(0L, canDriveAlone = true, hasGoal = true))
        val snap = snapshotCheck.snapshot(5_000L)
        assertEquals(ControlMode.MANUAL, snap.mode)
        assertTrue(snap.linkLost)
        assertEquals(ControlIntent.Stand, snap.intent)

        val reconnectCheck = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        reconnectCheck.onSessionEstablished("r1", 0L)
        assertEquals(ControlIntent.Stand, reconnectCheck.tick(0L, canDriveAlone = true, hasGoal = true))
        assertTrue(reconnectCheck.onSessionEstablished("r1", 5_000L))
        assertEquals(ControlMode.MANUAL, reconnectCheck.snapshot(5_000L).mode)
        assertEquals(ControlIntent.Stand, reconnectCheck.snapshot(5_000L).intent)

        // Already AUTONOMOUS without a fresh tick after loss must also Stand rather than trust old canDriveAlone.
        val autoCheck = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        autoCheck.onSessionEstablished("r1", 0L)
        autoCheck.onMessage("r1", RemoteMessage.SetMode(ControlMode.AUTONOMOUS), 0L)
        assertEquals(ControlIntent.Autonomous, autoCheck.tick(0L, canDriveAlone = true, hasGoal = true))
        assertEquals(ControlIntent.Stand, autoCheck.snapshot(5_000L).intent)
        assertEquals(ControlMode.AUTONOMOUS, autoCheck.status(5_000L).mode)
    }

    @Test
    fun nonZeroDriveIsIgnoredUntilZeroAfterEveryInterruption() {
        val control = RemoteControl(LinkLossPolicy.GO_ON_ALONE)

        // New session.
        assertTrue(control.onSessionEstablished("r1", 0L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.5, 0.0), 10L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 20L))
        assertEquals(ControlIntent.Drive(0.5, 0.0), control.onMessage("r1", RemoteMessage.Drive(0.5, 0.0), 30L))

        // Link loss (under GO_ON_ALONE, before hand-over).
        assertEquals(ControlIntent.Stand, control.tick(1_030L, canDriveAlone = true, hasGoal = false))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.5, 0.0), 1_100L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 1_120L))
        assertEquals(ControlIntent.Drive(0.4, 0.0), control.onMessage("r1", RemoteMessage.Drive(0.4, 0.0), 1_140L))

        // SetMode(MANUAL).
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.SetMode(ControlMode.MANUAL), 1_200L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.4, 0.0), 1_220L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 1_240L))
        assertEquals(ControlIntent.Drive(0.3, 0.0), control.onMessage("r1", RemoteMessage.Drive(0.3, 0.0), 1_260L))

        // Emergency stop + Clear (a zero while stopped must not satisfy the post-clear requirement).
        val stop = control.onMessage("r1", RemoteMessage.EmergencyStop, 1_300L) as ControlIntent.EmergencyStop
        assertEquals(stop, control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 1_320L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.ClearEmergencyStop(stop.stopId), 1_340L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.3, 0.0), 1_360L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 1_380L))
        assertEquals(ControlIntent.Drive(0.2, 0.0), control.onMessage("r1", RemoteMessage.Drive(0.2, 0.0), 1_400L))

        // Reconnect / new session for the same remoteId before timeout.
        assertTrue(control.onSessionEstablished("r1", 1_450L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.2, 0.0), 1_460L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 1_470L))
        assertEquals(ControlIntent.Drive(0.2, 0.0), control.onMessage("r1", RemoteMessage.Drive(0.2, 0.0), 1_480L))

        // Change of driver.
        control.onSessionClosed("r1", 1_500L)
        assertTrue(control.onSessionEstablished("r2", 1_520L))
        assertEquals(ControlIntent.Stand, control.onMessage("r2", RemoteMessage.Drive(0.2, 0.0), 1_540L))
        assertEquals(ControlIntent.Stand, control.onMessage("r2", RemoteMessage.Drive(0.0, 0.0), 1_560L))
        assertEquals(ControlIntent.Drive(0.2, 0.0), control.onMessage("r2", RemoteMessage.Drive(0.2, 0.0), 1_580L))
    }

    @Test
    fun setModeAutonomousWithoutGoalDoesNotSendRoverHome() {
        val control = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        control.onSessionEstablished("r1", 0L)
        assertEquals(ControlIntent.Stand, control.tick(0L, canDriveAlone = true, hasGoal = false))

        assertEquals(ControlIntent.Autonomous, control.onMessage("r1", RemoteMessage.SetMode(ControlMode.AUTONOMOUS), 10L))
        assertEquals(ControlIntent.Autonomous, control.tick(20L, canDriveAlone = true, hasGoal = false))
    }

    @Test
    fun clockStepBackDropsDriveAndKeepsTimersRunning() {
        val control = RemoteControl(LinkLossPolicy.STOP)
        assertEquals(ControlIntent.Stand, control.tick(1_000_000L))
        assertTrue(control.onSessionEstablished("r1", 1_000L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 1_000L))
        assertEquals(ControlIntent.Drive(0.5, 0.0), control.onMessage("r1", RemoteMessage.Drive(0.5, 0.0), 1_000L))
        assertEquals(ControlIntent.Drive(0.5, 0.0), control.tick(1_100L))
        assertEquals(ControlIntent.Drive(0.5, 0.0), control.tick(1_599L))
        assertEquals(ControlIntent.Stand, control.tick(1_600L))
        assertEquals(ControlIntent.Stand, control.tick(1_999L))
        assertTrue(control.tick(2_000L) is ControlIntent.EmergencyStop)

        // Stepping back while driving drops the active drive (zero required again) and shifts link-loss base.
        val midDrive = RemoteControl(LinkLossPolicy.STOP)
        midDrive.onSessionEstablished("r1", 10_000L)
        midDrive.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 10_000L)
        assertEquals(ControlIntent.Drive(0.4, 0.0), midDrive.onMessage("r1", RemoteMessage.Drive(0.4, 0.0), 10_000L))
        assertEquals(ControlIntent.Drive(0.4, 0.0), midDrive.tick(10_200L))

        assertEquals(ControlIntent.Stand, midDrive.tick(1_000L))
        assertEquals(ControlIntent.Stand, midDrive.onMessage("r1", RemoteMessage.Drive(0.4, 0.0), 1_100L))
        // After the rejected Drive at 1_100L refreshed the link watchdog, loss comes 1000 ms later.
        assertEquals(ControlIntent.Stand, midDrive.tick(2_099L))
        assertTrue(midDrive.tick(2_100L) is ControlIntent.EmergencyStop)

        // Rebase check without any message after step-back: 200 ms elapsed before jump, 800 ms left.
        val rebase = RemoteControl(LinkLossPolicy.STOP)
        rebase.onSessionEstablished("r1", 10_000L)
        rebase.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 10_000L)
        rebase.onMessage("r1", RemoteMessage.Drive(0.4, 0.0), 10_000L)
        assertEquals(ControlIntent.Drive(0.4, 0.0), rebase.tick(10_200L))
        assertEquals(ControlIntent.Stand, rebase.tick(1_000L))
        assertEquals(ControlIntent.Stand, rebase.tick(1_799L))
        assertTrue(rebase.tick(1_800L) is ControlIntent.EmergencyStop)
    }

    @Test
    fun onRoverClearedOpensInManualStandAndRequiresZeroBeforeDrive() {
        val control = RemoteControl()
        assertTrue(control.onSessionEstablished("r1", 0L))
        control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 10L)
        assertEquals(ControlIntent.Drive(0.5, 0.0), control.onMessage("r1", RemoteMessage.Drive(0.5, 0.0), 20L))

        val stop = control.onRoverEmergencyStop(30L) as ControlIntent.EmergencyStop
        assertTrue(control.snapshot(30L).isStopped)

        assertEquals(ControlIntent.Stand, control.onRoverCleared(40L))
        val snap = control.snapshot(40L)
        assertFalse(snap.isStopped)
        assertEquals(ControlMode.MANUAL, snap.mode)
        assertFalse(snap.linkLost)
        assertEquals("r1", snap.driverId)

        // Old clear for previous stop does nothing; zero is needed before any Drive.
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.ClearEmergencyStop(stop.stopId), 45L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.4, 0.0), 50L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 60L))
        assertEquals(ControlIntent.Drive(0.4, 0.0), control.onMessage("r1", RemoteMessage.Drive(0.4, 0.0), 70L))
    }

    @Test
    fun onRoverClearedAfterLinkLossForgetsOldSessionSoNextSessionStartsAfresh() {
        val control = RemoteControl(LinkLossPolicy.STOP)
        assertTrue(control.onSessionEstablished("r1", 0L))
        control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 0L)
        assertEquals(ControlIntent.Drive(0.5, 0.0), control.onMessage("r1", RemoteMessage.Drive(0.5, 0.0), 0L))

        assertTrue(control.tick(1_000L) is ControlIntent.EmergencyStop)
        assertTrue(control.snapshot(1_000L).linkLost)

        assertEquals(ControlIntent.Stand, control.onRoverCleared(1_500L))
        val cleared = control.snapshot(1_500L)
        assertFalse(cleared.isStopped)
        assertEquals(ControlMode.MANUAL, cleared.mode)
        assertFalse(cleared.linkLost)
        assertEquals(null, cleared.driverId)

        // Stale remote frames are ignored and the old loss does not stop the rover again.
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.5, 0.0), 1_600L))
        assertEquals(ControlIntent.Stand, control.tick(2_000L))
        assertEquals(ControlIntent.Stand, control.tick(5_000L))
        assertEquals(ControlIntent.Stand, control.tick(20_000L))
        assertFalse(control.snapshot(20_000L).isStopped)

        // Next session starts afresh and requires zero before Drive.
        assertTrue(control.onSessionEstablished("r2", 21_000L))
        assertEquals(ControlIntent.Stand, control.onMessage("r2", RemoteMessage.Drive(0.3, 0.0), 21_050L))
        assertEquals(ControlIntent.Stand, control.onMessage("r2", RemoteMessage.Drive(0.0, 0.0), 21_100L))
        assertEquals(ControlIntent.Drive(0.3, 0.0), control.onMessage("r2", RemoteMessage.Drive(0.3, 0.0), 21_150L))

        // Clearing during GO_ON_ALONE link loss also forgets the lost session.
        val goOn = RemoteControl(LinkLossPolicy.GO_ON_ALONE)
        assertTrue(goOn.onSessionEstablished("r1", 0L))
        assertEquals(ControlIntent.HandOverToAutonomous(HandOverTarget.GO_HOME), goOn.tick(4_000L, canDriveAlone = true, hasGoal = false))
        assertEquals(ControlIntent.Stand, goOn.onRoverCleared(4_500L))
        assertEquals(ControlMode.MANUAL, goOn.snapshot(4_500L).mode)
        assertEquals(null, goOn.snapshot(4_500L).driverId)
        assertEquals(ControlIntent.Stand, goOn.tick(20_000L, canDriveAlone = true, hasGoal = false))
        assertFalse(goOn.snapshot(20_000L).isStopped)
    }

    @Test
    fun onRoverModeMatchesSetModeAndBlocksDriveInAutonomous() {
        val control = RemoteControl()
        assertTrue(control.onSessionEstablished("r1", 0L))
        control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 10L)
        assertEquals(ControlIntent.Drive(0.5, 0.0), control.onMessage("r1", RemoteMessage.Drive(0.5, 0.0), 20L))

        assertEquals(ControlIntent.Autonomous, control.onRoverMode(ControlMode.AUTONOMOUS, 50L))
        assertEquals(ControlMode.AUTONOMOUS, control.snapshot(50L).mode)
        assertEquals(ControlIntent.Autonomous, control.onMessage("r1", RemoteMessage.Drive(0.6, 0.0), 60L))

        assertEquals(ControlIntent.Stand, control.onRoverMode(ControlMode.MANUAL, 70L))
        assertEquals(ControlMode.MANUAL, control.snapshot(70L).mode)
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.4, 0.0), 80L))
        assertEquals(ControlIntent.Stand, control.onMessage("r1", RemoteMessage.Drive(0.0, 0.0), 90L))
        assertEquals(ControlIntent.Drive(0.4, 0.0), control.onMessage("r1", RemoteMessage.Drive(0.4, 0.0), 100L))

        // While stopped, onRoverMode(AUTONOMOUS) has no effect.
        val stop = control.onRoverEmergencyStop(110L) as ControlIntent.EmergencyStop
        assertEquals(stop, control.onRoverMode(ControlMode.AUTONOMOUS, 120L))
        assertEquals(ControlMode.MANUAL, control.snapshot(120L).mode)
        assertTrue(control.snapshot(120L).isStopped)
    }
}
