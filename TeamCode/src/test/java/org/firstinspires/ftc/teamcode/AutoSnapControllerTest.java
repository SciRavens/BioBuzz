package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.junit.Test;

import static org.junit.Assert.*;

/** Unit tests for alliance-aware auto-snap target poses, straight paths, and state transitions. */
public class AutoSnapControllerTest {

    private static final PoseFactory PF = PoseFactory.degrees();
    private static final double EPS = 1e-6;

    private static final class FakeDriveBackend implements AutoSnapController.DriveBackend {
        int followCalls;
        int holdCalls;
        Path lastPath;
        Pose lastHoldPose;
        boolean busy;

        @Override
        public void follow(Path path) {
            followCalls++;
            lastPath = path;
            busy = true;
        }

        @Override
        public void hold(Pose pose) {
            holdCalls++;
            lastHoldPose = pose;
        }

        @Override
        public boolean isBusy() {
            return busy;
        }
    }

    @Test
    public void targetPosesMatchRedAndBlueCoordinatesAndMidlineHeadingRule() {
        Pose redLow = AutoSnapController.targetPose(false, AutoSnapController.TargetSlot.LOW_FENCE);
        assertEquals(56.0, redLow.x(), EPS);
        assertEquals(10.0, redLow.y(), EPS);
        assertEquals(180.0, Math.toDegrees(redLow.heading()), EPS);

        Pose redHigh = AutoSnapController.targetPose(false, AutoSnapController.TargetSlot.HIGH_FENCE);
        assertEquals(56.0, redHigh.x(), EPS);
        assertEquals(134.0, redHigh.y(), EPS);
        assertEquals(0.0, Math.toDegrees(redHigh.heading()), EPS);

        Pose blueLow = AutoSnapController.targetPose(true, AutoSnapController.TargetSlot.LOW_FENCE);
        assertEquals(80.0, blueLow.x(), EPS);
        assertEquals(10.0, blueLow.y(), EPS);
        assertEquals(180.0, Math.toDegrees(blueLow.heading()), EPS);

        Pose blueHigh = AutoSnapController.targetPose(true, AutoSnapController.TargetSlot.HIGH_FENCE);
        assertEquals(80.0, blueHigh.x(), EPS);
        assertEquals(134.0, blueHigh.y(), EPS);
        assertEquals(0.0, Math.toDegrees(blueHigh.heading()), EPS);

        assertEquals(180.0, AutoSnapController.headingDegForY(71.9), EPS);
        assertEquals(0.0, AutoSnapController.headingDegForY(72.0), EPS);
        assertEquals(0.0, AutoSnapController.headingDegForY(134.0), EPS);
    }

    @Test
    public void standaloneStartPosesAreAllianceAware() {
        Pose redStart = AutoSnapController.standaloneStartPose(false);
        assertEquals(56.0, redStart.x(), EPS);
        assertEquals(8.0, redStart.y(), EPS);
        assertEquals(180.0, Math.toDegrees(redStart.heading()), EPS);

        Pose blueStart = AutoSnapController.standaloneStartPose(true);
        assertEquals(86.7518, blueStart.x(), EPS);
        assertEquals(133.6181, blueStart.y(), EPS);
        assertEquals(0.0, Math.toDegrees(blueStart.heading()), EPS);
    }

    @Test
    public void buildStraightPathTravelsInALineAndTurnsLinearlyToTargetHeading() {
        Pose start = PF.of(20.0, 50.0, 90.0);
        Pose target = AutoSnapController.targetPose(false, AutoSnapController.TargetSlot.LOW_FENCE);

        Path path = AutoSnapController.buildStraightPath(start, target);

        Pose atStart = path.get(0.0);
        Pose atMid = path.get(0.5);
        Pose atEnd = path.get(1.0);

        assertEquals(20.0, atStart.x(), EPS);
        assertEquals(50.0, atStart.y(), EPS);
        assertEquals(38.0, atMid.x(), EPS);
        assertEquals(30.0, atMid.y(), EPS);
        assertEquals(56.0, atEnd.x(), EPS);
        assertEquals(10.0, atEnd.y(), EPS);

        assertEquals(90.0, Math.toDegrees(path.heading(0.0)), 1e-3);
        assertEquals(135.0, Math.toDegrees(path.heading(0.5)), 1e-3);
        assertEquals(180.0, Math.toDegrees(path.heading(1.0)), 1e-3);
    }

    @Test
    public void triggerFollowsStraightPathAndCompletesWhenFollowerFinishes() {
        AutoSnapController controller = new AutoSnapController();
        FakeDriveBackend backend = new FakeDriveBackend();
        Pose current = PF.of(100.0, 72.0, 90.0);

        boolean started = controller.trigger(backend, current, true, true, true,
                AutoSnapController.TargetSlot.HIGH_FENCE, 1000L);

        assertTrue(started);
        assertTrue(controller.isActive());
        assertEquals(AutoSnapController.Mode.FOLLOWING, controller.getMode());
        assertEquals(1, backend.followCalls);
        assertEquals(0, backend.holdCalls);
        assertNotNull(backend.lastPath);
        assertEquals(80.0, backend.lastPath.endPose().x(), EPS);
        assertEquals(134.0, backend.lastPath.endPose().y(), EPS);
        assertEquals(0.0, Math.toDegrees(backend.lastPath.endPose().heading()), EPS);

        // Still busy while moving
        assertFalse(controller.checkCompletionAfterUpdate(backend, PF.of(90.0, 100.0, 45.0), true, 2000L));
        assertTrue(controller.isActive());

        // Arrives once follower is no longer busy
        backend.busy = false;
        assertTrue(controller.checkCompletionAfterUpdate(backend, PF.of(80.0, 134.0, 0.0), true, 2500L));
        assertFalse(controller.isActive());
        assertEquals("ARRIVED", controller.getStatus());
    }

    @Test
    public void nearZeroDistanceUsesHoldInsteadOfZeroLengthLine() {
        AutoSnapController controller = new AutoSnapController();
        FakeDriveBackend backend = new FakeDriveBackend();
        // Exact same (x, y) as Red LOW_FENCE, but facing 90° instead of 180°
        Pose current = PF.of(56.0, 10.0, 90.0);

        boolean started = controller.trigger(backend, current, true, true, false,
                AutoSnapController.TargetSlot.LOW_FENCE, 1000L);

        assertTrue(started);
        assertEquals(AutoSnapController.Mode.HOLDING_IN_PLACE, controller.getMode());
        assertEquals(0, backend.followCalls);
        assertEquals(1, backend.holdCalls);
        assertEquals(180.0, Math.toDegrees(backend.lastHoldPose.heading()), EPS);

        // Even if backend.isBusy() is false in HOLD mode, stay active until heading settles
        backend.busy = false;
        assertFalse(controller.checkCompletionAfterUpdate(backend, PF.of(56.0, 10.0, 140.0), true, 1200L));
        assertTrue(controller.isActive());

        // Heading wraps cleanly across -180° / +180° boundary
        assertTrue(controller.checkCompletionAfterUpdate(backend, PF.of(56.2, 10.1, -179.0), true, 1500L));
        assertFalse(controller.isActive());
        assertEquals("ARRIVED", controller.getStatus());
    }

    @Test
    public void alreadyAtTargetDoesNotStartSnap() {
        AutoSnapController controller = new AutoSnapController();
        FakeDriveBackend backend = new FakeDriveBackend();
        // Wrapped heading 359° is within 1° of 0°
        Pose current = PF.of(80.3, 133.7, 359.0);

        boolean started = controller.trigger(backend, current, true, true, true,
                AutoSnapController.TargetSlot.HIGH_FENCE, 1000L);

        assertFalse(started);
        assertFalse(controller.isActive());
        assertEquals(0, backend.followCalls);
        assertEquals(0, backend.holdCalls);
    }

    @Test
    public void sameButtonCancelsAndOtherButtonRetargets() {
        AutoSnapController controller = new AutoSnapController();
        FakeDriveBackend backend = new FakeDriveBackend();
        Pose current = PF.of(30.0, 72.0, 90.0);

        assertTrue(controller.trigger(backend, current, true, true, false,
                AutoSnapController.TargetSlot.LOW_FENCE, 1000L));
        assertEquals(AutoSnapController.TargetSlot.LOW_FENCE, controller.getActiveSlot());

        // Pressing the OTHER button switches immediately to HIGH_FENCE
        assertTrue(controller.trigger(backend, current, true, true, false,
                AutoSnapController.TargetSlot.HIGH_FENCE, 1100L));
        assertEquals(AutoSnapController.TargetSlot.HIGH_FENCE, controller.getActiveSlot());
        assertEquals(2, backend.followCalls);
        assertEquals(134.0, backend.lastPath.endPose().y(), EPS);

        // Pressing the SAME button cancels
        assertFalse(controller.trigger(backend, current, true, true, false,
                AutoSnapController.TargetSlot.HIGH_FENCE, 1200L));
        assertFalse(controller.isActive());
        assertEquals("CANCELED (BUTTON)", controller.getStatus());
    }

    @Test
    public void blocksWhenFieldPoseMissingOrPinpointNotReadyAndCancelsOnLossOrTimeout() {
        AutoSnapController controller = new AutoSnapController();
        FakeDriveBackend backend = new FakeDriveBackend();
        Pose current = PF.of(40.0, 72.0, 0.0);

        assertFalse(controller.trigger(backend, current, true, false, false,
                AutoSnapController.TargetSlot.LOW_FENCE, 1000L));
        assertFalse(controller.isActive());
        assertTrue(controller.getStatus().contains("NO FIELD POSE"));

        assertFalse(controller.trigger(backend, current, false, true, false,
                AutoSnapController.TargetSlot.LOW_FENCE, 1000L));
        assertFalse(controller.isActive());
        assertTrue(controller.getStatus().contains("PINPOINT NOT READY"));

        // Pinpoint loss mid-snap cancels immediately
        assertTrue(controller.trigger(backend, current, true, true, false,
                AutoSnapController.TargetSlot.LOW_FENCE, 1000L));
        assertTrue(controller.checkCompletionAfterUpdate(backend, current, false, 1500L));
        assertFalse(controller.isActive());
        assertTrue(controller.getStatus().contains("PINPOINT LOST"));

        // Safety timeout cancels after SNAP_TIMEOUT_MS
        assertTrue(controller.trigger(backend, current, true, true, false,
                AutoSnapController.TargetSlot.LOW_FENCE, 2000L));
        assertFalse(controller.checkCompletionAfterUpdate(backend, current, true, 7999L));
        assertTrue(controller.checkCompletionAfterUpdate(backend, current, true, 8000L));
        assertFalse(controller.isActive());
        assertEquals("TIMED OUT", controller.getStatus());
    }
}
