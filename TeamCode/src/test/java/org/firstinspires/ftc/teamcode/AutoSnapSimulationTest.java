package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Utils;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.junit.Test;

import java.util.Collections;
import java.util.Map;

import static org.junit.Assert.*;

/**
 * Closed-loop physics simulation of {@link AutoSnapController} driving the REAL Pedro Pathing 3
 * {@link Follower} and tuned {@link Constants#foresightConfig} across realistic and adversarial
 * field scenarios.
 */
public class AutoSnapSimulationTest {

    private static final PoseFactory PF = PoseFactory.degrees();
    private static final double DT_SEC = 0.01; // 100 Hz TeleOp loop

    /**
     * Simulated FTC mecanum drivetrain + Pinpoint localizer calibrated to Constants.foresightConfig.
     */
    private static final class SimulatedRobot implements Drivetrain, Localizer {
        private static final double MAX_FWD_VEL = Constants.foresightConfig.maxAchievableForwardVelocity.get();
        private static final double MAX_STRAFE_VEL = Constants.foresightConfig.maxAchievableStrafeVelocity.get();
        private static final double MAX_ANGULAR_VEL = 5.5; // rad/s realistic mecanum turn rate
        // Motor response time constant (first-order velocity lag)
        private static final double MOTOR_TAU_SEC = 0.09;

        private double x;
        private double y;
        private double headingRad;
        private double vFwd;
        private double vLeft;
        private double omega;

        private DrivePowers lastPowers = DrivePowers.zero();
        private boolean stopped = false;
        private boolean jammedObstacle = false;
        private boolean pinpointCorruptNaN = false;
        private double stictionDeadband = 0.0;
        private MotionState state;

        SimulatedRobot(Pose startPose) {
            setPose(startPose);
        }

        void setStictionDeadband(double deadband) {
            this.stictionDeadband = deadband;
        }

        void setFieldVelocity(double vx, double vy, double omegaRadSec) {
            double c = Math.cos(headingRad);
            double s = Math.sin(headingRad);
            this.vFwd = vx * c + vy * s;
            this.vLeft = -vx * s + vy * c;
            this.omega = omegaRadSec;
            refreshMotionState();
        }

        void setJammedObstacle(boolean jammed) {
            this.jammedObstacle = jammed;
        }

        void setPinpointCorruptNaN(boolean corrupt) {
            this.pinpointCorruptNaN = corrupt;
            refreshMotionState();
        }

        DrivePowers getLastPowers() {
            return lastPowers;
        }

        boolean wasStopped() {
            return stopped;
        }

        void stepPhysics(double dt) {
            if (jammedObstacle) {
                vFwd = 0.0;
                vLeft = 0.0;
                omega = 0.0;
                refreshMotionState();
                return;
            }

            // Normalize mecanum wheel powers identically to com.pedropathing.revhub.drivetrains.Mecanum
            double[] wheels = computeWheelPowers(lastPowers);
            double maxPower = 1.0;
            for (double w : wheels) {
                maxPower = Math.max(maxPower, Math.abs(w));
            }
            double effFwd = applyStiction(lastPowers.forward() / maxPower);
            double effStrafe = applyStiction(lastPowers.strafe() / maxPower);
            double effTurn = applyStiction(lastPowers.turn() / maxPower);

            double targetVFwd = effFwd * MAX_FWD_VEL;
            double targetVLeft = effStrafe * MAX_STRAFE_VEL;
            double targetOmega = effTurn * MAX_ANGULAR_VEL;

            double alpha = Math.min(1.0, dt / MOTOR_TAU_SEC);
            vFwd += (targetVFwd - vFwd) * alpha;
            vLeft += (targetVLeft - vLeft) * alpha;
            omega += (targetOmega - omega) * alpha;

            double c = Math.cos(headingRad);
            double s = Math.sin(headingRad);
            double vx = vFwd * c - vLeft * s;
            double vy = vFwd * s + vLeft * c;

            x += vx * dt;
            y += vy * dt;
            headingRad = normalizeRad(headingRad + omega * dt);
            refreshMotionState();
        }

        private void refreshMotionState() {
            if (pinpointCorruptNaN) {
                state = MotionState.ofVelocity(
                        new Pose(Double.NaN, Double.NaN, Double.NaN), Velocity.zero());
                return;
            }
            double c = Math.cos(headingRad);
            double s = Math.sin(headingRad);
            double vx = vFwd * c - vLeft * s;
            double vy = vFwd * s + vLeft * c;
            state = MotionState.ofVelocity(new Pose(x, y, headingRad), new Velocity(vx, vy, omega));
        }

        private double applyStiction(double cmd) {
            return Math.abs(cmd) < stictionDeadband ? 0.0 : cmd;
        }

        private static double normalizeRad(double rad) {
            double r = rad % (2.0 * Math.PI);
            if (r < 0) r += 2.0 * Math.PI;
            return r;
        }

        private static double[] computeWheelPowers(DrivePowers powers) {
            double f = powers.forward();
            double s = powers.strafe();
            double t = powers.turn();
            return new double[]{f - s - t, f + s + t, f + s - t, f - s + t};
        }

        @Override
        public void drive(DrivePowers powers, boolean manual) {
            this.lastPowers = powers;
            this.stopped = false;
        }

        @Override
        public double maxScaling(DrivePowers current, DrivePowers delta) {
            double lambda = 1.0;
            double[] cur = computeWheelPowers(current);
            double[] del = computeWheelPowers(delta);
            for (int i = 0; i < 4; i++) {
                double a = cur[i];
                double b = del[i];
                if (Math.abs(b) < 1e-9) continue;
                double t1 = (1.0 - a) / b;
                double t2 = (-1.0 - a) / b;
                if (t1 >= 0.0 && t1 < lambda) lambda = t1;
                if (t2 >= 0.0 && t2 < lambda) lambda = t2;
            }
            return Utils.clamp(lambda, 0.0, 1.0);
        }

        @Override
        public void stop() {
            this.lastPowers = DrivePowers.zero();
            this.stopped = true;
        }

        @Override
        public void stop(boolean brake) {
            stop();
        }

        @Override
        public Map<String, Object> debug() {
            return Collections.emptyMap();
        }

        @Override
        public double interpolateVelocity(double xRadius, double yRadius, double theta) {
            return 1.0 / (Math.abs(Math.cos(theta)) / xRadius + Math.abs(Math.sin(theta)) / yRadius);
        }

        @Override
        public void setPose(Pose pose) {
            this.x = pose.x();
            this.y = pose.y();
            this.headingRad = normalizeRad(pose.heading());
            this.vFwd = 0.0;
            this.vLeft = 0.0;
            this.omega = 0.0;
            refreshMotionState();
        }

        @Override
        public MotionState state() {
            return state;
        }

        @Override
        public void update() {
            // Advance physics by one control loop before Follower reads the new pose.
            stepPhysics(DT_SEC);
        }

        @Override
        public void reset() {
            setPose(Pose.zero());
        }
    }

    private static final class SimResult {
        final Pose finalPose;
        final double posErrorIn;
        final double headingErrorDeg;
        final double maxCrossTrackErrorIn;
        final double elapsedSec;
        final String finalStatus;

        SimResult(Pose finalPose, double posErrorIn, double headingErrorDeg,
                  double maxCrossTrackErrorIn, double elapsedSec, String finalStatus) {
            this.finalPose = finalPose;
            this.posErrorIn = posErrorIn;
            this.headingErrorDeg = headingErrorDeg;
            this.maxCrossTrackErrorIn = maxCrossTrackErrorIn;
            this.elapsedSec = elapsedSec;
            this.finalStatus = finalStatus;
        }
    }

    private static double pointToSegmentDistance(Pose p, Pose a, Pose b) {
        double dx = b.x() - a.x();
        double dy = b.y() - a.y();
        double lenSq = dx * dx + dy * dy;
        if (lenSq < 1e-9) return p.distance(a);
        double t = Math.max(0.0, Math.min(1.0, ((p.x() - a.x()) * dx + (p.y() - a.y()) * dy) / lenSq));
        double projX = a.x() + t * dx;
        double projY = a.y() + t * dy;
        return Math.hypot(p.x() - projX, p.y() - projY);
    }

    private SimResult runSnapSimulation(Pose startPose, double initVx, double initVy, double initOmega,
                                        boolean blueAlliance, AutoSnapController.TargetSlot slot) {
        SimulatedRobot sim = new SimulatedRobot(startPose);
        sim.setFieldVelocity(initVx, initVy, initOmega);
        Follower follower = new Follower(sim, sim, Constants.createAlgorithm());
        AutoSnapController controller = new AutoSnapController();

        long nowMs = 0L;
        boolean started = controller.trigger(follower, follower.pose(), true, true, blueAlliance, slot, nowMs);
        assertTrue("Expected snap to start from " + startPose, started);

        Pose target = AutoSnapController.targetPose(blueAlliance, slot);
        double maxCrossTrack = 0.0;
        int maxSteps = 700; // 7.0 seconds

        for (int step = 1; step <= maxSteps; step++) {
            nowMs = Math.round(step * DT_SEC * 1000.0);
            follower.update(DT_SEC);
            Pose current = follower.pose();
            maxCrossTrack = Math.max(maxCrossTrack, pointToSegmentDistance(current, startPose, target));

            if (controller.checkCompletionAfterUpdate(follower, current, true, nowMs)) {
                follower.manual(0, 0, 0);
                follower.drivetrain.stop();
                double posErr = current.distance(target);
                double hdgErr = Math.abs(AutoSnapController.headingErrorDeg(current, target));
                return new SimResult(current, posErr, hdgErr, maxCrossTrack, step * DT_SEC, controller.getStatus());
            }
        }
        Pose current = follower.pose();
        return new SimResult(current, current.distance(target),
                Math.abs(AutoSnapController.headingErrorDeg(current, target)),
                maxCrossTrack, maxSteps * DT_SEC, controller.getStatus());
    }

    @Test
    public void simulatesAllFourAllianceTargetsFromRealisticFieldPoses() {
        // 1. Red Low from RedAuto park pose (11.9, 121.2, 10.6°) -> (56, 10, 180°)
        SimResult redLowFromAutoEnd = runSnapSimulation(
                PF.of(11.95, 121.20, 10.57), 0, 0, 0, false, AutoSnapController.TargetSlot.LOW_FENCE);
        assertEquals("ARRIVED", redLowFromAutoEnd.finalStatus);
        assertTrue("Red Low pos error too high: " + redLowFromAutoEnd.posErrorIn, redLowFromAutoEnd.posErrorIn < 2.0);
        assertTrue("Red Low hdg error too high: " + redLowFromAutoEnd.headingErrorDeg, redLowFromAutoEnd.headingErrorDeg < 5.0);
        assertTrue("Red Low deviated from straight line: " + redLowFromAutoEnd.maxCrossTrackErrorIn,
                redLowFromAutoEnd.maxCrossTrackErrorIn < 3.5);

        // 2. Red High from mid-field with 180° turn -> (56, 134, 0°)
        SimResult redHigh = runSnapSimulation(
                PF.of(24.0, 90.0, 180.0), 0, 0, 0, false, AutoSnapController.TargetSlot.HIGH_FENCE);
        assertEquals("ARRIVED", redHigh.finalStatus);
        assertTrue("Red High pos error: " + redHigh.posErrorIn, redHigh.posErrorIn < 2.0);
        assertTrue("Red High hdg error: " + redHigh.headingErrorDeg, redHigh.headingErrorDeg < 5.0);

        // 3. Blue Low from BlueAuto end pose (128.4, 26.9, 270°) -> (80, 10, 180°)
        SimResult blueLow = runSnapSimulation(
                PF.of(128.43, 26.88, 270.0), 0, 0, 0, true, AutoSnapController.TargetSlot.LOW_FENCE);
        assertEquals("ARRIVED", blueLow.finalStatus);
        assertTrue("Blue Low pos error: " + blueLow.posErrorIn, blueLow.posErrorIn < 2.0);
        assertTrue("Blue Low hdg error: " + blueLow.headingErrorDeg, blueLow.headingErrorDeg < 5.0);

        // 4. Blue High from (120, 110, 180°) -> (80, 134, 0°)
        SimResult blueHigh = runSnapSimulation(
                PF.of(120.0, 110.0, 180.0), 0, 0, 0, true, AutoSnapController.TargetSlot.HIGH_FENCE);
        assertEquals("ARRIVED", blueHigh.finalStatus);
        assertTrue("Blue High pos error: " + blueHigh.posErrorIn, blueHigh.posErrorIn < 2.0);
        assertTrue("Blue High hdg error: " + blueHigh.headingErrorDeg, blueHigh.headingErrorDeg < 5.0);
    }

    @Test
    public void simulatesShortMoveWith180DegreeTurnAndZeroDistanceInPlaceTurn() {
        // Edge case A: 0.6 in move (just above MIN_LINE_DISTANCE_IN=0.5) with a full 180° turn!
        SimResult shortLine180 = runSnapSimulation(
                PF.of(56.6, 10.0, 0.0), 0, 0, 0, false, AutoSnapController.TargetSlot.LOW_FENCE);
        assertEquals("Short 0.6in + 180° turn status=" + shortLine180.finalStatus
                        + " hdgErr=" + shortLine180.headingErrorDeg + " posErr=" + shortLine180.posErrorIn,
                "ARRIVED", shortLine180.finalStatus);
        assertTrue("Short line 180° final pos error: " + shortLine180.posErrorIn, shortLine180.posErrorIn < 1.5);
        assertTrue("Short line 180° final heading error: " + shortLine180.headingErrorDeg,
                shortLine180.headingErrorDeg < 5.0);

        // Edge case B: 0.0 in distance (pure in-place 180° rotation -> HOLDING_IN_PLACE mode)
        SimResult inPlace180 = runSnapSimulation(
                PF.of(56.0, 10.0, 0.0), 0, 0, 0, false, AutoSnapController.TargetSlot.LOW_FENCE);
        assertEquals("ARRIVED", inPlace180.finalStatus);
        assertTrue("In-place 180° pos error: " + inPlace180.posErrorIn, inPlace180.posErrorIn <= 1.0);
        assertTrue("In-place 180° hdg error: " + inPlace180.headingErrorDeg, inPlace180.headingErrorDeg <= 2.5);

        // Edge case C: 0.2 in distance crossing 360°/0° heading boundary
        SimResult inPlaceWrap = runSnapSimulation(
                PF.of(80.2, 133.9, 190.0), 0, 0, 0, true, AutoSnapController.TargetSlot.HIGH_FENCE);
        assertEquals("ARRIVED", inPlaceWrap.finalStatus);
        assertTrue("In-place wrap pos error: " + inPlaceWrap.posErrorIn, inPlaceWrap.posErrorIn <= 1.0);
        assertTrue("In-place wrap hdg error: " + inPlaceWrap.headingErrorDeg, inPlaceWrap.headingErrorDeg <= 2.5);
    }

    @Test
    public void simulatesHighInitialVelocityInWrongDirection() {
        // Triggered while driving 45 in/s AWAY from Red Low (56, 10)
        SimResult movingEntry = runSnapSimulation(
                PF.of(30.0, 40.0, 45.0), -35.0, 30.0, 2.0, false, AutoSnapController.TargetSlot.LOW_FENCE);
        assertEquals("ARRIVED", movingEntry.finalStatus);
        assertTrue("Moving entry pos error: " + movingEntry.posErrorIn, movingEntry.posErrorIn < 2.0);
        assertTrue("Moving entry hdg error: " + movingEntry.headingErrorDeg, movingEntry.headingErrorDeg < 5.0);
    }

    @Test
    public void simulatesMidSnapRetargetingAndStickOverrideAndPinpointLossAndObstacleTimeout() {
        // 1. Mid-snap retargeting (Red Low -> switch halfway to Red High)
        SimulatedRobot sim = new SimulatedRobot(PF.of(20.0, 72.0, 90.0));
        Follower follower = new Follower(sim, sim, Constants.createAlgorithm());
        AutoSnapController controller = new AutoSnapController();

        assertTrue(controller.trigger(follower, follower.pose(), true, true, false,
                AutoSnapController.TargetSlot.LOW_FENCE, 0L));
        for (int i = 1; i <= 50; i++) {
            follower.update(DT_SEC);
            assertFalse(controller.checkCompletionAfterUpdate(follower, follower.pose(), true, i * 10L));
        }
        // Switch mid-flight to HIGH_FENCE!
        assertTrue(controller.trigger(follower, follower.pose(), true, true, false,
                AutoSnapController.TargetSlot.HIGH_FENCE, 500L));
        boolean arrived = false;
        for (int i = 51; i <= 650; i++) {
            follower.update(DT_SEC);
            if (controller.checkCompletionAfterUpdate(follower, follower.pose(), true, i * 10L)) {
                follower.manual(0, 0, 0);
                follower.drivetrain.stop();
                arrived = true;
                break;
            }
        }
        assertTrue("Retargeted snap should arrive", arrived);
        assertEquals("ARRIVED", controller.getStatus());
        Pose redHigh = AutoSnapController.targetPose(false, AutoSnapController.TargetSlot.HIGH_FENCE);
        assertTrue(follower.pose().distance(redHigh) < 2.0);
        assertTrue(Math.abs(AutoSnapController.headingErrorDeg(follower.pose(), redHigh)) < 5.0);

        // 2. Pinpoint NaN / disconnect mid-snap stops drivetrain immediately on the same tick
        SimulatedRobot simNaN = new SimulatedRobot(PF.of(20.0, 72.0, 90.0));
        Follower followerNaN = new Follower(simNaN, simNaN, Constants.createAlgorithm());
        AutoSnapController ctrlNaN = new AutoSnapController();
        assertTrue(ctrlNaN.trigger(followerNaN, followerNaN.pose(), true, true, false,
                AutoSnapController.TargetSlot.LOW_FENCE, 0L));
        followerNaN.update(DT_SEC);
        simNaN.setPinpointCorruptNaN(true);
        assertTrue(ctrlNaN.checkCompletionAfterUpdate(followerNaN, followerNaN.pose(), false, 20L));
        followerNaN.manual(0, 0, 0);
        followerNaN.drivetrain.stop();
        assertTrue(simNaN.wasStopped());
        assertEquals(0.0, simNaN.getLastPowers().forward(), 1e-9);
        assertEquals(0.0, simNaN.getLastPowers().strafe(), 1e-9);
        assertEquals(0.0, simNaN.getLastPowers().turn(), 1e-9);

        // 3. Physically jammed obstacle triggers timeout and stops drivetrain cleanly
        SimulatedRobot simJam = new SimulatedRobot(PF.of(20.0, 72.0, 90.0));
        simJam.setJammedObstacle(true);
        Follower followerJam = new Follower(simJam, simJam, Constants.createAlgorithm());
        AutoSnapController ctrlJam = new AutoSnapController();
        assertTrue(ctrlJam.trigger(followerJam, followerJam.pose(), true, true, false,
                AutoSnapController.TargetSlot.LOW_FENCE, 0L));
        boolean timedOut = false;
        for (int i = 1; i <= 650; i++) {
            followerJam.update(DT_SEC);
            if (ctrlJam.checkCompletionAfterUpdate(followerJam, followerJam.pose(), true, i * 10L)) {
                followerJam.manual(0, 0, 0);
                followerJam.drivetrain.stop();
                timedOut = true;
                break;
            }
        }
        assertTrue("Jammed robot must time out cleanly", timedOut);
        assertEquals("TIMED OUT", ctrlJam.getStatus());
        assertTrue(simJam.wasStopped());
    }

    @Test
    public void simulatesRealisticCarpetStictionAndMaxCrossFieldSnap() {
        // 1. Realistic FTC tile stiction (10% motor deadband) must still settle & arrive well under 6s
        Pose start = PF.of(24.0, 50.0, 45.0);
        SimulatedRobot sim = new SimulatedRobot(start);
        sim.setStictionDeadband(0.10);
        Follower follower = new Follower(sim, sim, Constants.createAlgorithm());
        AutoSnapController controller = new AutoSnapController();

        assertTrue(controller.trigger(follower, follower.pose(), true, true, false,
                AutoSnapController.TargetSlot.LOW_FENCE, 0L));
        boolean arrived = false;
        double elapsedSec = 0.0;
        for (int i = 1; i <= 600; i++) {
            follower.update(DT_SEC);
            if (controller.checkCompletionAfterUpdate(follower, follower.pose(), true, i * 10L)) {
                follower.manual(0, 0, 0);
                follower.drivetrain.stop();
                arrived = true;
                elapsedSec = i * DT_SEC;
                break;
            }
        }
        assertTrue("Stiction snap should settle and arrive without timing out", arrived);
        assertEquals("ARRIVED", controller.getStatus());
        assertTrue("Should arrive well before timeout, took " + elapsedSec + "s", elapsedSec < 4.0);
        Pose redLow = AutoSnapController.targetPose(false, AutoSnapController.TargetSlot.LOW_FENCE);
        assertTrue("Final pos error under stiction: " + follower.pose().distance(redLow),
                follower.pose().distance(redLow) <= AutoSnapController.IN_PLACE_POS_TOLERANCE_IN);
        assertTrue("Final hdg error under stiction: " + Math.abs(AutoSnapController.headingErrorDeg(follower.pose(), redLow)),
                Math.abs(AutoSnapController.headingErrorDeg(follower.pose(), redLow))
                        <= AutoSnapController.IN_PLACE_HEADING_TOLERANCE_DEG);

        // 2. Worst-case cross-field diagonal (~145 in) completes well within SNAP_TIMEOUT_MS
        SimResult crossField = runSnapSimulation(
                PF.of(8.0, 136.0, 45.0), 0, 0, 0, true, AutoSnapController.TargetSlot.LOW_FENCE);
        assertEquals("ARRIVED", crossField.finalStatus);
        assertTrue("Cross-field time=" + crossField.elapsedSec + "s", crossField.elapsedSec < 5.5);
        assertTrue("Cross-field pos error=" + crossField.posErrorIn, crossField.posErrorIn < 2.0);
    }

    @Test
    public void simulatesUpdatedRedAndBlueAutoArcsClearOfHiveSupportBeams() {
        // RedAuto updated shootStack1Path: (7.96, 7.92, 180°) -> ctrl (13.0, 72.0) -> (35.09, 118.69, 90°)
        Pose redStart = PF.of(7.9614, 7.9206, 180);
        Pose redCtrl = PF.of(13.0, 72.0, 0);
        Pose redEnd = PF.of(35.0893, 118.6857, 90);
        Path redArc = Paths.curve(redStart, redCtrl, redEnd).linear(redStart, redEnd);

        SimulatedRobot redSim = new SimulatedRobot(redStart);
        Follower redFollower = new Follower(redSim, redSim, Constants.createAlgorithm());
        redFollower.follow(redArc);

        double redMaxXInHiveBand = 0.0;
        double redMinX = Double.POSITIVE_INFINITY;
        double redFinishSec = -1.0;
        for (int i = 1; i <= 600; i++) {
            redFollower.update(DT_SEC);
            Pose p = redFollower.pose();
            redMinX = Math.min(redMinX, p.x());
            if (p.y() >= 45.0 && p.y() <= 99.0) {
                redMaxXInHiveBand = Math.max(redMaxXInHiveBand, p.x());
            }
            if (!redFollower.isBusy()) {
                redFinishSec = i * DT_SEC;
                break;
            }
        }
        assertTrue("Red auto arc should finish within PATH_TIMEOUT_MS, got " + redFinishSec,
                redFinishSec > 0 && redFinishSec < 5.5);
        assertTrue("Red auto arc clipped hive beam zone: maxX=" + redMaxXInHiveBand,
                redMaxXInHiveBand < 29.0);
        assertTrue("Red auto arc too close to left wall: minX=" + redMinX, redMinX > 7.5);
        assertTrue("Red auto arc final error=" + redFollower.pose().distance(redEnd),
                redFollower.pose().distance(redEnd) < 2.0);

        // BlueAuto updated shootStack1Path: (132.85, 134.90, 0°) -> ctrl (131.0, 72.0) -> (117.42, 24.44, 270°)
        Pose blueStart = PF.of(132.8521, 134.9032, 0);
        Pose blueCtrl = PF.of(131.0, 72.0, 0);
        Pose blueEnd = PF.of(117.4221, 24.4405, 270);
        Path blueArc = Paths.curve(blueStart, blueCtrl, blueEnd).linear(blueStart, blueEnd);

        SimulatedRobot blueSim = new SimulatedRobot(blueStart);
        Follower blueFollower = new Follower(blueSim, blueSim, Constants.createAlgorithm());
        blueFollower.follow(blueArc);

        double blueMinXInHiveBand = Double.POSITIVE_INFINITY;
        double blueMaxX = 0.0;
        double blueFinishSec = -1.0;
        for (int i = 1; i <= 600; i++) {
            blueFollower.update(DT_SEC);
            Pose p = blueFollower.pose();
            blueMaxX = Math.max(blueMaxX, p.x());
            if (p.y() >= 45.0 && p.y() <= 99.0) {
                blueMinXInHiveBand = Math.min(blueMinXInHiveBand, p.x());
            }
            if (!blueFollower.isBusy()) {
                blueFinishSec = i * DT_SEC;
                break;
            }
        }
        assertTrue("Blue auto arc should finish within PATH_TIMEOUT_MS, got " + blueFinishSec,
                blueFinishSec > 0 && blueFinishSec < 5.5);
        assertTrue("Blue auto arc clipped hive beam zone: minX=" + blueMinXInHiveBand,
                blueMinXInHiveBand > 115.0);
        assertTrue("Blue auto arc too close to right wall: maxX=" + blueMaxX, blueMaxX < 136.5);
        assertTrue("Blue auto arc final error=" + blueFollower.pose().distance(blueEnd),
                blueFollower.pose().distance(blueEnd) < 2.0);
    }
}
