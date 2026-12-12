package org.firstinspires.ftc.teamcode.pedroPathing;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.HiveStatusChecker;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.TurretTracker;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Blue Competition Autonomous (144x144 field, bottom-left = (0,0), midline X = 72" — exact 180° mirror of Red):
 * <ol>
 *   <li>Starts on the Blue half (X &gt;= 72) at (88, 135, 270°), tracks the Blue-side AprilTag
 *       (Pipeline 3), and shoots the 4 preloaded pollen into the Blue Hive.</li>
 *   <li>Turns left (0°) and sweeps into the robot's left corner (106, 132) -&gt; (132, 132)
 *       with the intake running to collect the 4 wall pollen.</li>
 *   <li>Repositions to (102, 124, 270°) facing back at the Blue Hive and checks whether the hive
 *       is still up via {@link HiveStatusChecker}:
 *       <ul>
 *         <li><b>Hive UP (AprilTag still tracked):</b> Stays on the Blue half and shoots the
 *             new 4 pollen into the Blue Hive.</li>
 *         <li><b>Hive DOWN (AprilTag not detected):</b> Crosses the midline (X &lt; 72") to
 *             (52, 120, 270°). Crossing X = 72" automatically switches Limelight to the Red-side
 *             AprilTag pipeline (Pipeline 2), and shoots into the Red Hive.</li>
 *       </ul>
 *   </li>
 * </ol>
 */
@Autonomous(name = "Blue Auto", group = "Competition", preselectTeleOp = "TurretTrackerTeleop")
public class BlueAuto extends OpMode {

    private static final PoseFactory PF = PoseFactory.degrees();
    private static final String ALLIANCE = "BLUE";

    private static final int SHOOT_RPM = 1475;
    private static final double RPM_READY_TOLERANCE = 75.0;
    private static final double AIM_TIMEOUT_MS = 1600.0;
    private static final double SPINUP_TIMEOUT_MS = 2800.0;
    private static final double FEED_TIME_MS = 2600.0;
    private static final double INTAKE_SETTLE_MS = 450.0;
    private static final double PATH_TIMEOUT_MS = 5000.0;

    private static final double FLOWER_UP_POSITION = 0.1;

    // Field poses (inches, degrees; bottom-left = (0,0), midline X = 72" — 180° mirror of RedAuto)
    private final Pose startPose          = PF.of(88, 135, 270); // Blue half, facing Blue Hive
    private final Pose alignIntakePose    = PF.of(106, 132, 0);  // Cleared off top wall, facing left corner
    private final Pose endIntakePose      = PF.of(132, 132, 0);  // Sweep left-corner pollen
    private final Pose lookAtOwnHivePose  = PF.of(102, 124, 270);// Look back at Blue Hive to check if it tipped
    private final Pose transitMidPose     = PF.of(80, 124, 180); // Pull out along open top lane toward midline
    private final Pose otherHalfShootPose = PF.of(52, 120, 270); // Red half (X < 72), facing Red Hive

    private enum State {
        SPINUP_PRELOAD,
        SHOOT_PRELOAD,
        ALIGN_FOR_POLLEN,
        INTAKE_CORNER_POLLEN,
        INTAKE_SETTLE,
        LOOK_AT_OWN_HIVE,
        CHECK_HIVE_STATUS,
        SPINUP_SAME_HIVE,
        SHOOT_SAME_HIVE,
        DRIVE_TO_MIDLINE,
        DRIVE_OTHER_HALF,
        SPINUP_OTHER_HIVE,
        SHOOT_OTHER_HIVE,
        DONE
    }

    private Robot robot;
    private TurretTracker tracker;
    private HiveStatusChecker hiveChecker;
    private Follower follower;
    private Servo flowerServo;
    private Timer stateTimer;
    private State state = State.SPINUP_PRELOAD;

    private Path alignPath()     { return line(startPose, alignIntakePose).linear(startPose, alignIntakePose); }
    private Path intakePath()    { return line(alignIntakePose, endIntakePose).linear(alignIntakePose, endIntakePose); }
    private Path lookOwnPath()   { return line(endIntakePose, lookAtOwnHivePose).linear(endIntakePose, lookAtOwnHivePose); }
    private Path transitPath()   { return line(lookAtOwnHivePose, transitMidPose).linear(lookAtOwnHivePose, transitMidPose); }
    private Path otherHalfPath() { return line(transitMidPose, otherHalfShootPose).linear(transitMidPose, otherHalfShootPose); }

    @Override
    public void init() {
        Robot.updateAlliance(ALLIANCE);
        stateTimer = new Timer();
        hiveChecker = new HiveStatusChecker();
        robot = new Robot(hardwareMap, telemetry);
        tracker = new TurretTracker(robot);
        tracker.setAlliance(ALLIANCE);
        tracker.setAutoFieldHalfSwitchEnabled(true);
        tracker.start();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        robot.gate.close();
        try {
            flowerServo = hardwareMap.get(Servo.class, "flowerServo");
            flowerServo.setPosition(FLOWER_UP_POSITION);
        } catch (Exception e) {
            flowerServo = null;
        }

        telemetry.addLine("Blue Auto Initialized (Preload -> Corner -> Check Hive -> Same or Other Half)");
        telemetry.addData("Auto Field-Half Pipeline", "ON (Start=%s Pipe %d)",
                tracker.getActiveFieldHalf(), tracker.getPipelineIndex());
        telemetry.update();
    }

    @Override
    public void start() {
        tracker.setAlliance(ALLIANCE);
        tracker.setAutoFieldHalfSwitchEnabled(true);
        tracker.resetControllerState();
        hiveChecker.reset();
        setState(State.SPINUP_PRELOAD);
    }

    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.pose();
        Robot.lastKnownPose = pose;

        updateStateMachine(pose);

        telemetry.addData("State", "%s (%.0f ms)", state, stateTimer.milliseconds());
        telemetry.addData("Hive Check", "%s (seen=%d/%d frames)",
                hiveChecker.getLastStatus(),
                hiveChecker.getDetectedFrames(),
                hiveChecker.getMinDetectedFrames());
        telemetry.addData("Pose", "(%.1f, %.1f) @ %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Shooter RPM", "target=%d | actual=%.1f",
                robot.shooter.getCurrentRPM(), robot.shooter.getVelocity());
        tracker.addTelemetry(telemetry);
        telemetry.update();
    }

    private void updateStateMachine(Pose pose) {
        double elapsed = stateTimer.milliseconds();
        double robotX = pose.x();

        switch (state) {
            case SPINUP_PRELOAD:
                robot.gate.close();
                robot.shooter.setRPM(SHOOT_RPM);
                tracker.update(true, false, 0.0, robotX);

                if (isReadyToShoot(elapsed)) {
                    robot.gate.open();
                    robot.intake.feedBalls();
                    setState(State.SHOOT_PRELOAD);
                }
                break;

            case SHOOT_PRELOAD:
                robot.shooter.setRPM(SHOOT_RPM);
                robot.gate.open();
                robot.intake.feedBalls();
                tracker.update(true, false, 0.0, robotX);

                if (elapsed >= FEED_TIME_MS) {
                    robot.intake.stopFeeding();
                    robot.gate.close();
                    robot.shooter.stopShoot();
                    robot.turret.stop();
                    follower.follow(alignPath());
                    setState(State.ALIGN_FOR_POLLEN);
                }
                break;

            case ALIGN_FOR_POLLEN:
                tracker.update(false, false, 0.0, robotX);
                if (!follower.isBusy() || elapsed >= PATH_TIMEOUT_MS) {
                    robot.intake.startIntake();
                    follower.follow(intakePath());
                    setState(State.INTAKE_CORNER_POLLEN);
                }
                break;

            case INTAKE_CORNER_POLLEN:
                robot.intake.startIntake();
                tracker.update(false, false, 0.0, robotX);
                if (!follower.isBusy() || elapsed >= PATH_TIMEOUT_MS) {
                    setState(State.INTAKE_SETTLE);
                }
                break;

            case INTAKE_SETTLE:
                robot.intake.startIntake();
                tracker.update(false, false, 0.0, robotX);
                if (elapsed >= INTAKE_SETTLE_MS) {
                    robot.intake.stopIntake();
                    if (tracker.isEncoderConnected()) {
                        tracker.requestReturnToZero();
                    }
                    follower.follow(lookOwnPath());
                    setState(State.LOOK_AT_OWN_HIVE);
                }
                break;

            case LOOK_AT_OWN_HIVE:
                // Re-center turret while turning back to face our original hive
                tracker.update(false, false, 0.0, robotX);
                if (!follower.isBusy() || elapsed >= PATH_TIMEOUT_MS) {
                    tracker.cancelReturnToZero();
                    tracker.resetControllerState();
                    hiveChecker.reset();
                    setState(State.CHECK_HIVE_STATUS);
                }
                break;

            case CHECK_HIVE_STATUS:
                // Poll Limelight on Blue half (Pipeline 3) to check if the Blue Hive is still up
                tracker.update(true, false, 0.0, robotX);
                HiveStatusChecker.HiveStatus status = hiveChecker.update(tracker.isTargetVisible(), elapsed);
                if (status == HiveStatusChecker.HiveStatus.UP) {
                    // Hive did not tip — shoot the newly intaked 4 pollen into this same hive
                    robot.shooter.setRPM(SHOOT_RPM);
                    setState(State.SPINUP_SAME_HIVE);
                } else if (status == HiveStatusChecker.HiveStatus.DOWN) {
                    // Hive is down — cross to the Red half to shoot into the other hive
                    if (tracker.isEncoderConnected()) {
                        tracker.requestReturnToZero();
                    }
                    follower.follow(transitPath());
                    setState(State.DRIVE_TO_MIDLINE);
                }
                break;

            case SPINUP_SAME_HIVE:
                robot.gate.close();
                robot.shooter.setRPM(SHOOT_RPM);
                tracker.update(true, false, 0.0, robotX);

                if (isReadyToShoot(elapsed)) {
                    robot.gate.open();
                    robot.intake.feedBalls();
                    setState(State.SHOOT_SAME_HIVE);
                }
                break;

            case SHOOT_SAME_HIVE:
                robot.shooter.setRPM(SHOOT_RPM);
                robot.gate.open();
                robot.intake.feedBalls();
                tracker.update(true, false, 0.0, robotX);

                if (elapsed >= FEED_TIME_MS) {
                    robot.intake.stopFeeding();
                    robot.gate.close();
                    robot.shooter.stopShoot();
                    robot.turret.stop();
                    setState(State.DONE);
                }
                break;

            case DRIVE_TO_MIDLINE:
                tracker.update(false, false, 0.0, robotX);
                if (!follower.isBusy() || elapsed >= PATH_TIMEOUT_MS) {
                    robot.shooter.setRPM(SHOOT_RPM); // pre-spin while crossing to the Red half
                    follower.follow(otherHalfPath());
                    setState(State.DRIVE_OTHER_HALF);
                }
                break;

            case DRIVE_OTHER_HALF:
                robot.shooter.setRPM(SHOOT_RPM);
                // Crossing X = 72" automatically switches Limelight to RED_SIDE (Pipeline 2)
                tracker.update(false, false, 0.0, robotX);
                if (!follower.isBusy() || elapsed >= PATH_TIMEOUT_MS) {
                    tracker.cancelReturnToZero();
                    tracker.resetControllerState();
                    setState(State.SPINUP_OTHER_HIVE);
                }
                break;

            case SPINUP_OTHER_HIVE:
                robot.gate.close();
                robot.shooter.setRPM(SHOOT_RPM);
                tracker.update(true, false, 0.0, robotX);

                if (isReadyToShoot(elapsed)) {
                    robot.gate.open();
                    robot.intake.feedBalls();
                    setState(State.SHOOT_OTHER_HIVE);
                }
                break;

            case SHOOT_OTHER_HIVE:
                robot.shooter.setRPM(SHOOT_RPM);
                robot.gate.open();
                robot.intake.feedBalls();
                tracker.update(true, false, 0.0, robotX);

                if (elapsed >= FEED_TIME_MS) {
                    robot.intake.stopFeeding();
                    robot.gate.close();
                    robot.shooter.stopShoot();
                    robot.turret.stop();
                    setState(State.DONE);
                }
                break;

            case DONE:
                robot.intake.stopIntake();
                robot.gate.close();
                robot.shooter.stopShoot();
                robot.turret.stop();
                break;
        }
    }

    private boolean isReadyToShoot(double elapsedMs) {
        boolean flywheelReady = robot.shooter.getVelocity() >= (SHOOT_RPM - RPM_READY_TOLERANCE);
        boolean aimReady = tracker.isLockedOnTarget() || elapsedMs >= AIM_TIMEOUT_MS;
        return (flywheelReady && aimReady) || elapsedMs >= SPINUP_TIMEOUT_MS;
    }

    private void setState(State next) {
        state = next;
        stateTimer.reset();
    }

    @Override
    public void stop() {
        if (follower != null) Robot.lastKnownPose = follower.pose();
        if (tracker != null) tracker.stop();
        if (robot != null) {
            robot.intake.stopIntake();
            robot.gate.close();
            robot.shooter.stopShoot();
            robot.turret.stop();
        }
    }
}
