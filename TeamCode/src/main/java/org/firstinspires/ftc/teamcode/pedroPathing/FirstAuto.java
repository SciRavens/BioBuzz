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

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "First Auto", group = "Competition", preselectTeleOp = "RobotTeleop")
public class FirstAuto extends OpMode {
    private static final PoseFactory Path = PoseFactory.degrees();

    // Shooter speed (ticks/sec, same units as Shooter RPM constants); matches TurretTrackerTeleop B
    private static final int SHOOT_RPM = 1475;
    private static final double SPINUP_TIMEOUT_MS = 3000;
    private static final double FEED_TIME_MS = 2000;
    private static final double INTAKE_WAIT_MS = 2000;
    private static final double PATH_TIMEOUT_MS = 6000;

    // Same positions as RobotTeleop
    private static final double FLOWER_UP_POSITION = 0.1;
    private static final double FLOWER_DOWN_POSITION = 0.58;

    // Coordinate points
    private final Pose startPose       = Path.of(56, 8, 90);
    private final Pose path1EndPose    = Path.of(18.3514, 52.2931, 180);
    private final Pose path2StartPose  = Path.of(18.3514, 52.2931, 180);
    private final Pose path2EndPose    = Path.of(36.5424, 121.0433, 270);
    private final Pose path3StartPose  = Path.of(36.5424, 121.0433, 0);
    private final Pose path3EndPose    = Path.of(46.3819, 120.6152, 90);
    private final Pose path4EndPose    = Path.of(46.5691, 127.2414, -91.6181);

    private enum State {
        SPIN_UP_PRELOAD,
        SHOOT_PRELOAD,
        DRIVE_PATH_1,
        INTAKE_WAIT_1,
        DRIVE_PATH_2,
        SPIN_UP_SHOT_2,
        SHOOT_2,
        DRIVE_PATH_3,
        DRIVE_PATH_4,
        INTAKE_WAIT_2,
        SPIN_UP_SHOT_3,
        SHOOT_3,
        DONE
    }

    private Robot robot;
    private Follower follower;
    private Servo flowerServo;
    private Timer stateTimer;
    private State state;

    // Paths
    private Path path1() { return line(startPose, path1EndPose).linear(startPose, path1EndPose); }
    private Path path2() { return line(path2StartPose, path2EndPose).linear(path2StartPose, path2EndPose); }
    private Path path3() { return line(path3StartPose, path3EndPose).linear(path3StartPose, path3EndPose); }
    private Path path4() { return line(path3EndPose, path4EndPose).reverseTangent(); }

    @Override
    public void init() {
        stateTimer = new Timer();
        robot = new Robot(hardwareMap, telemetry);
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        flowerServo = hardwareMap.get(Servo.class, "flowerServo");
        flowerServo.setPosition(FLOWER_UP_POSITION);

        telemetry.addLine("First Auto Initialized (Pedro Pathing 3)");
        telemetry.update();
    }

    @Override
    public void start() {
        setState(State.SPIN_UP_PRELOAD);
    }

    @Override
    public void loop() {
        follower.update();
        updateStateMachine();

        Pose pose = follower.pose();
        telemetry.addData("state", state);
        telemetry.addData("state timer (ms)", stateTimer.milliseconds());
        telemetry.addData("busy", follower.isBusy());
        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("heading (deg)", Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    private void updateStateMachine() {
        double elapsed = stateTimer.milliseconds();
        switch (state) {
            // Shoot preload before moving
            case SPIN_UP_PRELOAD:
                robot.shooter.setRPM(SHOOT_RPM);
                if (robot.shooter.reachedSpeed() || elapsed > SPINUP_TIMEOUT_MS) {
                    robot.intake.feedBalls();
                    setState(State.SHOOT_PRELOAD);
                }
                break;
            case SHOOT_PRELOAD:
                if (elapsed > FEED_TIME_MS) {
                    robot.intake.stopFeeding();
                    flowerServo.setPosition(FLOWER_DOWN_POSITION);
                    follower.follow(path1());
                    setState(State.DRIVE_PATH_1);
                }
                break;

            // Path 1, then wait 2s with intake running
            case DRIVE_PATH_1:
                if (!follower.isBusy() || elapsed > PATH_TIMEOUT_MS) {
                    robot.intake.startIntake();
                    setState(State.INTAKE_WAIT_1);
                }
                break;
            case INTAKE_WAIT_1:
                if (elapsed > INTAKE_WAIT_MS) {
                    robot.intake.stopIntake();
                    follower.follow(path2());
                    setState(State.DRIVE_PATH_2);
                }
                break;

            // Path 2, then shoot
            case DRIVE_PATH_2:
                if (!follower.isBusy() || elapsed > PATH_TIMEOUT_MS) {
                    setState(State.SPIN_UP_SHOT_2);
                }
                break;
            case SPIN_UP_SHOT_2:
                robot.shooter.setRPM(SHOOT_RPM);
                if (robot.shooter.reachedSpeed() || elapsed > SPINUP_TIMEOUT_MS) {
                    robot.intake.feedBalls();
                    setState(State.SHOOT_2);
                }
                break;
            case SHOOT_2:
                if (elapsed > FEED_TIME_MS) {
                    robot.intake.stopFeeding();
                    flowerServo.setPosition(FLOWER_DOWN_POSITION);
                    follower.follow(path3());
                    setState(State.DRIVE_PATH_3);
                }
                break;

            // Path 3 -> path 4, then wait 2s with intake running
            case DRIVE_PATH_3:
                if (!follower.isBusy() || elapsed > PATH_TIMEOUT_MS) {
                    follower.follow(path4());
                    setState(State.DRIVE_PATH_4);
                }
                break;
            case DRIVE_PATH_4:
                if (!follower.isBusy() || elapsed > PATH_TIMEOUT_MS) {
                    robot.intake.startIntake();
                    setState(State.INTAKE_WAIT_2);
                }
                break;
            case INTAKE_WAIT_2:
                if (elapsed > INTAKE_WAIT_MS) {
                    robot.intake.stopIntake();
                    setState(State.SPIN_UP_SHOT_3);
                }
                break;

            // Stay in place and shoot
            case SPIN_UP_SHOT_3:
                robot.shooter.setRPM(SHOOT_RPM);
                if (robot.shooter.reachedSpeed() || elapsed > SPINUP_TIMEOUT_MS) {
                    robot.intake.feedBalls();
                    setState(State.SHOOT_3);
                }
                break;
            case SHOOT_3:
                if (elapsed > FEED_TIME_MS) {
                    robot.intake.stopFeeding();
                    robot.shooter.stopShoot();
                    setState(State.DONE);
                }
                break;

            case DONE:
                break;
        }
    }

    private void setState(State newState) {
        state = newState;
        stateTimer.reset();
    }
}
