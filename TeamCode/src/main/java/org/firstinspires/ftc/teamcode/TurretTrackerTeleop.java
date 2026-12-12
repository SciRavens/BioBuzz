package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * RobotTeleop plus an automatic turret tracker.
 *
 * The turret is continuously aimed at the selected goal using the robot pose from Pedro and the
 * absolute analog bore encoder on the turret (encoder gear : turret gear = 1 : 2.75).
 *
 * Turret angle convention: 0 = pointing straight out the front of the robot, counter-clockwise
 * positive (same as Pedro heading). 0 is the absolute encoder angle returned by
 * Turret.getCenterEncoderDegrees() (250 deg), so the turret can start at any angle: during init it
 * is driven to center automatically (within +/-65 deg of center, the range one encoder turn covers).
 * Gamepad 1 Back re-zeroes at the turret's current position.
 * The turret is never driven past +/- TURRET_LIMIT_DEG, so it can't make a full rotation and
 * wind up its cables. If the goal is behind that limit the turret parks at the limit.
 *
 * Gamepad 1: drive (sticks), RT = slow mode, plus goal selection:
 *   A : Red 1  (57, 118) heading 180
 *   B : Blue 1 (84, 51)  heading 180
 *   X : Red 2  (57, 92)  heading 0
 *   Y : Blue 2 (85, 87)  heading 0
 *   Back : re-zero the turret angle at its current position
 * Gamepad 2: same as RobotTeleop, except A shoots at 1450 RPM and B at 1475 RPM; X and Y are unused (D-pad Left/Right still rotates the turret by hand and
 * overrides tracking while held).
 */
@TeleOp(name = "TurretTrackerTeleop", group = "Competition")
public class TurretTrackerTeleop extends OpMode {

    // ------------------ START POSE / GOALS ------------------
    private static final double START_X = 56;
    private static final double START_Y = 8;
    private static final double START_HEADING_DEG = 90; // robot faces +y (toward the goals) at start - adjust if needed

    private static final double[] RED_1 = {57, 118, 180};
    private static final double[] BLUE_1 = {84, 51, 180};
    private static final double[] RED_2 = {57, 92, 0};
    private static final double[] BLUE_2 = {85, 87, 0};

    // ------------------ TURRET ENCODER ------------------
    private static final String ENCODER_NAME = "turretEncoder"; // analog port name in the robot configuration
    private static final double ENCODER_PER_TURRET = 2.75;      // encoder turns per turret turn
    // +1 if the encoder angle increases when the turret turns counter-clockwise, -1 if not.
    // Check with "Turret Encoder Test": hold D-pad Left (clockwise) - the angle should go negative.
    private static final double ENCODER_DIRECTION = 1.0;

    // ------------------ TURRET CONTROL ------------------
    private static final double TURRET_LIMIT_DEG = 170; // never go past +/- this (less than one rotation)
    private static final double TURRET_KP = 0.02;       // power per degree of error - tune
    private static final double TURRET_MAX_POWER = 0.6;
    private static final double TURRET_DEADBAND_DEG = 1.0;
    // Turret motor +power turns the turret clockwise (see Turret.turnClockwise()).
    private static final double MOTOR_DIRECTION = -1.0; // power sign for a counter-clockwise error

    // ------------------ DRIVE / MISC ------------------
    private static final double DEAD_ZONE = 0.1;
    private static final double FLOWER_UP_POSITION = 0;
    private static final double FLOWER_DOWN_POSITION = 0.35;

    private Timer shootIntervalTimer;
    private Follower follower;
    private Robot robot;
    private Servo flowerServo;
    private AnalogInput turretEncoder;

    // Goal
    private String goalName = "Red 1";
    private double goalX = RED_1[0];
    private double goalY = RED_1[1];
    private double goalHeadingDeg = RED_1[2];

    // Turret encoder tracking
    private double lastEncoderDeg;
    private double unwrappedEncoderDeg;
    private double zeroEncoderDeg;
    private double turretDeg = 0;
    private double targetTurretDeg = 0;

    @Override
    public void init() {
        shootIntervalTimer = new Timer();

        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));

        robot = new Robot(hardwareMap, telemetry);
        flowerServo = hardwareMap.get(Servo.class, "flowerServo");
        flowerServo.setPosition(FLOWER_UP_POSITION);

        turretEncoder = hardwareMap.get(AnalogInput.class, ENCODER_NAME);
        lastEncoderDeg = readEncoderDegrees();
        unwrappedEncoderDeg = lastEncoderDeg;
        // Encoder angle relative to the center, so turretDeg is correct from the start
        zeroEncoderDeg = unwrappedEncoderDeg - normalizeDegrees(lastEncoderDeg - Turret.getCenterEncoderDegrees());
        updateTurretAngle();

        selectGoal("Red 1", "RED", RED_1);

        telemetry.addLine("TurretTrackerTeleop Initialized");
        telemetry.addLine("Turret will center itself during init (Gamepad 1 Back re-zeroes)");
        telemetry.addData("Goal", goalName);
        telemetry.update();
    }

    @Override
    public void init_loop() {
        // Drive the turret to center, wherever it was when the OpMode was initialized
        updateTurretAngle();
        targetTurretDeg = 0;
        driveTurretToTarget();

        telemetry.addData("Turret Angle", "%.1f° (centering)", turretDeg);
        telemetry.update();
    }

    @Override
    public void start() {
        shootIntervalTimer.reset();
    }

    @Override
    public void loop() {
        // ------------------ GOAL SELECTION (GAMEPAD 1) ------------------
        if (gamepad1.a) {
            selectGoal("Red 1", "RED", RED_1);
        } else if (gamepad1.b) {
            selectGoal("Blue 1", "BLUE", BLUE_1);
        } else if (gamepad1.x) {
            selectGoal("Red 2", "RED", RED_2);
        } else if (gamepad1.y) {
            selectGoal("Blue 2", "BLUE", BLUE_2);
        }

        // ------------------ DRIVETRAIN ------------------
        double xInput = Math.abs(gamepad1.left_stick_x) > DEAD_ZONE ? -gamepad1.left_stick_x : 0;
        double yInput = Math.abs(gamepad1.left_stick_y) > DEAD_ZONE ? -gamepad1.left_stick_y : 0;
        double turnInput = Math.abs(gamepad1.right_stick_x) > DEAD_ZONE ? -gamepad1.right_stick_x : 0;
        double powerScale = gamepad1.right_trigger > 0.5 ? 0.25 : 1.0;

        follower.manual(yInput * powerScale, xInput * powerScale, turnInput * powerScale);
        follower.update();

        Pose currentPose = follower.pose();
        double distanceToGoal = Math.hypot(goalX - currentPose.x(), goalY - currentPose.y());

        // ------------------ TURRET TRACKING ------------------
        updateTurretAngle();
        if (gamepad1.back) {
            zeroEncoderDeg = unwrappedEncoderDeg;
            turretDeg = 0;
        }

        boolean manualTurret = gamepad2.dpad_left != gamepad2.dpad_right;
        if (manualTurret) {
            // Manual override (Gamepad 2), but still never past the limits
            if (gamepad2.dpad_left && turretDeg > -TURRET_LIMIT_DEG) {
                robot.turret.turnClockwise();
            } else if (gamepad2.dpad_right && turretDeg < TURRET_LIMIT_DEG) {
                robot.turret.turnCounterClockwise();
            } else {
                robot.turret.stop();
            }
        } else {
            trackGoal(currentPose);
        }

        // ------------------ VOLTAGE CARGO TRACKER ------------------
        double drivetrainMagnitude = (Math.abs(xInput) + Math.abs(yInput) + Math.abs(turnInput)) * powerScale;
        robot.cargoTracker.update(drivetrainMagnitude);

        if (robot.cargoTracker.checkAndClearFullCapacityAlert()) {
            gamepad1.rumble(300);
            gamepad2.rumble(300);
        }

        if (gamepad2.back) {
            robot.cargoTracker.clear();
        }

        // ------------------ FLOWER ARM ------------------
        if (gamepad2.dpad_up) {
            flowerServo.setPosition(FLOWER_UP_POSITION);
        } else if (gamepad2.dpad_down) {
            flowerServo.setPosition(FLOWER_DOWN_POSITION);
        }

        // ------------------ SHOOTER CONTROLS ------------------
        if (gamepad2.a) {
            robot.shooter.setRPM(1450);
        } else if (gamepad2.b) {
            robot.shooter.setRPM(1475);
        } else if (gamepad2.left_bumper) {
            robot.shooter.stopShoot();
        }

        // ------------------ GATE CONTROLS ------------------
        if (gamepad2.right_bumper) {
            robot.gate.open();
        } else {
            robot.gate.close();
        }

        // ------------------ INTAKE & FEEDER CONTROLS ------------------
        if (gamepad2.right_bumper) {
            robot.intake.shootArtifacts();
            if (shootIntervalTimer.milliseconds() > 450 && !robot.cargoTracker.isEmpty()) {
                robot.cargoTracker.popShooterCargo();
                shootIntervalTimer.reset();
            }
            gamepad1.rumble(500);
            gamepad2.rumble(500);
        } else if (gamepad2.right_trigger > 0.1) {
            robot.intake.startIntakeOnly();
        } else if (gamepad2.left_trigger > 0.1) {
            robot.intake.startReverseIntake();
        } else {
            robot.intake.stopIntake();
        }

        // ------------------ TELEMETRY ------------------
        robot.shooter.shooterLightUpdate();
        robot.cargoTracker.addTelemetry(telemetry);
        telemetry.addData("Goal", "%s (%.0f, %.0f) heading %.0f°", goalName, goalX, goalY, goalHeadingDeg);
        telemetry.addData("Goal Distance", "%.1f in", distanceToGoal);
        telemetry.addData("Pose", "(%.1f, %.1f) @ %.1f°", currentPose.x(), currentPose.y(), Math.toDegrees(currentPose.heading()));
        telemetry.addData("Turret", "%s", manualTurret ? "MANUAL" : "TRACKING");
        telemetry.addData("Turret Angle / Target", "%.1f° / %.1f°", turretDeg, targetTurretDeg);
        telemetry.addData("Turret Power", "%.2f", robot.turret.getPower());
        telemetry.addData("Shooter Target RPM", robot.shooter.getCurrentRPM());
        telemetry.addData("Shooter Current RPM", "%.1f", robot.shooter.shooterMotor.getVelocity());
        telemetry.addData("Flower Arm", "%.2f", flowerServo.getPosition());
        telemetry.addData("Gate", "%s (%.2f)", robot.gate.isOpen() ? "OPEN" : "CLOSED", robot.gate.getPosition());
        telemetry.update();
    }

    /** Aims the turret at the goal, staying inside +/- TURRET_LIMIT_DEG. */
    private void trackGoal(Pose pose) {
        // Field angle to the goal, then make it relative to the robot's heading
        double fieldAngle = Math.toDegrees(Math.atan2(goalY - pose.y(), goalX - pose.x()));
        double wanted = normalizeDegrees(fieldAngle - Math.toDegrees(pose.heading()));
        targetTurretDeg = Math.max(-TURRET_LIMIT_DEG, Math.min(TURRET_LIMIT_DEG, wanted));
        driveTurretToTarget();
    }

    /** Drives the turret toward targetTurretDeg. */
    private void driveTurretToTarget() {
        double error = targetTurretDeg - turretDeg; // + = needs to go counter-clockwise
        if (Math.abs(error) <= TURRET_DEADBAND_DEG) {
            robot.turret.stop();
            return;
        }
        double power = Math.max(-TURRET_MAX_POWER, Math.min(TURRET_MAX_POWER, TURRET_KP * error));
        robot.turret.turn(MOTOR_DIRECTION * power);
    }

    /** Updates turretDeg from the absolute encoder, unwrapping across its 0/360 wrap. */
    private void updateTurretAngle() {
        double encoderDeg = readEncoderDegrees();
        double delta = encoderDeg - lastEncoderDeg;
        if (delta > 180) delta -= 360;
        if (delta < -180) delta += 360;
        unwrappedEncoderDeg += delta;
        lastEncoderDeg = encoderDeg;
        turretDeg = ENCODER_DIRECTION * (unwrappedEncoderDeg - zeroEncoderDeg) / ENCODER_PER_TURRET;
    }

    private double readEncoderDegrees() {
        return turretEncoder.getVoltage() / turretEncoder.getMaxVoltage() * 360.0;
    }

    private void selectGoal(String name, String alliance, double[] goal) {
        goalName = name;
        goalX = goal[0];
        goalY = goal[1];
        goalHeadingDeg = goal[2];
        Robot.updateAlliance(alliance);
        Robot.current_goal_x = (int) Math.round(goalX);
        Robot.current_goal_y = (int) Math.round(goalY);
    }

    private static double normalizeDegrees(double degrees) {
        while (degrees > 180) degrees -= 360;
        while (degrees <= -180) degrees += 360;
        return degrees;
    }

    @Override
    public void stop() {
        robot.shooter.stopShoot();
        robot.intake.stopIntake();
        robot.turret.stop();
        robot.cargoTracker.clear();
        robot.gate.close();
    }
}
