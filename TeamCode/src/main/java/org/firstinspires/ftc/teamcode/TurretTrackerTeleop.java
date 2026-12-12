package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Full-driving Competition TeleOp powered by the AprilTag-relative {@link TurretTracker}
 * with integrated MelonBotics absolute encoder and automatic field-half pipeline switching.
 *
 * <p>Gamepad 1 (Driver + Limelight &amp; Turret Controls):
 * <ul>
 *   <li><b>Left Stick / Right Stick X / RT</b>: Mecanum drive (RT = 25% slow mode)</li>
 *   <li><b>A</b>: Toggle Auto Field-Half Pipeline Switching ON / OFF (starts ON; X &lt; 72" = RED, X &gt;= 72" = BLUE)</li>
 *   <li><b>B</b>: Reset turret direction to 0° straight forward via MelonBotics absolute encoder</li>
 *   <li><b>X</b>: Force RED-side AprilTag pipeline (Pipe 2; pauses auto-half switching)</li>
 *   <li><b>Y</b>: Force BLUE-side AprilTag pipeline (Pipe 3; pauses auto-half switching)</li>
 *   <li><b>Left Bumper</b>: Toggle Limelight Auto Turret Tracking ON / OFF (starts ON)</li>
 *   <li><b>Right Bumper</b>: Toggle Distance-Adjusted Flywheel RPM ON / OFF (starts OFF)</li>
 *   <li><b>D-Pad Left / Right</b>: Live-tune {@code staticOffsetDeg} (-0.5° / +0.5°)</li>
 *   <li><b>Left Stick Button (L3)</b>: Toggle turret tracking direction invert</li>
 *   <li><b>Back</b>: Calibrate current turret position as 0° on the MelonBotics encoder</li>
 * </ul>
 *
 * <p>Gamepad 2 (Operator):
 * <ul>
 *   <li><b>D-Pad Left / Right</b>: Manual turret CW / CCW override (overrides auto-tracking &amp; return-to-zero)</li>
 *   <li><b>D-Pad Up / Down</b>: Flower arm UP / DOWN</li>
 *   <li><b>A / B</b>: Fixed shooter presets (1450 / 1475 RPM; disables auto-RPM)</li>
 *   <li><b>X</b>: Toggle Distance-Adjusted Flywheel RPM ON / OFF</li>
 *   <li><b>Y</b>: Toggle Limelight Auto Turret Tracking ON / OFF</li>
 *   <li><b>Start</b>: Reset turret direction to 0° straight forward via MelonBotics encoder</li>
 *   <li><b>Left Bumper</b>: Stop shooter (also disables auto-RPM)</li>
 *   <li><b>Right Bumper</b>: Open gate &amp; feed/shoot artifacts</li>
 *   <li><b>Right Trigger / Left Trigger</b>: Intake forward / reverse</li>
 *   <li><b>Back</b>: Clear cargo queue</li>
 * </ul>
 * </p>
 */
@TeleOp(name = "TurretTrackerTeleop", group = "Competition")
public class TurretTrackerTeleop extends OpMode {

    // ------------------ LIVE TUNING STEPS ------------------
    private static final double STATIC_OFFSET_STEP_DEG = 0.5;

    // ------------------ DRIVE / MISC ------------------
    private static final double DEAD_ZONE = 0.1;
    private static final double FLOWER_UP_POSITION = 0.1;
    private static final double FLOWER_DOWN_POSITION = 0.58;

    private Timer shootIntervalTimer;
    private Follower follower;
    private Robot robot;
    private TurretTracker tracker;
    private Servo flowerServo;

    // Limelight tracking starts ON; flywheel auto-RPM starts OFF for safety.
    private boolean autoTrackEnabled = true;
    private boolean autoFlywheelEnabled = false;

    // Rising-edge button latches
    private boolean prevGp1A = false;
    private boolean prevGp1B = false;
    private boolean prevGp1X = false;
    private boolean prevGp1Y = false;
    private boolean prevGp1Back = false;
    private boolean prevGp1Lb = false;
    private boolean prevGp1Rb = false;
    private boolean prevGp1DpadLeft = false;
    private boolean prevGp1DpadRight = false;
    private boolean prevGp1L3 = false;
    private boolean prevGp2X = false;
    private boolean prevGp2Y = false;
    private boolean prevGp2Start = false;

    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(20);
        shootIntervalTimer = new Timer();

        // Optional alliance preselection during init
        if (gamepad1.y) {
            Robot.updateAlliance("BLUE");
        } else if (gamepad1.x) {
            Robot.updateAlliance("RED");
        }

        follower = Constants.create(hardwareMap);
        // Seed field pose from Auto if available; otherwise place at calibrated Red/Blue start pose
        if (Robot.lastKnownPose != null) {
            follower.setPose(Robot.lastKnownPose);
        } else if ("BLUE".equalsIgnoreCase(Robot.currentAlliance)) {
            follower.setPose(new Pose(88.0, 135.0, Math.toRadians(270.0)));
        } else {
            follower.setPose(new Pose(56.0, 8.0, Math.toRadians(90.0)));
        }

        robot = new Robot(hardwareMap, telemetry);
        tracker = new TurretTracker(robot);
        tracker.setAlliance(Robot.currentAlliance);
        tracker.setAutoFieldHalfSwitchEnabled(true);
        tracker.start();

        if (tracker.isEncoderConnected()) {
            tracker.requestReturnToZero();
        }

        try {
            flowerServo = hardwareMap.get(Servo.class, "flowerServo");
            flowerServo.setPosition(FLOWER_UP_POSITION);
        } catch (Exception e) {
            flowerServo = null;
        }

        telemetry.addLine("TurretTrackerTeleop Initialized (AprilTag + MelonBotics Encoder + Auto Field-Half)");
        telemetry.addLine("Turret will center itself during init (GP1 Back re-zeroes at current position)");
        telemetry.addData("Start Side / Pipe", "%s (Pipe %d) | AutoHalf=ON",
                tracker.getActiveFieldHalf(), tracker.getPipelineIndex());
        telemetry.addData("Melon Encoder", tracker.isEncoderConnected() ? "CONNECTED" : "NOT FOUND");
        telemetry.addLine("GP1 A=AutoHalf | B=ZeroTurret | Back=CalZero | X=RED | Y=BLUE | LB=Track | RB=AutoRPM");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        // Drive the turret to center (250° absolute encoder ref), wherever it started at init
        if (tracker.isEncoderConnected()) {
            tracker.update(false, false, 0.0);
            telemetry.addData("Turret Angle", "%.1f° (%s)",
                    tracker.getTurretAngleDeg(),
                    tracker.isReturningToZero() ? "centering" : "centered");
            telemetry.update();
        }
    }

    @Override
    public void start() {
        shootIntervalTimer.reset();
        robot.cargoTracker.resetPowerMonitor();
        tracker.cancelReturnToZero();
        tracker.resetControllerState();
        tracker.setAutoFieldHalfSwitchEnabled(true);
    }

    @Override
    public void loop() {
        // ------------------ FIELD-HALF / PIPELINE CONTROLS (GAMEPAD 1) ------------------
        if (gamepad1.a && !prevGp1A) {
            tracker.toggleAutoFieldHalfSwitch();
        }
        prevGp1A = gamepad1.a;

        if (gamepad1.x && !prevGp1X) {
            Robot.updateAlliance("RED");
            tracker.setAutoFieldHalfSwitchEnabled(false);
            tracker.setFieldHalf(TurretTracker.FieldHalf.RED_SIDE);
            tracker.resetControllerState();
        }
        prevGp1X = gamepad1.x;

        if (gamepad1.y && !prevGp1Y) {
            Robot.updateAlliance("BLUE");
            tracker.setAutoFieldHalfSwitchEnabled(false);
            tracker.setFieldHalf(TurretTracker.FieldHalf.BLUE_SIDE);
            tracker.resetControllerState();
        }
        prevGp1Y = gamepad1.y;

        // ------------------ MELONBOTICS ENCODER ZERO / RETURN-TO-ZERO ------------------
        if (gamepad1.back && !prevGp1Back) {
            tracker.zeroTurretEncoder();
        }
        prevGp1Back = gamepad1.back;

        boolean requestZero = (gamepad1.b && !prevGp1B) || (gamepad2.start && !prevGp2Start);
        prevGp1B = gamepad1.b;
        prevGp2Start = gamepad2.start;
        if (requestZero) {
            tracker.requestReturnToZero();
        }

        // ------------------ LIMELIGHT TRACKING & TUNING TOGGLES ------------------
        boolean toggleTrack = (gamepad1.left_bumper && !prevGp1Lb) || (gamepad2.y && !prevGp2Y);
        prevGp1Lb = gamepad1.left_bumper;
        prevGp2Y = gamepad2.y;
        if (toggleTrack) {
            autoTrackEnabled = !autoTrackEnabled;
            if (!autoTrackEnabled) {
                tracker.cancelReturnToZero();
                robot.turret.stop();
                tracker.resetControllerState();
            }
        }

        boolean toggleFlywheel = (gamepad1.right_bumper && !prevGp1Rb) || (gamepad2.x && !prevGp2X);
        prevGp1Rb = gamepad1.right_bumper;
        prevGp2X = gamepad2.x;
        if (toggleFlywheel) {
            autoFlywheelEnabled = !autoFlywheelEnabled;
            if (!autoFlywheelEnabled) {
                robot.shooter.stopShoot();
            }
        }

        if (gamepad1.dpad_left && !prevGp1DpadLeft) {
            tracker.adjustStaticOffsetDeg(-STATIC_OFFSET_STEP_DEG);
        }
        prevGp1DpadLeft = gamepad1.dpad_left;

        if (gamepad1.dpad_right && !prevGp1DpadRight) {
            tracker.adjustStaticOffsetDeg(STATIC_OFFSET_STEP_DEG);
        }
        prevGp1DpadRight = gamepad1.dpad_right;

        if (gamepad1.left_stick_button && !prevGp1L3) {
            tracker.toggleInvertTurretDirection();
            tracker.resetControllerState();
        }
        prevGp1L3 = gamepad1.left_stick_button;

        // ------------------ DRIVETRAIN ------------------
        double xInput = Math.abs(gamepad1.left_stick_x) > DEAD_ZONE ? -gamepad1.left_stick_x : 0;
        double yInput = Math.abs(gamepad1.left_stick_y) > DEAD_ZONE ? -gamepad1.left_stick_y : 0;
        double turnInput = Math.abs(gamepad1.right_stick_x) > DEAD_ZONE ? -gamepad1.right_stick_x : 0;
        double powerScale = gamepad1.right_trigger > 0.5 ? 0.25 : 1.0;

        follower.manual(yInput * powerScale, xInput * powerScale, turnInput * powerScale);
        follower.update();

        Pose currentPose = follower.pose();
        Robot.lastKnownPose = currentPose;

        // ------------------ LIMELIGHT TURRET TRACKER + MANUAL OVERRIDE ------------------
        double manualTurretPower = 0.0;
        if (gamepad2.dpad_left && !gamepad2.dpad_right) {
            manualTurretPower = Turret.DEFAULT_TURRET_POWER;   // clockwise
        } else if (gamepad2.dpad_right && !gamepad2.dpad_left) {
            manualTurretPower = -Turret.DEFAULT_TURRET_POWER;  // counter-clockwise
        }

        tracker.update(autoTrackEnabled, autoFlywheelEnabled, manualTurretPower, currentPose);

        // ------------------ VOLTAGE CARGO TRACKER & POWER DRAIN MONITOR ------------------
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
        if (flowerServo != null) {
            if (gamepad2.dpad_up) {
                flowerServo.setPosition(FLOWER_UP_POSITION);
            } else if (gamepad2.dpad_down) {
                flowerServo.setPosition(FLOWER_DOWN_POSITION);
            }
        }

        // ------------------ SHOOTER MANUAL PRESETS (OVERRIDE AUTO-RPM) ------------------
        if (gamepad2.a) {
            autoFlywheelEnabled = false;
            robot.shooter.setRPM(1450);
        } else if (gamepad2.b) {
            autoFlywheelEnabled = false;
            robot.shooter.setRPM(1475);
        } else if (gamepad2.left_bumper) {
            autoFlywheelEnabled = false;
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
        telemetry.addData("Mode", "Side=%s | AutoHalf=%s | AutoTrack=%s | AutoRPM=%s",
                tracker.getActiveFieldHalf(),
                tracker.isAutoFieldHalfSwitchEnabled() ? "ON" : "OFF",
                autoTrackEnabled ? "ON" : "OFF",
                autoFlywheelEnabled ? "ON" : "OFF");
        telemetry.addData("Robot Pose", "(%.1f, %.1f) @ %.1f°",
                currentPose.x(), currentPose.y(), Math.toDegrees(currentPose.heading()));
        tracker.addTelemetry(telemetry);
        robot.cargoTracker.addTelemetry(telemetry);
        telemetry.addData("Shooter RPM", "target=%d | actual=%.1f",
                robot.shooter.getCurrentRPM(), robot.shooter.getVelocity());
        if (flowerServo != null) {
            telemetry.addData("Flower Arm", "%.2f", flowerServo.getPosition());
        }
        telemetry.addData("Gate", "%s (%.2f)", robot.gate.isOpen() ? "OPEN" : "CLOSED", robot.gate.getPosition());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (tracker != null) {
            tracker.stop();
        }
        if (robot != null) {
            robot.shooter.stopShoot();
            robot.intake.stopIntake();
            robot.turret.stop();
            robot.cargoTracker.clear();
            robot.gate.close();
        }
    }
}
