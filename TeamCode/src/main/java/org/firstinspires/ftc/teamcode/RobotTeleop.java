package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Standard Robot TeleOp for FTC using Pedro Pathing 3.
 * Handles driving, alliance-aware auto-snap positioning, zone-gated turret aim, shooter presets,
 * intake, and pollen tracking.
 * During INIT: G1 X selects Red and G1 Y selects Blue (locked when Play is pressed).
 * G1 A (Cross) sets the alliance-aware standalone field pose. Back calibrates forward turret zero.
 * G1 LB / RB snap to the alliance's low-Y (y=10, 180°) / high-Y (y=134, 0°) field poses.
 * G1 D-pad Down centers the turret and D-pad Left/Right trims vision aim.
 * G2 A (Cross) toggles auto aim and D-pad Left/Right manually jogs the turret.
 */
@TeleOp(name = "RobotTeleop", group = "Competition")
public class RobotTeleop extends OpMode {

    // Enable detailed Driver Station telemetry for this OpMode when debugging.
    private static final boolean ENABLE_DEBUG_TELEMETRY = false;
    private static final boolean ENABLE_FLOWER_ARM_DEBUG_TELEMETRY = false;

    private Timer timer;
    private Timer rapidTimer;
    private Timer shootIntervalTimer;

    private Follower follower;
    private GoBildaPinpointDriver pinpoint;
    private TurretTracker turretTracker;
    private AutoSnapController autoSnap;
    private boolean autoAimAvailable;
    private boolean awaitingInitialPinpointPose;
    private boolean allianceConfirmed;
    private boolean blueAlliance;
    private boolean standalonePoseApplied;
    private boolean autoAim = true;
    private Robot robot;
    private TeleOpPowerMonitor powerMonitor;

    // Enable for diagnostic drives to save a CSV in FIRST/data/power-logs.
    private static final boolean ENABLE_POWER_LOGGING = false;
    private static final double DEAD_ZONE = 0.1;
    // Slightly higher stick threshold to cancel/block auto-snap so minor stick drift won't abort a snap.
    private static final double SNAP_CANCEL_DEAD_ZONE = 0.2;
    private static final int RPM_TRIM_STEP = 10;
    private static final double AIM_TRIM_STEP_DEG = 0.5;
    private boolean isRapidFireOn = false;
    private boolean manualFeedReady;
    private boolean oldGamepad2LeftStickButton;
    private boolean oldGamepad2RightStickButton;
    private FlowerArm flowerArm;

    @Override
    public void init() {
        timer = new Timer();
        rapidTimer = new Timer();
        shootIntervalTimer = new Timer();
        autoSnap = new AutoSnapController();

        follower = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.pinpointConfig.name.get());
        Pose autoPose = Robot.lastKnownPose;
        autoAimAvailable = PinpointHiveTracker.hasFieldPose(autoPose);
        awaitingInitialPinpointPose = autoAimAvailable;
        allianceConfirmed = autoAimAvailable;
        standalonePoseApplied = false;
        blueAlliance = "BLUE".equalsIgnoreCase(Robot.currentAlliance);
        readAllianceSelection();
        follower.setPose(autoAimAvailable ? autoPose : Pose.zero());

        robot = new Robot(hardwareMap, telemetry);
        double initialTurretAngle = PinpointHiveTracker.hasPose(autoPose)
                ? Robot.lastKnownTurretAngleDeg : Double.NaN;
        turretTracker = new TurretTracker(robot, initialTurretAngle);
        flowerArm = new FlowerArm(hardwareMap);
        if (ENABLE_POWER_LOGGING) {
            powerMonitor = new TeleOpPowerMonitor(hardwareMap, flowerArm);
        }

        addInitTelemetry();
        telemetry.update();
    }

    @Override
    public void init_loop() {
        boolean allianceChanged = readAllianceSelection();
        if (allianceChanged && standalonePoseApplied) {
            applyStandalonePose();
        }
        handleStandalonePoseButton();
        if (gamepad1.backWasPressed()) {
            turretTracker.zeroTurretEncoder();
        }
        addInitTelemetry();
        if (ENABLE_FLOWER_ARM_DEBUG_TELEMETRY || ENABLE_DEBUG_TELEMETRY) {
            flowerArm.addTelemetry(telemetry);
        }
        telemetry.update();
    }

    @Override
    public void start() {
        // Lock the alliance selected during INIT so accidental button presses cannot flip it mid-match.
        blueAlliance = "BLUE".equalsIgnoreCase(Robot.currentAlliance);
        // Arm and snap commands start at Play. Discard any button edges recorded during INIT.
        gamepad2.dpadUpWasPressed();
        gamepad2.dpadDownWasPressed();
        snapLowPressed();
        snapHighPressed();
        autoSnap.reset();
        timer.reset();
        if (powerMonitor != null) powerMonitor.start();
    }

    @Override
    public void loop() {
        handleStandalonePoseButton();

        // ------------------ DRIVETRAIN (PEDRO 3 MANUAL + AUTO-SNAP) ------------------
        double xInput = Math.abs(gamepad1.left_stick_x) > DEAD_ZONE ? -gamepad1.left_stick_x : 0;
        double yInput = Math.abs(gamepad1.left_stick_y) > DEAD_ZONE ? -gamepad1.left_stick_y : 0;
        double turnInput = Math.abs(gamepad1.right_stick_x) > DEAD_ZONE ? -gamepad1.right_stick_x : 0;

        double powerScale = gamepad1.right_trigger > 0.5 ? 0.25 : 1.0;
        boolean stickOverrideActive = Math.abs(gamepad1.left_stick_x) > SNAP_CANCEL_DEAD_ZONE
                || Math.abs(gamepad1.left_stick_y) > SNAP_CANCEL_DEAD_ZONE
                || Math.abs(gamepad1.right_stick_x) > SNAP_CANCEL_DEAD_ZONE;

        boolean snapLow = snapLowPressed();
        boolean snapHigh = snapHighPressed();
        boolean pinpointReady = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        long nowMs = System.currentTimeMillis();

        if (stickOverrideActive) {
            if (autoSnap.isActive()) {
                autoSnap.cancel("CANCELED (STICK)");
            }
        } else if (snapLow && snapHigh) {
            if (autoSnap.isActive()) {
                autoSnap.cancel("CANCELED (BOTH BUTTONS)");
            }
        } else if (snapLow) {
            autoSnap.trigger(follower, follower.pose(), pinpointReady, autoAimAvailable,
                    blueAlliance, AutoSnapController.TargetSlot.LOW_FENCE, nowMs);
        } else if (snapHigh) {
            autoSnap.trigger(follower, follower.pose(), pinpointReady, autoAimAvailable,
                    blueAlliance, AutoSnapController.TargetSlot.HIGH_FENCE, nowMs);
        }

        if (!autoSnap.isActive()) {
            // In Pedro 3, manual drive powers are fed directly to follower.manual()
            follower.manual(yInput * powerScale, xInput * powerScale, turnInput * powerScale);
        }
        follower.update();

        boolean pinpointReadyAfterUpdate =
                pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        if (autoSnap.checkCompletionAfterUpdate(
                follower, follower.pose(), pinpointReadyAfterUpdate, System.currentTimeMillis())) {
            follower.manual(0, 0, 0);
            follower.drivetrain.stop();
        }
        updateTurret();

        // ------------------ POLLEN TRACKER ------------------
        double drivetrainMagnitude = autoSnap.isActive()
                ? 1.0
                : (Math.abs(xInput) + Math.abs(yInput) + Math.abs(turnInput)) * powerScale;
        robot.pollenTracker.update(drivetrainMagnitude);

        // Alert drivers when reaching maximum capacity (4/4 pollen)
        if (robot.pollenTracker.checkAndClearFullCapacityAlert()) {
            gamepad1.rumble(300);
            gamepad2.rumble(300);
        }

        // Reset estimated pollen count (Back on Gamepad 2)
        if (gamepad2.back) {
            robot.pollenTracker.clear();
        }

        // ------------------ FLOWER ARM ------------------
        boolean armUpPressed = gamepad2.dpadUpWasPressed();
        boolean armDownPressed = gamepad2.dpadDownWasPressed();
        if (armUpPressed) {
            flowerArm.home();
        } else if (armDownPressed) {
            flowerArm.lower();
        }
        flowerArm.update();

        // ------------------ SHOOTER CONTROLS ------------------
        if (gamepad2.x) {
            robot.shooter.startFarShoot();
        } else if (gamepad2.b && !isRapidFireOn) {
            robot.shooter.startCloseShoot();
        } else if (gamepad2.left_bumper) {
            robot.shooter.stopShoot();
        }

        // Press Gamepad 2 stick buttons once per 10 RPM adjustment.
        if (gamepad2.right_stick_button && !oldGamepad2RightStickButton) {
            robot.shooter.setRPM(robot.shooter.getCurrentRPM() + RPM_TRIM_STEP);
        } else if (gamepad2.left_stick_button && !oldGamepad2LeftStickButton) {
            robot.shooter.setRPM(Math.max(0, robot.shooter.getCurrentRPM() - RPM_TRIM_STEP));
        }
        oldGamepad2LeftStickButton = gamepad2.left_stick_button;
        oldGamepad2RightStickButton = gamepad2.right_stick_button;

        // ------------------ GATE CONTROLS ------------------
        if (!gamepad2.right_bumper) {
            manualFeedReady = false;
        } else if (!manualFeedReady && robot.shooter.getCurrentRPM() > 0
                && robot.shooter.reachedSpeed()) {
            manualFeedReady = true;
        }
        if (gamepad2.right_bumper && manualFeedReady) {
            robot.gate.open();
        } else {
            robot.gate.close();
        }

        // ------------------ RAPID FIRE ------------------
        // Mid-Range Rapid Fire (gamepad2.y)
        if (gamepad2.y && !isRapidFireOn) {
            isRapidFireOn = true;
            robot.shooter.startMidShoot();
            rapidTimer.reset();
            shootIntervalTimer.reset();
        }

        // ------------------ INTAKE & FEEDER CONTROLS ------------------
        if (isRapidFireOn) {
            robot.intake.shootArtifacts();
            if (shootIntervalTimer.milliseconds() > 450 && !robot.pollenTracker.isEmpty()) {
                robot.pollenTracker.removePollen();
                shootIntervalTimer.reset();
            }
            gamepad1.rumble(500);
            gamepad2.rumble(500);

            if (rapidTimer.milliseconds() >= 5750) {
                robot.shooter.stopFlyWheel();
                robot.intake.intakeStop();
                robot.pollenTracker.clear();
                isRapidFireOn = false;
            }
        } else if (gamepad2.right_bumper) {
            // Wait once for speed, then feed continuously through normal velocity dips.
            if (manualFeedReady) {
                robot.intake.shootArtifacts();
                if (shootIntervalTimer.milliseconds() > 450 && !robot.pollenTracker.isEmpty()) {
                    robot.pollenTracker.removePollen();
                    shootIntervalTimer.reset();
                }
                gamepad1.rumble(500);
                gamepad2.rumble(500);
            } else {
                robot.intake.stopIntake();
            }
        } else if (gamepad2.right_trigger > 0.1) {
            // Forward intake (Right Trigger or Left Bumper)
            robot.intake.startIntakeOnly();
        } else if (gamepad2.left_trigger > 0.1) {
            // Reverse intake (Left Trigger)
            robot.intake.startReverseIntake();
        } else {
            // Idle: stop intake
            robot.intake.stopIntake();
        }

        // ------------------ TELEMETRY ------------------
        robot.shooter.shooterLightUpdate();
        robot.pollenTracker.addTelemetry(telemetry);
        telemetry.addData("Alliance", Robot.currentAlliance);
        telemetry.addData("Snap", autoSnap.getStatus());
        telemetry.addData("Turret", autoAimAvailable ? turretTracker.getTrackingStatus()
                : turretTracker.getTrackingStatus() + " | NO FIELD START");
        int shooterTarget = robot.shooter.getCurrentRPM();
        telemetry.addData("Shooter", shooterTarget == 0 ? "OFF"
                : robot.shooter.reachedSpeed() ? "READY" : "SPINNING UP");
        double shooterVelocity = ENABLE_DEBUG_TELEMETRY || powerMonitor != null
                ? robot.shooter.getVelocity() : Double.NaN;
        if (powerMonitor != null) {
            powerMonitor.sample(shooterTarget, shooterVelocity);
            telemetry.addData("Power log", powerMonitor.status());
        }
        if (ENABLE_FLOWER_ARM_DEBUG_TELEMETRY || ENABLE_DEBUG_TELEMETRY) {
            flowerArm.addTelemetry(telemetry);
        }
        if (ENABLE_DEBUG_TELEMETRY) {
            telemetry.addData("Shooter Speed", "target=%d | actual=%.1f", shooterTarget, shooterVelocity);
            telemetry.addData("RPM Trim", "G2 L-stick -10 | R-stick +10");
            telemetry.addData("G2 D-pad", "Up=%b Down=%b", gamepad2.dpad_up, gamepad2.dpad_down);
            telemetry.addData("Gate", "%s (%.2f)", robot.gate.isOpen() ? "OPEN" : "CLOSED", robot.gate.getPosition());
            telemetry.addData("Rapid Fire Active", isRapidFireOn);
            turretTracker.addZoneTelemetry(telemetry);
            Pose pose = follower.pose();
            telemetry.addData("Goal Distance", "%.1f in", robot.getDistanceFromGoal(follower));
            telemetry.addData("Pose", "(%.1f, %.1f) @ %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        }
        telemetry.update();
    }

    // Auto-snap buttons: Gamepad 1 Left Bumper -> low-Y (y=10, 180°), Right Bumper -> high-Y (y=134, 0°).
    private boolean snapLowPressed() {
        return gamepad1.leftBumperWasPressed();
    }

    private boolean snapHighPressed() {
        return gamepad1.rightBumperWasPressed();
    }

    private void addInitTelemetry() {
        telemetry.addData("Alliance", "%s%s", Robot.currentAlliance,
                allianceConfirmed ? " (LOCKED AT PLAY)" : " (PRESS G1 X=RED / Y=BLUE)");
        Pose startPose = follower.pose();
        telemetry.addData("Starting pose", "(%.1f, %.1f, %.0f°)%s", startPose.x(), startPose.y(),
                Math.toDegrees(startPose.heading()), autoAimAvailable ? "" : " | NO FIELD START");
        Pose standalonePose = AutoSnapController.standaloneStartPose(blueAlliance);
        telemetry.addData("G1 A / Cross", "Set %s pose (%.1f, %.1f, %.0f°)",
                Robot.currentAlliance, standalonePose.x(), standalonePose.y(),
                Math.toDegrees(standalonePose.heading()));
        telemetry.addData("Snap G1 LB", AutoSnapController.formatTarget(
                blueAlliance, AutoSnapController.TargetSlot.LOW_FENCE));
        telemetry.addData("Snap G1 RB", AutoSnapController.formatTarget(
                blueAlliance, AutoSnapController.TargetSlot.HIGH_FENCE));
    }

    private boolean readAllianceSelection() {
        boolean previousBlue = blueAlliance;
        if (gamepad1.y) {
            Robot.updateAlliance("BLUE");
            blueAlliance = true;
            allianceConfirmed = true;
        } else if (gamepad1.x) {
            Robot.updateAlliance("RED");
            blueAlliance = false;
            allianceConfirmed = true;
        }
        return previousBlue != blueAlliance;
    }

    private void applyStandalonePose() {
        Pose standalonePose = AutoSnapController.standaloneStartPose(blueAlliance);
        follower.setPose(standalonePose);
        autoAimAvailable = true;
        awaitingInitialPinpointPose = true;
        standalonePoseApplied = true;
        if (autoSnap != null && autoSnap.isActive()) {
            autoSnap.cancel("CANCELED (POSE RESET)");
        }
        if (turretTracker != null) {
            turretTracker.resetForPoseChange();
        }
    }

    private void handleStandalonePoseButton() {
        if (gamepad1.aWasPressed()) {
            applyStandalonePose();
        }
    }

    private void updateTurret() {
        if (gamepad2.aWasPressed() && autoAimAvailable) {
            autoAim = !autoAim;
            if (!autoAim) turretTracker.cancelReturnToZero();
        }
        if (gamepad1.backWasPressed()) turretTracker.zeroTurretEncoder();
        boolean driverCenter = gamepad1.dpadDownWasPressed();
        boolean operatorCenter = gamepad2.startWasPressed();
        if (driverCenter || operatorCenter) turretTracker.requestReturnToZero();

        if (gamepad1.dpadLeftWasPressed()) turretTracker.adjustStaticOffsetDeg(-AIM_TRIM_STEP_DEG);
        if (gamepad1.dpadRightWasPressed()) turretTracker.adjustStaticOffsetDeg(AIM_TRIM_STEP_DEG);

        double manualPower = 0.0;
        if (gamepad2.dpad_left && !gamepad2.dpad_right) {
            manualPower = Turret.DEFAULT_TURRET_POWER;
        } else if (gamepad2.dpad_right && !gamepad2.dpad_left) {
            manualPower = -Turret.DEFAULT_TURRET_POWER;
        }

        // Pedro already read Pinpoint in follower.update(). Use the same pose and velocity.
        boolean poseReady = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        Pose pose = poseReady && autoAimAvailable ? follower.pose() : null;
        if (awaitingInitialPinpointPose && PinpointHiveTracker.hasPose(pose)) {
            autoAimAvailable = PinpointHiveTracker.hasFieldPose(pose);
            awaitingInitialPinpointPose = false;
        }
        TurretTracker.AimMode mode = autoAimAvailable && autoAim
                ? TurretTracker.AimMode.PINPOINT_AND_LIMELIGHT : TurretTracker.AimMode.OFF;
        turretTracker.update(pose, pose == null ? null : follower.velocity(),
                new TurretTracker.Inputs(blueAlliance, mode, false, manualPower));
    }

    @Override
    public void stop() {
        try {
            if (autoSnap != null) autoSnap.reset();
            if (follower != null) {
                follower.stop();
                follower.drivetrain.stop();
            }
            if (turretTracker != null) turretTracker.stop();
            if (flowerArm != null) flowerArm.stop();
            robot.shooter.stopShoot();
            robot.intake.stopIntake();
            robot.pollenTracker.clear();
            robot.gate.close();
        } finally {
            Robot.lastKnownPose = null;
            Robot.lastKnownTurretAngleDeg = Double.NaN;
            if (powerMonitor != null) powerMonitor.stop();
        }
    }
}
