package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Interactive test and tuning OpMode for the Limelight 3A {@link TurretTracker}.
 *
 * <p>Controls (Gamepad 1):
 * <ul>
 *   <li><b>A</b>: Toggle Auto Turret Tracking ON / OFF (starts OFF for safety)</li>
 *   <li><b>B</b>: Toggle Distance-Adjusted Flywheel ON / OFF (starts OFF for safety)</li>
 *   <li><b>X / Y</b>: Switch target alliance to RED (Tag 24) / BLUE (Tag 20)</li>
 *   <li><b>D-Pad Left / Right</b>: Adjust staticOffsetDeg by -0.5° / +0.5°</li>
 *   <li><b>D-Pad Up / Down</b>: Adjust angleOffsetGain by +0.02 / -0.02</li>
 *   <li><b>Left Bumper / Right Bumper</b>: Manual turret CCW / CW override (momentary)</li>
 *   <li><b>Left Stick Button</b>: Toggle turret tracking direction invert</li>
 * </ul>
 * </p>
 */
@TeleOp(name = "Turret Tracker Test", group = "Test")
public class TurretTrackerTest extends OpMode {

    private static final double STATIC_OFFSET_STEP_DEG = 0.5;
    private static final double ANGLE_GAIN_STEP = 0.02;
    private static final double MANUAL_NUDGE_POWER = 0.35;

    private Robot robot;
    private TurretTracker tracker;

    private boolean autoTrackEnabled = false;
    private boolean autoFlywheelEnabled = false;

    // Edge-detection latches
    private boolean prevA = false;
    private boolean prevB = false;
    private boolean prevX = false;
    private boolean prevY = false;
    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;
    private boolean prevDpadLeft = false;
    private boolean prevDpadRight = false;
    private boolean prevLeftStickBtn = false;

    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(20);
        robot = new Robot(hardwareMap, telemetry);
        tracker = new TurretTracker(robot);
        tracker.start();

        telemetry.addLine("Turret Tracker Test Ready");
        telemetry.addLine("A: Track ON/OFF | B: Flywheel ON/OFF | X: RED | Y: BLUE");
        telemetry.addLine("D-Pad L/R: Static Offset | U/D: Angle Gain | LB/RB: Manual | L3: Invert");
        telemetry.update();
    }

    @Override
    public void start() {
        robot.cargoTracker.resetPowerMonitor();
        tracker.resetControllerState();
    }

    @Override
    public void loop() {
        // ── Rising-edge button toggles ────────────────────────────
        if (gamepad1.a && !prevA) {
            autoTrackEnabled = !autoTrackEnabled;
            if (!autoTrackEnabled) {
                robot.turret.stop();
                tracker.resetControllerState();
            }
        }
        prevA = gamepad1.a;

        if (gamepad1.b && !prevB) {
            autoFlywheelEnabled = !autoFlywheelEnabled;
            if (!autoFlywheelEnabled) {
                robot.shooter.stopShoot();
            }
        }
        prevB = gamepad1.b;

        if (gamepad1.x && !prevX) {
            Robot.updateAlliance("RED");
            tracker.setAlliance("RED");
        }
        prevX = gamepad1.x;

        if (gamepad1.y && !prevY) {
            Robot.updateAlliance("BLUE");
            tracker.setAlliance("BLUE");
        }
        prevY = gamepad1.y;

        if (gamepad1.dpad_left && !prevDpadLeft) {
            tracker.adjustStaticOffsetDeg(-STATIC_OFFSET_STEP_DEG);
        }
        prevDpadLeft = gamepad1.dpad_left;

        if (gamepad1.dpad_right && !prevDpadRight) {
            tracker.adjustStaticOffsetDeg(STATIC_OFFSET_STEP_DEG);
        }
        prevDpadRight = gamepad1.dpad_right;

        if (gamepad1.dpad_up && !prevDpadUp) {
            tracker.adjustAngleOffsetGain(ANGLE_GAIN_STEP);
        }
        prevDpadUp = gamepad1.dpad_up;

        if (gamepad1.dpad_down && !prevDpadDown) {
            tracker.adjustAngleOffsetGain(-ANGLE_GAIN_STEP);
        }
        prevDpadDown = gamepad1.dpad_down;

        if (gamepad1.left_stick_button && !prevLeftStickBtn) {
            tracker.toggleInvertTurretDirection();
            tracker.resetControllerState();
        }
        prevLeftStickBtn = gamepad1.left_stick_button;

        // ── Manual turret nudge override (LB = CCW, RB = CW) ──────
        double manualOverride = 0.0;
        if (gamepad1.left_bumper && !gamepad1.right_bumper) {
            manualOverride = -MANUAL_NUDGE_POWER;
        } else if (gamepad1.right_bumper && !gamepad1.left_bumper) {
            manualOverride = MANUAL_NUDGE_POWER;
        }

        // ── Update tracker & power monitor ────────────────────────
        tracker.update(autoTrackEnabled, autoFlywheelEnabled, manualOverride);
        robot.cargoTracker.updatePowerMonitor();

        // ── Telemetry ─────────────────────────────────────────────
        telemetry.addData("Mode", "Alliance=%s | AutoTrack=%s | AutoFlywheel=%s",
                Robot.currentAlliance,
                autoTrackEnabled ? "ON" : "OFF",
                autoFlywheelEnabled ? "ON" : "OFF");
        tracker.addTelemetry(telemetry);
        telemetry.addLine("--- CONTROLS ---");
        telemetry.addLine("A: Track | B: Flywheel | X/Y: RED/BLUE | L3: Invert");
        telemetry.addLine("D-Pad L/R: StaticOffset ±0.5° | U/D: AngleGain ±0.02 | LB/RB: Manual");
        telemetry.addData("Battery", "%.2f V | Total %.2f A (%.1f W)",
                robot.cargoTracker.getBusVoltage(),
                robot.cargoTracker.getTotalHubAmps(),
                robot.cargoTracker.getTotalWatts());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (tracker != null) {
            tracker.stop();
        }
        if (robot != null) {
            robot.turret.stop();
            robot.shooter.stopShoot();
        }
    }
}
