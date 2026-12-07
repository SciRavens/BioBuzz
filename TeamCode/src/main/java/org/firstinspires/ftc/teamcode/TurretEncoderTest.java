package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

/**
 * Tests the absolute (analog) bore encoder on the turret.
 *
 * The encoder gear (1) drives the turret gear (2.75), so the encoder turns 2.75x for every
 * turret revolution. One encoder revolution (0-360 deg) is only 360 / 2.75 = 130.9 deg of turret,
 * so the encoder angle is unwrapped across its 0/360 wrap to track the full turret travel.
 * Start with the turret at a known position: the angle is shown relative to where it was at
 * init (or the last zero).
 *
 * Gamepad 1:
 *   D-Pad Left / Right : rotate turret (same directions as teleop)
 *   D-Pad Up / Down    : turret test power +/- 0.05
 *   X                  : zero the turret angle here
 *   Y                  : flip the encoder direction (if the angle goes negative when it should be positive)
 */
@TeleOp(name = "Turret Encoder Test", group = "Test")
public class TurretEncoderTest extends OpMode {

    // Name of the analog port in the Robot Configuration the encoder signal is plugged into.
    private static final String ENCODER_NAME = "turretEncoder";
    // Encoder gear teeth : turret gear teeth = 1 : 2.75, so the encoder spins 2.75x faster.
    private static final double ENCODER_PER_TURRET = 2.75;

    private Turret turret;
    private AnalogInput encoder;

    private double testPower = Turret.DEFAULT_TURRET_POWER;
    private double direction = 1.0;

    private double lastEncoderDeg;
    private double unwrappedEncoderDeg = 0;
    private double zeroEncoderDeg = 0;
    private boolean lastUp, lastDown, lastX, lastY;

    @Override
    public void init() {
        turret = new Turret(hardwareMap);
        encoder = hardwareMap.get(AnalogInput.class, ENCODER_NAME);
        lastEncoderDeg = readEncoderDegrees();
        unwrappedEncoderDeg = lastEncoderDeg;
        zeroEncoderDeg = unwrappedEncoderDeg;

        telemetry.addLine("Turret Encoder Test ready");
        telemetry.addLine("Dpad L/R: rotate | Dpad U/D: power | X: zero | Y: flip direction");
        telemetry.update();
    }

    @Override
    public void loop() {
        // ---- Turret control ----
        if (gamepad1.dpad_up && !lastUp) testPower = Math.min(1.0, testPower + 0.05);
        if (gamepad1.dpad_down && !lastDown) testPower = Math.max(0.05, testPower - 0.05);
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        if (gamepad1.dpad_left && !gamepad1.dpad_right) {
            turret.turn(testPower);
        } else if (gamepad1.dpad_right && !gamepad1.dpad_left) {
            turret.turn(-testPower);
        } else {
            turret.stop();
        }

        // ---- Encoder tracking (unwrap across the 0/360 wrap) ----
        double encoderDeg = readEncoderDegrees();
        double delta = encoderDeg - lastEncoderDeg;
        if (delta > 180) delta -= 360;
        if (delta < -180) delta += 360;
        unwrappedEncoderDeg += delta;
        lastEncoderDeg = encoderDeg;

        if (gamepad1.x && !lastX) zeroEncoderDeg = unwrappedEncoderDeg;
        if (gamepad1.y && !lastY) {
            direction = -direction;
            zeroEncoderDeg = unwrappedEncoderDeg;
        }
        lastX = gamepad1.x;
        lastY = gamepad1.y;

        double turretDeg = direction * (unwrappedEncoderDeg - zeroEncoderDeg) / ENCODER_PER_TURRET;

        telemetry.addData("Turret angle (deg)", "%.2f", turretDeg);
        telemetry.addData("Turret revolutions", "%.3f", turretDeg / 360.0);
        telemetry.addLine("--- raw ---");
        telemetry.addData("Encoder angle (deg, 0-360)", "%.2f", encoderDeg);
        telemetry.addData("Encoder voltage", "%.3f V", encoder.getVoltage());
        telemetry.addData("Encoder unwrapped (deg)", "%.2f", unwrappedEncoderDeg - zeroEncoderDeg);
        telemetry.addData("Test power", "%.2f", testPower);
        telemetry.addData("Direction", direction > 0 ? "normal" : "flipped");
        telemetry.update();
    }

    /** Absolute encoder angle in degrees, 0-360, from the analog voltage. */
    private double readEncoderDegrees() {
        return encoder.getVoltage() / encoder.getMaxVoltage() * 360.0;
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
    }
}
