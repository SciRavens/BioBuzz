package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * AprilTag-relative Limelight 3A turret tracker with integrated MelonBotics absolute encoder
 * and automatic field-half pipeline switching.
 *
 * <p>Core behavior:
 * <ul>
 *   <li><b>AprilTag-relative tracking</b>: Reads Limelight {@code FiducialResult} 3D poses
 *       ({@code targetPoseCameraSpace} and {@code cameraPoseTargetSpace}) to compute the exact
 *       horizontal bearing and planar distance to the visible AprilTag, then drives the turret
 *       to center the tag.</li>
 *   <li><b>MelonBotics absolute encoder</b>: Reads the analog encoder ({@code "turretEncoder"},
 *       2.75:1 gear ratio), unwraps across 0/360°, enforces ±170° soft limits, supports
 *       calibrating zero ({@link #zeroTurretEncoder()}), and actively drives the turret back to
 *       0° straight ahead ({@link #requestReturnToZero()}).</li>
 *   <li><b>Field-half pipeline switching</b>: Uses the robot's field X position across the 144"
 *       field midline (72" with hysteresis) to automatically switch the Limelight between the
 *       Red-side and Blue-side AprilTag pipelines as the active hive changes during the match.</li>
 * </ul>
 * </p>
 */
public class TurretTracker {

    public enum FieldHalf {
        RED_SIDE,
        BLUE_SIDE
    }

    public static final String DEFAULT_LIMELIGHT_NAME = "limelight";
    public static final String DEFAULT_ENCODER_NAME = "turretEncoder";
    public static final double METERS_TO_INCHES = 39.37007874;

    // MelonBotics absolute encoder defaults (encoder gear : turret gear = 1 : 2.75)
    public static final double DEFAULT_ENCODER_PER_TURRET = 2.75;
    public static final double DEFAULT_ENCODER_DIRECTION = 1.0;
    public static final double DEFAULT_TURRET_LIMIT_DEG = 170.0;
    public static final double DEFAULT_RETURN_TO_ZERO_DEADBAND_DEG = 1.5;

    // Field-half pipeline switching defaults (144x144 FTC field, midline at X = 72 in)
    public static final double FIELD_MIDLINE_X_IN = Robot.FIELD_MIDLINE_X_IN;
    public static final double DEFAULT_FIELD_HALF_HYSTERESIS_IN = 3.0;

    // Turret PD & shaping defaults
    public static final double DEFAULT_KP = 0.025;
    public static final double DEFAULT_KD = 0.004;
    public static final double DEFAULT_DEADBAND_DEG = 1.0;
    public static final double DEFAULT_MIN_POWER = 0.08;
    public static final double DEFAULT_MAX_POWER = 0.55;
    public static final double DEFAULT_MAX_ACCEL_PER_SEC = 2.0;
    public static final double DEFAULT_BEARING_FILTER_ALPHA = 0.65;
    public static final double DEFAULT_STATIC_OFFSET_DEG = 0.0;

    // Gentle distance-based flywheel RPM defaults
    public static final int DEFAULT_BASE_RPM = Shooter.TELEOP_RPM;
    public static final double DEFAULT_REFERENCE_DISTANCE_IN = 72.0;
    public static final double DEFAULT_RPM_PER_INCH = 2.5;
    public static final int DEFAULT_MIN_RPM = 1400;
    public static final int DEFAULT_MAX_RPM = 1650;

    private Limelight3A limelight;
    private AnalogInput turretEncoder;
    private final Turret turret;
    private final Shooter shooter;

    // Field-half & pipeline configuration
    private int redSidePipelineIndex = Robot.PIPELINE_ID_RED;
    private int blueSidePipelineIndex = Robot.PIPELINE_ID_BLUE;
    private FieldHalf activeFieldHalf = FieldHalf.RED_SIDE;
    private boolean autoFieldHalfSwitchEnabled = false;
    private double fieldMidlineXIn = FIELD_MIDLINE_X_IN;
    private double fieldHalfHysteresisIn = DEFAULT_FIELD_HALF_HYSTERESIS_IN;
    private double lastRobotXInches = Double.NaN;

    private String alliance = Robot.currentAlliance;
    private int pipelineIndex = Robot.PIPELINE_ID_RED;
    private int activeLimelightPipeline = -1;
    private long lastPipelineSwitchMs = 0L;
    private String activePipelineType = "UNKNOWN";
    private boolean limelightConnected = false;

    // MelonBotics absolute encoder state
    private boolean encoderConnected = false;
    private double encoderPerTurret = DEFAULT_ENCODER_PER_TURRET;
    private double encoderDirection = DEFAULT_ENCODER_DIRECTION;
    private double turretLimitDeg = DEFAULT_TURRET_LIMIT_DEG;
    private double rawEncoderDeg = 0.0;
    private double rawEncoderVoltage = 0.0;
    private double lastEncoderDeg = 0.0;
    private double unwrappedEncoderDeg = 0.0;
    private double zeroEncoderDeg = 0.0;
    private double turretAngleDeg = 0.0;
    private double targetTurretAngleDeg = 0.0;
    private boolean returningToZero = false;
    private double returnToZeroDeadbandDeg = DEFAULT_RETURN_TO_ZERO_DEADBAND_DEG;

    // Live-tunable aiming parameters
    private double staticOffsetDeg = DEFAULT_STATIC_OFFSET_DEG;
    private double kP = DEFAULT_KP;
    private double kD = DEFAULT_KD;
    private double deadbandDeg = DEFAULT_DEADBAND_DEG;
    private double minPower = DEFAULT_MIN_POWER;
    private double maxPower = DEFAULT_MAX_POWER;
    private double maxAccelPerSec = DEFAULT_MAX_ACCEL_PER_SEC;
    private boolean invertTurretDirection = false;

    // Distance-based flywheel RPM parameters
    private int baseRpm = DEFAULT_BASE_RPM;
    private double referenceDistanceIn = DEFAULT_REFERENCE_DISTANCE_IN;
    private double rpmPerInch = DEFAULT_RPM_PER_INCH;
    private int minRpm = DEFAULT_MIN_RPM;
    private int maxRpm = DEFAULT_MAX_RPM;

    // Latest AprilTag-relative vision state
    private boolean resultValid = false;
    private boolean targetVisible = false;
    private int lockedTagId = -1;
    private final List<Integer> visibleTagIds = new ArrayList<>();

    private double tagRightIn = 0.0;
    private double tagUpIn = 0.0;
    private double tagForwardIn = 0.0;
    private double robotRelTagXIn = 0.0;
    private double robotRelTagZIn = 0.0;
    private double robotRelTagYawDeg = 0.0;

    private double rawTxDeg = 0.0;
    private double rawBearingDeg = 0.0;
    private double filteredBearingDeg = 0.0;
    private double targetArea = 0.0;
    private double aimErrorDeg = 0.0;
    private double distanceInches = 0.0;

    private double commandedTurretPower = 0.0;
    private double lastControlErrorDeg = 0.0;
    private int computedTargetRpm = DEFAULT_BASE_RPM;
    private boolean lockedOnTarget = false;
    private long lastUpdateNs = 0L;

    private double limelightFps = 0.0;
    private double limelightLatencyMs = 0.0;
    private String trackingStatus = "INIT";

    public TurretTracker(HardwareMap hardwareMap, Turret turret, Shooter shooter) {
        this(null, null, hardwareMap, turret, shooter);
    }

    public TurretTracker(Robot robot) {
        this(robot != null ? robot.limelight : null,
             null,
             robot != null ? robot.hardwareMap : null,
             robot != null ? robot.turret : null,
             robot != null ? robot.shooter : null);
    }

    private TurretTracker(Limelight3A existingLimelight,
                          AnalogInput existingEncoder,
                          HardwareMap hardwareMap,
                          Turret turret,
                          Shooter shooter) {
        this.turret = turret;
        this.shooter = shooter;

        if (existingLimelight != null) {
            this.limelight = existingLimelight;
            this.limelightConnected = true;
        } else if (hardwareMap != null) {
            try {
                this.limelight = hardwareMap.get(Limelight3A.class, DEFAULT_LIMELIGHT_NAME);
                this.limelightConnected = true;
            } catch (Exception e) {
                this.limelight = null;
                this.limelightConnected = false;
            }
        }

        if (existingEncoder != null) {
            attachEncoder(existingEncoder);
        } else if (hardwareMap != null) {
            try {
                AnalogInput enc = hardwareMap.get(AnalogInput.class, DEFAULT_ENCODER_NAME);
                attachEncoder(enc);
            } catch (Exception e) {
                this.turretEncoder = null;
                this.encoderConnected = false;
            }
        }

        setAlliance(Robot.currentAlliance);
    }

    private void attachEncoder(AnalogInput encoder) {
        this.turretEncoder = encoder;
        this.encoderConnected = (encoder != null);
        if (this.encoderConnected) {
            double deg = readRawEncoderDegrees();
            this.rawEncoderDeg = deg;
            this.lastEncoderDeg = deg;
            this.unwrappedEncoderDeg = deg;
            this.zeroEncoderDeg = deg;
            this.turretAngleDeg = 0.0;
            this.targetTurretAngleDeg = 0.0;
        }
    }

    /**
     * Starts Limelight polling and switches to the configured pipeline.
     */
    public void start() {
        lastUpdateNs = System.nanoTime();
        if (limelight != null) {
            try {
                limelight.start();
                limelight.pipelineSwitch(pipelineIndex);
            } catch (Exception ignored) {}
        }
    }

    /**
     * Stops Limelight polling and halts the turret.
     */
    public void stop() {
        returningToZero = false;
        if (turret != null) {
            turret.stop();
        }
        commandedTurretPower = 0.0;
        if (limelight != null) {
            try {
                limelight.stop();
            } catch (Exception ignored) {}
        }
    }

    // ── MelonBotics Absolute Encoder & Return-to-Zero Controls ────

    /**
     * Calibrates the MelonBotics absolute encoder so the turret's current physical direction
     * becomes 0.0° (straight forward).
     */
    public void zeroTurretEncoder() {
        if (encoderConnected) {
            updateEncoder();
            zeroEncoderDeg = unwrappedEncoderDeg;
        }
        turretAngleDeg = 0.0;
        targetTurretAngleDeg = 0.0;
        returningToZero = false;
    }

    /**
     * Commands the turret to actively drive back to 0.0° (straight forward) using the
     * MelonBotics absolute encoder. Cancels automatically once centered or on manual override.
     */
    public void requestReturnToZero() {
        if (!encoderConnected) {
            returningToZero = false;
            trackingStatus = "NO ENCODER (CANNOT ZERO)";
            return;
        }
        returningToZero = true;
        targetTurretAngleDeg = 0.0;
        lastControlErrorDeg = turretAngleDeg;
        lockedOnTarget = false;
    }

    /**
     * Cancels an active return-to-zero movement.
     */
    public void cancelReturnToZero() {
        returningToZero = false;
    }

    public boolean isReturningToZero() {
        return returningToZero;
    }

    private void updateEncoder() {
        if (!encoderConnected || turretEncoder == null) {
            return;
        }
        double currentDeg = readRawEncoderDegrees();
        double delta = unwrapEncoderDeltaDeg(currentDeg, lastEncoderDeg);
        unwrappedEncoderDeg += delta;
        lastEncoderDeg = currentDeg;
        rawEncoderDeg = currentDeg;
        turretAngleDeg = computeTurretAngleDeg(
                unwrappedEncoderDeg, zeroEncoderDeg, encoderDirection, encoderPerTurret);
    }

    private double readRawEncoderDegrees() {
        if (turretEncoder == null) {
            return 0.0;
        }
        double voltage = turretEncoder.getVoltage();
        double maxVoltage = turretEncoder.getMaxVoltage();
        rawEncoderVoltage = voltage;
        return computeEncoderDegreesFromVoltage(voltage, maxVoltage);
    }

    // ── Field-Half & Alliance Pipeline Controls ───────────────────

    /**
     * Selects the alliance / field half and immediately switches the Limelight pipeline
     * (BLUE -> Pipeline 3, RED -> Pipeline 2).
     */
    public void setAlliance(String alliance) {
        if ("BLUE".equalsIgnoreCase(alliance)) {
            this.alliance = "BLUE";
            setFieldHalf(FieldHalf.BLUE_SIDE);
        } else {
            this.alliance = "RED";
            setFieldHalf(FieldHalf.RED_SIDE);
        }
    }

    /**
     * Switches the active field half and commands the Limelight to that side's AprilTag pipeline.
     */
    public void setFieldHalf(FieldHalf half) {
        if (half == null) {
            return;
        }
        this.activeFieldHalf = half;
        int desiredPipe = (half == FieldHalf.BLUE_SIDE) ? blueSidePipelineIndex : redSidePipelineIndex;
        setPipelineIndex(desiredPipe);
    }

    /**
     * Updates the active field half based on the robot's field X coordinate (0..144 inches,
     * midline at 72"). When {@code autoFieldHalfSwitchEnabled} is true and the robot crosses
     * into the other half of the field (past the hysteresis band), the Limelight automatically
     * switches to that side's AprilTag pipeline.
     */
    public void updateFieldHalfFromRobotX(double robotXInches) {
        lastRobotXInches = robotXInches;
        if (!autoFieldHalfSwitchEnabled || Double.isNaN(robotXInches)) {
            return;
        }
        FieldHalf nextHalf = determineFieldHalf(
                robotXInches, activeFieldHalf, fieldMidlineXIn, fieldHalfHysteresisIn);
        if (nextHalf != activeFieldHalf) {
            setFieldHalf(nextHalf);
            resetControllerState();
        }
    }

    public void setAutoFieldHalfSwitchEnabled(boolean enabled) {
        this.autoFieldHalfSwitchEnabled = enabled;
    }

    public boolean isAutoFieldHalfSwitchEnabled() {
        return autoFieldHalfSwitchEnabled;
    }

    public void toggleAutoFieldHalfSwitch() {
        this.autoFieldHalfSwitchEnabled = !this.autoFieldHalfSwitchEnabled;
    }

    public void setSidePipelines(int redSidePipeline, int blueSidePipeline) {
        this.redSidePipelineIndex = redSidePipeline;
        this.blueSidePipelineIndex = blueSidePipeline;
        setFieldHalf(activeFieldHalf);
    }

    /**
     * Commands the Limelight to switch to {@code index}.
     */
    public void setPipelineIndex(int index) {
        this.pipelineIndex = index;
        sendPipelineSwitchNow(index);
    }

    private void sendPipelineSwitchNow(int index) {
        lastPipelineSwitchMs = System.currentTimeMillis();
        if (limelight != null) {
            try {
                limelight.pipelineSwitch(index);
            } catch (Exception ignored) {}
        }
    }

    private void ensurePipelineIndex() {
        long now = System.currentTimeMillis();
        if (now - lastPipelineSwitchMs >= 500L) {
            sendPipelineSwitchNow(pipelineIndex);
        }
    }

    public void resetControllerState() {
        filteredBearingDeg = 0.0;
        lastControlErrorDeg = 0.0;
        commandedTurretPower = 0.0;
        lockedOnTarget = false;
    }

    // ── Master Loop Updates ───────────────────────────────────────

    /**
     * Master loop update using the integrated MelonBotics absolute encoder (if connected)
     * and the currently configured field-half pipeline.
     */
    public void update(boolean autoTrackEnabled, boolean autoFlywheelEnabled, double manualPowerOverride) {
        update(autoTrackEnabled, autoFlywheelEnabled, manualPowerOverride, Double.NaN);
    }

    /**
     * Master loop update that also updates automatic field-half pipeline switching from
     * the robot's field X coordinate (0..144 in).
     */
    public void update(boolean autoTrackEnabled,
                       boolean autoFlywheelEnabled,
                       double manualPowerOverride,
                       double robotXInches) {
        long nowNs = System.nanoTime();
        double dtSec = (lastUpdateNs > 0L) ? Math.max(0.001, (nowNs - lastUpdateNs) / 1e9) : 0.02;
        lastUpdateNs = nowNs;

        // 1. Update MelonBotics absolute encoder angle
        updateEncoder();
        double currentAngleForLimit = encoderConnected ? turretAngleDeg : Double.NaN;

        // 2. Auto-switch Limelight pipeline based on which half of the field the robot is on
        if (!Double.isNaN(robotXInches)) {
            updateFieldHalfFromRobotX(robotXInches);
        }

        // 3. Read AprilTag-relative pose from Limelight
        readLimelightAprilTags();

        // 4. Compute gentle distance-adjusted flywheel RPM from 3D AprilTag distance
        if (targetVisible && distanceInches > 1.0) {
            computedTargetRpm = computeDistanceAdjustedRpm(
                    distanceInches, baseRpm, referenceDistanceIn, rpmPerInch, minRpm, maxRpm);
        } else {
            computedTargetRpm = baseRpm;
        }
        if (shooter != null && autoFlywheelEnabled) {
            shooter.setRPM(computedTargetRpm);
        }

        // 5. Manual override takes top priority (and cancels any return-to-zero)
        if (Math.abs(manualPowerOverride) > 1e-3) {
            returningToZero = false;
            resetControllerState();
            double safeManual = applySoftLimit(
                    Math.max(-1.0, Math.min(1.0, manualPowerOverride)),
                    currentAngleForLimit, turretLimitDeg);
            commandedTurretPower = safeManual;
            applyTurretPower(commandedTurretPower);
            trackingStatus = "MANUAL OVERRIDE";
            return;
        }

        // 6. Active Return-to-Zero via MelonBotics absolute encoder
        if (returningToZero) {
            if (!encoderConnected) {
                returningToZero = false;
                commandedTurretPower = 0.0;
                applyTurretPower(0.0);
                trackingStatus = "NO ENCODER (CANNOT ZERO)";
                return;
            }

            // Positive turretAngleDeg is CCW/left; positive error drives CW (+power) back to 0°
            double zeroErrorDeg = turretAngleDeg;
            if (Math.abs(zeroErrorDeg) <= returnToZeroDeadbandDeg) {
                returningToZero = false;
                commandedTurretPower = 0.0;
                lastControlErrorDeg = 0.0;
                applyTurretPower(0.0);
                trackingStatus = "ZEROED (0.0°)";
                return;
            }

            double rawZeroPower = computeTurretPower(
                    zeroErrorDeg, lastControlErrorDeg, commandedTurretPower, dtSec,
                    kP, kD, returnToZeroDeadbandDeg, minPower, maxPower, maxAccelPerSec,
                    invertTurretDirection);
            commandedTurretPower = applySoftLimit(rawZeroPower, currentAngleForLimit, turretLimitDeg);
            lastControlErrorDeg = zeroErrorDeg;
            applyTurretPower(commandedTurretPower);
            trackingStatus = String.format(Locale.US, "ZEROING (%.1f° -> 0°)", turretAngleDeg);
            return;
        }

        // 7. Standby when auto-tracking is disabled
        if (!autoTrackEnabled) {
            commandedTurretPower = 0.0;
            lastControlErrorDeg = aimErrorDeg;
            applyTurretPower(0.0);
            trackingStatus = targetVisible ? "STANDBY (TAG " + lockedTagId + ")" : "STANDBY (NO TAG)";
            return;
        }

        // 8. No AprilTag visible in active side pipeline
        if (!targetVisible) {
            commandedTurretPower = 0.0;
            lockedOnTarget = false;
            applyTurretPower(0.0);
            trackingStatus = limelightConnected
                    ? "NO TAG (" + activeFieldHalf + " PIPE " + pipelineIndex + ")"
                    : "LIMELIGHT DISCONNECTED";
            return;
        }

        // 9. AprilTag-relative closed-loop turret tracking
        double rawPower = computeTurretPower(
                aimErrorDeg, lastControlErrorDeg, commandedTurretPower, dtSec,
                kP, kD, deadbandDeg, minPower, maxPower, maxAccelPerSec, invertTurretDirection);
        commandedTurretPower = applySoftLimit(rawPower, currentAngleForLimit, turretLimitDeg);
        lastControlErrorDeg = aimErrorDeg;
        lockedOnTarget = Math.abs(aimErrorDeg) <= deadbandDeg;

        applyTurretPower(commandedTurretPower);
        trackingStatus = lockedOnTarget
                ? "LOCKED TAG " + lockedTagId
                : "TRACKING TAG " + lockedTagId;
    }

    private void applyTurretPower(double power) {
        if (turret == null) {
            return;
        }
        if (power == 0.0) {
            turret.stop();
        } else {
            turret.turn(power);
        }
    }

    /**
     * Reads AprilTag fiducial results from Limelight 3A and extracts the tag's 3D position
     * relative to the camera ({@code targetPoseCameraSpace}) and the camera's 3D position
     * relative to the tag ({@code cameraPoseTargetSpace}).
     */
    private void readLimelightAprilTags() {
        visibleTagIds.clear();
        targetVisible = false;
        lockedTagId = -1;
        resultValid = false;
        tagRightIn = 0.0;
        tagUpIn = 0.0;
        tagForwardIn = 0.0;
        robotRelTagXIn = 0.0;
        robotRelTagZIn = 0.0;
        robotRelTagYawDeg = 0.0;
        distanceInches = 0.0;

        if (limelight == null) {
            return;
        }

        // Check Limelight status & enforce active side pipeline
        try {
            LLStatus status = limelight.getStatus();
            if (status != null) {
                limelightFps = status.getFps();
                activeLimelightPipeline = status.getPipelineIndex();
                activePipelineType = status.getPipelineType() != null ? status.getPipelineType() : "UNKNOWN";
                if (activeLimelightPipeline != pipelineIndex) {
                    ensurePipelineIndex();
                }
            }
        } catch (Exception ignored) {}

        LLResult result;
        try {
            result = limelight.getLatestResult();
        } catch (Exception e) {
            return;
        }

        if (result == null || !result.isValid()) {
            return;
        }

        resultValid = true;
        limelightLatencyMs = result.getCaptureLatency() + result.getTargetingLatency();
        if (result.getPipelineIndex() != pipelineIndex) {
            ensurePipelineIndex();
        }

        // Select the largest/closest visible AprilTag from the active side's pipeline
        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        LLResultTypes.FiducialResult bestTag = null;
        double bestTagArea = -1.0;
        if (fiducials != null) {
            for (LLResultTypes.FiducialResult fr : fiducials) {
                if (fr == null) continue;
                visibleTagIds.add(fr.getFiducialId());
                double area = fr.getTargetArea();
                if (bestTag == null || area > bestTagArea) {
                    bestTag = fr;
                    bestTagArea = area;
                }
            }
        }

        if (bestTag == null) {
            lockedOnTarget = false;
            targetArea = 0.0;
            return;
        }

        targetVisible = true;
        lockedTagId = bestTag.getFiducialId();
        rawTxDeg = bestTag.getTargetXDegrees();
        targetArea = bestTag.getTargetArea();

        // 1. Tag position relative to camera (targetPoseCameraSpace: +X right, +Y up, +Z forward)
        double tagXMeters = 0.0;
        double tagZMeters = 0.0;
        Pose3D targetPoseCamSpace = bestTag.getTargetPoseCameraSpace();
        if (targetPoseCamSpace != null && targetPoseCamSpace.getPosition() != null) {
            Position tPos = targetPoseCamSpace.getPosition();
            tagXMeters = tPos.x;
            tagZMeters = tPos.z;
            tagRightIn = metersToInches(tPos.x);
            tagUpIn = metersToInches(tPos.y);
            tagForwardIn = metersToInches(tPos.z);
            distanceInches = metersToInches(Math.hypot(tPos.x, tPos.z));
        }

        // 2. Camera/robot position relative to the AprilTag (cameraPoseTargetSpace)
        Pose3D camPoseTargetSpace = bestTag.getCameraPoseTargetSpace();
        if (camPoseTargetSpace != null) {
            if (camPoseTargetSpace.getPosition() != null) {
                Position cPos = camPoseTargetSpace.getPosition();
                robotRelTagXIn = metersToInches(cPos.x);
                robotRelTagZIn = metersToInches(cPos.z);
            }
            if (camPoseTargetSpace.getOrientation() != null) {
                robotRelTagYawDeg = camPoseTargetSpace.getOrientation().getYaw(AngleUnit.DEGREES);
            }
        }

        // 3. Bearing directly from 3D tag-relative position (fallback to 2D tx if Z unavailable)
        rawBearingDeg = computeBearingFromCameraSpace(tagXMeters, tagZMeters, rawTxDeg);
        filteredBearingDeg = DEFAULT_BEARING_FILTER_ALPHA * rawBearingDeg
                + (1.0 - DEFAULT_BEARING_FILTER_ALPHA) * filteredBearingDeg;
        aimErrorDeg = computeAimErrorDeg(filteredBearingDeg, staticOffsetDeg);

        if (encoderConnected) {
            targetTurretAngleDeg = Math.max(-turretLimitDeg,
                    Math.min(turretLimitDeg, turretAngleDeg - aimErrorDeg));
        }
    }

    // ── Pure Calculation Helpers (Unit-Testable) ──────────────────

    public static double metersToInches(double meters) {
        return meters * METERS_TO_INCHES;
    }

    /**
     * Converts MelonBotics analog voltage reading to absolute encoder angle in [0, 360) degrees.
     */
    public static double computeEncoderDegreesFromVoltage(double voltage, double maxVoltage) {
        if (maxVoltage <= 0.0) {
            return 0.0;
        }
        double clamped = Math.max(0.0, Math.min(maxVoltage, voltage));
        return (clamped / maxVoltage) * 360.0;
    }

    /**
     * Computes shortest signed delta across the 0°/360° wrap boundary for continuous unwrapping.
     */
    public static double unwrapEncoderDeltaDeg(double currentDeg, double lastDeg) {
        double delta = currentDeg - lastDeg;
        while (delta > 180.0) delta -= 360.0;
        while (delta < -180.0) delta += 360.0;
        return delta;
    }

    /**
     * Converts unwrapped encoder degrees to turret angle degrees relative to the zero reference.
     */
    public static double computeTurretAngleDeg(double unwrappedEncoderDeg,
                                               double zeroEncoderDeg,
                                               double encoderDirection,
                                               double encoderPerTurret) {
        if (encoderPerTurret == 0.0) {
            return 0.0;
        }
        return encoderDirection * (unwrappedEncoderDeg - zeroEncoderDeg) / encoderPerTurret;
    }

    /**
     * Computes horizontal bearing (degrees, +right / -left) from the AprilTag's 3D position
     * relative to the camera ({@code targetPoseCameraSpace}). Falls back to {@code fallbackTxDeg}
     * if 3D depth {@code tagForwardMeters} is unavailable.
     */
    public static double computeBearingFromCameraSpace(double tagRightMeters,
                                                       double tagForwardMeters,
                                                       double fallbackTxDeg) {
        if (tagForwardMeters > 0.05) {
            return Math.toDegrees(Math.atan2(tagRightMeters, tagForwardMeters));
        }
        return fallbackTxDeg;
    }

    /**
     * Computes aim error in degrees relative to the AprilTag bearing and optional static trim.
     */
    public static double computeAimErrorDeg(double bearingDeg, double staticOffsetDeg) {
        return bearingDeg - staticOffsetDeg;
    }

    /**
     * Determines which half of the 144" field the robot is on, with a hysteresis deadband
     * around the midline (72") to prevent pipeline flickering on the center line.
     */
    public static FieldHalf determineFieldHalf(double robotXInches,
                                               FieldHalf currentHalf,
                                               double midlineXInches,
                                               double hysteresisInches) {
        double safeHyst = Math.max(0.0, hysteresisInches);
        if (currentHalf == FieldHalf.BLUE_SIDE) {
            return (robotXInches < midlineXInches - safeHyst) ? FieldHalf.RED_SIDE : FieldHalf.BLUE_SIDE;
        }
        if (currentHalf == FieldHalf.RED_SIDE) {
            return (robotXInches > midlineXInches + safeHyst) ? FieldHalf.BLUE_SIDE : FieldHalf.RED_SIDE;
        }
        return (robotXInches >= midlineXInches) ? FieldHalf.BLUE_SIDE : FieldHalf.RED_SIDE;
    }

    public static int computeDistanceAdjustedRpm(double distanceIn,
                                                 int baseRpm,
                                                 double refDistanceIn,
                                                 double rpmPerInch,
                                                 int minRpm,
                                                 int maxRpm) {
        double raw = baseRpm + (distanceIn - refDistanceIn) * rpmPerInch;
        double clamped = Math.max(minRpm, Math.min(maxRpm, raw));
        return (int) Math.round(clamped);
    }

    public static double computeTurretPower(double errorDeg,
                                            double prevErrorDeg,
                                            double prevPower,
                                            double dtSec,
                                            double kP,
                                            double kD,
                                            double deadbandDeg,
                                            double minPower,
                                            double maxPower,
                                            double maxAccelPerSec,
                                            boolean invertDirection) {
        if (Math.abs(errorDeg) <= deadbandDeg) {
            return 0.0;
        }

        double safeDt = Math.max(0.001, dtSec);
        double derivative = (errorDeg - prevErrorDeg) / safeDt;
        double rawPower = (kP * errorDeg) + (kD * derivative);

        if (invertDirection) {
            rawPower = -rawPower;
        }

        if (Math.abs(rawPower) > 1e-4 && Math.abs(rawPower) < minPower) {
            rawPower = Math.signum(rawPower) * minPower;
        }

        rawPower = Math.max(-maxPower, Math.min(maxPower, rawPower));

        double maxDelta = Math.max(0.01, maxAccelPerSec * safeDt);
        double delta = rawPower - prevPower;
        if (Math.abs(delta) > maxDelta) {
            rawPower = prevPower + Math.signum(delta) * maxDelta;
        }

        return rawPower;
    }

    public static double applySoftLimit(double power, double currentTurretDeg, double turretLimitDeg) {
        if (Double.isNaN(currentTurretDeg) || Double.isInfinite(turretLimitDeg) || turretLimitDeg <= 0.0) {
            return power;
        }
        if (currentTurretDeg <= -turretLimitDeg && power > 0.0) {
            return 0.0;
        }
        if (currentTurretDeg >= turretLimitDeg && power < 0.0) {
            return 0.0;
        }
        return power;
    }

    // ── Live-Tuning Getters & Setters ─────────────────────────────

    public double getStaticOffsetDeg() { return staticOffsetDeg; }
    public void setStaticOffsetDeg(double deg) { this.staticOffsetDeg = deg; }
    public void adjustStaticOffsetDeg(double deltaDeg) { this.staticOffsetDeg += deltaDeg; }

    public boolean isInvertTurretDirection() { return invertTurretDirection; }
    public void setInvertTurretDirection(boolean invert) { this.invertTurretDirection = invert; }
    public void toggleInvertTurretDirection() { this.invertTurretDirection = !this.invertTurretDirection; }

    public double getTurretLimitDeg() { return turretLimitDeg; }
    public void setTurretLimitDeg(double limitDeg) { this.turretLimitDeg = Math.abs(limitDeg); }

    public double getEncoderPerTurret() { return encoderPerTurret; }
    public void setEncoderPerTurret(double ratio) { this.encoderPerTurret = ratio; }

    public double getEncoderDirection() { return encoderDirection; }
    public void setEncoderDirection(double dir) { this.encoderDirection = (dir >= 0) ? 1.0 : -1.0; }

    public int getBaseRpm() { return baseRpm; }
    public void setBaseRpm(int baseRpm) { this.baseRpm = baseRpm; }
    public double getRpmPerInch() { return rpmPerInch; }
    public void setRpmPerInch(double rpmPerInch) { this.rpmPerInch = rpmPerInch; }

    // ── State Accessors ───────────────────────────────────────────

    public String getAlliance() { return alliance; }
    public FieldHalf getActiveFieldHalf() { return activeFieldHalf; }
    public int getPipelineIndex() { return pipelineIndex; }
    public int getActiveLimelightPipeline() { return activeLimelightPipeline; }
    public boolean isLimelightConnected() { return limelightConnected; }
    public boolean isEncoderConnected() { return encoderConnected; }
    public double getTurretAngleDeg() { return turretAngleDeg; }
    public double getTargetTurretAngleDeg() { return targetTurretAngleDeg; }
    public double getRawEncoderDeg() { return rawEncoderDeg; }
    public double getRawEncoderVoltage() { return rawEncoderVoltage; }
    public boolean isResultValid() { return resultValid; }
    public boolean isTargetVisible() { return targetVisible; }
    public int getLockedTagId() { return lockedTagId; }
    public List<Integer> getVisibleTagIds() { return Collections.unmodifiableList(visibleTagIds); }
    public double getRawTxDeg() { return rawTxDeg; }
    public double getRawBearingDeg() { return rawBearingDeg; }
    public double getFilteredBearingDeg() { return filteredBearingDeg; }
    public double getTagRightIn() { return tagRightIn; }
    public double getTagForwardIn() { return tagForwardIn; }
    public double getRobotRelTagXIn() { return robotRelTagXIn; }
    public double getRobotRelTagZIn() { return robotRelTagZIn; }
    public double getRobotRelTagYawDeg() { return robotRelTagYawDeg; }
    public double getTargetArea() { return targetArea; }
    public double getAimErrorDeg() { return aimErrorDeg; }
    public double getDistanceInches() { return distanceInches; }
    public double getCommandedTurretPower() { return commandedTurretPower; }
    public int getComputedTargetRpm() { return computedTargetRpm; }
    public boolean isLockedOnTarget() { return lockedOnTarget; }
    public String getTrackingStatus() { return trackingStatus; }

    /**
     * Emits Limelight AprilTag-relative, field-half pipeline, MelonBotics encoder,
     * and distance-RPM telemetry.
     */
    public void addTelemetry(Telemetry telemetry) {
        if (telemetry == null) return;

        telemetry.addLine("=== APRILTAG TURRET TRACKER ===");
        telemetry.addData("Status", "%s (LL: %s | %.0f FPS | %.1f ms)",
                trackingStatus,
                limelightConnected ? "OK" : "NOT FOUND",
                limelightFps, limelightLatencyMs);
        telemetry.addData("Field Half", "%s | AutoHalf=%s | RobotX=%s | Pipe=%d (LL=%d %s)",
                activeFieldHalf,
                autoFieldHalfSwitchEnabled ? "ON" : "OFF",
                Double.isNaN(lastRobotXInches) ? "--" : String.format(Locale.US, "%.1f\"", lastRobotXInches),
                pipelineIndex, activeLimelightPipeline, activePipelineType);
        telemetry.addData("AprilTag", "Visible=%s | ID=%d | All=%s",
                targetVisible ? "YES" : "NO",
                lockedTagId,
                visibleTagIds.isEmpty() ? "NONE" : visibleTagIds.toString());
        telemetry.addData("Tag Rel Cam", String.format(Locale.US,
                "X=%.1f\" Z=%.1f\" | bearing=%.2f° (filt %.2f°) | tx=%.2f°",
                tagRightIn, tagForwardIn, rawBearingDeg, filteredBearingDeg, rawTxDeg));
        telemetry.addData("Cam Rel Tag", String.format(Locale.US,
                "X=%.1f\" Z=%.1f\" | yaw=%.1f°",
                robotRelTagXIn, robotRelTagZIn, robotRelTagYawDeg));
        telemetry.addData("Melon Encoder", encoderConnected
                ? String.format(Locale.US, "angle=%.1f° / ±%.0f° (raw=%.1f° %.2fV)%s",
                        turretAngleDeg, turretLimitDeg, rawEncoderDeg, rawEncoderVoltage,
                        returningToZero ? " [ZEROING]" : "")
                : "NOT CONNECTED");
        telemetry.addData("Turret Aim", String.format(Locale.US,
                "err=%.2f° | offset=%.2f° | pwr=%.3f | inv=%s | %s",
                aimErrorDeg, staticOffsetDeg, commandedTurretPower,
                invertTurretDirection ? "YES" : "NO",
                lockedOnTarget ? "LOCKED" : "MOVING"));

        int rpmDelta = computedTargetRpm - baseRpm;
        double actualVel = (shooter != null) ? shooter.getVelocity() : 0.0;
        telemetry.addData("Distance & RPM", String.format(Locale.US,
                "dist=%.1f in | target=%d RPM (%+d) | actual=%.1f",
                distanceInches, computedTargetRpm, rpmDelta, actualVel));
    }
}
