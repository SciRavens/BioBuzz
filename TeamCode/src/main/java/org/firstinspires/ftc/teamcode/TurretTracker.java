package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

/**
 * Limelight 3A turret tracker mounted on the rotating turret.
 *
 * <p>Responsibilities:
 * <ul>
 *   <li>Reads Limelight 3A AprilTag detections and reports whether any desired Hive tag(s) are visible.</li>
 *   <li>Computes and reports the field coordinates (inches) of the center of the Limelight's vision.</li>
 *   <li>Rotates the turret toward the Hive/basket using an angle-dependent offset
 *       ({@code staticOffsetDeg + angleOffsetGain * tagYawDeg}) to compensate for viewing angle.</li>
 *   <li>Gently adjusts flywheel target RPM based on tag distance within tight bounds.</li>
 * </ul>
 * </p>
 */
public class TurretTracker {

    public static final String DEFAULT_LIMELIGHT_NAME = "limelight";
    public static final int DEFAULT_PIPELINE_INDEX = 0;
    public static final double METERS_TO_INCHES = 39.37007874;

    // Turret PD & shaping defaults (tunable live in TurretTrackerTest)
    public static final double DEFAULT_KP = 0.025;
    public static final double DEFAULT_KD = 0.004;
    public static final double DEFAULT_DEADBAND_DEG = 1.0;
    public static final double DEFAULT_MIN_POWER = 0.08;
    public static final double DEFAULT_MAX_POWER = 0.55;
    public static final double DEFAULT_MAX_ACCEL_PER_SEC = 2.0;
    public static final double DEFAULT_TX_FILTER_ALPHA = 0.65;

    // Angle-dependent Hive offset defaults (tunable live in TurretTrackerTest)
    public static final double DEFAULT_STATIC_OFFSET_DEG = 0.0;
    public static final double DEFAULT_ANGLE_OFFSET_GAIN = 0.08;

    // Gentle distance-based flywheel RPM defaults (limited shooting distance window)
    public static final int DEFAULT_BASE_RPM = Shooter.TELEOP_RPM;
    public static final double DEFAULT_REFERENCE_DISTANCE_IN = 72.0;
    public static final double DEFAULT_RPM_PER_INCH = 2.5;
    public static final int DEFAULT_MIN_RPM = 1400;
    public static final int DEFAULT_MAX_RPM = 1650;

    private Limelight3A limelight;
    private final Turret turret;
    private final Shooter shooter;

    private final Set<Integer> desiredTagIds = new LinkedHashSet<>();
    private int pipelineIndex = DEFAULT_PIPELINE_INDEX;
    private boolean limelightConnected = false;

    // Live-tunable aiming parameters
    private double staticOffsetDeg = DEFAULT_STATIC_OFFSET_DEG;
    private double angleOffsetGain = DEFAULT_ANGLE_OFFSET_GAIN;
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

    // Latest vision & tracking state
    private boolean resultValid = false;
    private boolean desiredTagVisible = false;
    private int lockedTagId = -1;
    private final List<Integer> visibleTagIds = new ArrayList<>();

    private double rawTxDeg = 0.0;
    private double filteredTxDeg = 0.0;
    private double rawTyDeg = 0.0;
    private double tagYawDeg = 0.0;
    private double totalOffsetDeg = 0.0;
    private double aimErrorDeg = 0.0;
    private double distanceInches = 0.0;

    private boolean hasFieldPose = false;
    private double robotFieldXIn = 0.0;
    private double robotFieldYIn = 0.0;
    private double robotFieldYawDeg = 0.0;
    private double visionCenterFieldXIn = 0.0;
    private double visionCenterFieldYIn = 0.0;

    private double commandedTurretPower = 0.0;
    private double lastAimErrorDeg = 0.0;
    private int computedTargetRpm = DEFAULT_BASE_RPM;
    private boolean lockedOnTarget = false;
    private long lastUpdateNs = 0L;

    private double limelightFps = 0.0;
    private double limelightLatencyMs = 0.0;
    private String trackingStatus = "INIT";

    public TurretTracker(HardwareMap hardwareMap, Turret turret, Shooter shooter) {
        this.turret = turret;
        this.shooter = shooter;
        setAlliance(Robot.currentAlliance);

        if (hardwareMap != null) {
            try {
                limelight = hardwareMap.get(Limelight3A.class, DEFAULT_LIMELIGHT_NAME);
                limelight.pipelineSwitch(pipelineIndex);
                limelightConnected = true;
            } catch (Exception e) {
                limelight = null;
                limelightConnected = false;
            }
        }
    }

    public TurretTracker(Robot robot) {
        this(robot != null ? robot.hardwareMap : null,
             robot != null ? robot.turret : null,
             robot != null ? robot.shooter : null);
    }

    /**
     * Starts Limelight polling. Must be called in init() or start() before update().
     */
    public void start() {
        lastUpdateNs = System.nanoTime();
        if (limelight != null) {
            try {
                limelight.pipelineSwitch(pipelineIndex);
                limelight.start();
            } catch (Exception ignored) {}
        }
    }

    /**
     * Stops Limelight polling and halts the turret.
     */
    public void stop() {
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

    public void setAlliance(String alliance) {
        desiredTagIds.clear();
        if ("BLUE".equalsIgnoreCase(alliance)) {
            desiredTagIds.add(Robot.BLUE_TARGET_TAG_ID);
        } else {
            desiredTagIds.add(Robot.RED_TARGET_TAG_ID);
        }
    }

    public void setDesiredTagIds(int... tagIds) {
        desiredTagIds.clear();
        if (tagIds != null) {
            for (int id : tagIds) {
                desiredTagIds.add(id);
            }
        }
    }

    public void setPipelineIndex(int index) {
        this.pipelineIndex = index;
        if (limelight != null) {
            try {
                limelight.pipelineSwitch(index);
            } catch (Exception ignored) {}
        }
    }

    public void resetControllerState() {
        filteredTxDeg = 0.0;
        lastAimErrorDeg = 0.0;
        commandedTurretPower = 0.0;
        lockedOnTarget = false;
    }

    /**
     * Master loop update.
     *
     * @param autoTrackEnabled    if true, rotates turret automatically when desired tag is visible
     * @param autoFlywheelEnabled if true, commands distance-adjusted RPM to the shooter
     * @param manualPowerOverride non-zero manual power overrides auto-tracking while held
     */
    public void update(boolean autoTrackEnabled, boolean autoFlywheelEnabled, double manualPowerOverride) {
        long nowNs = System.nanoTime();
        double dtSec = (lastUpdateNs > 0L) ? Math.max(0.001, (nowNs - lastUpdateNs) / 1e9) : 0.02;
        lastUpdateNs = nowNs;

        readLimelight();

        // Compute gentle distance-adjusted RPM
        if (desiredTagVisible && distanceInches > 1.0) {
            computedTargetRpm = computeDistanceAdjustedRpm(
                    distanceInches, baseRpm, referenceDistanceIn, rpmPerInch, minRpm, maxRpm);
        } else {
            computedTargetRpm = baseRpm;
        }

        // Command flywheel if enabled
        if (shooter != null && autoFlywheelEnabled) {
            shooter.setRPM(computedTargetRpm);
        }

        // Command turret: manual override takes priority
        if (Math.abs(manualPowerOverride) > 1e-3) {
            resetControllerState();
            commandedTurretPower = Math.max(-1.0, Math.min(1.0, manualPowerOverride));
            if (turret != null) {
                turret.turn(commandedTurretPower);
            }
            trackingStatus = "MANUAL OVERRIDE";
            return;
        }

        if (!autoTrackEnabled) {
            commandedTurretPower = 0.0;
            lastAimErrorDeg = aimErrorDeg;
            if (turret != null) {
                turret.stop();
            }
            trackingStatus = desiredTagVisible ? "STANDBY (TAG SEEN)" : "STANDBY (NO TAG)";
            return;
        }

        if (!desiredTagVisible) {
            commandedTurretPower = 0.0;
            lockedOnTarget = false;
            if (turret != null) {
                turret.stop();
            }
            trackingStatus = limelightConnected ? "SEARCHING / NO DESIRED TAG" : "LIMELIGHT DISCONNECTED";
            return;
        }

        commandedTurretPower = computeTurretPower(
                aimErrorDeg, lastAimErrorDeg, commandedTurretPower, dtSec,
                kP, kD, deadbandDeg, minPower, maxPower, maxAccelPerSec, invertTurretDirection);
        lastAimErrorDeg = aimErrorDeg;
        lockedOnTarget = Math.abs(aimErrorDeg) <= deadbandDeg;

        if (turret != null) {
            if (commandedTurretPower == 0.0) {
                turret.stop();
            } else {
                turret.turn(commandedTurretPower);
            }
        }
        trackingStatus = lockedOnTarget ? "LOCKED ON HIVE" : "TRACKING TAG " + lockedTagId;
    }

    private void readLimelight() {
        visibleTagIds.clear();
        desiredTagVisible = false;
        lockedTagId = -1;
        resultValid = false;
        hasFieldPose = false;

        if (limelight == null) {
            return;
        }

        try {
            LLStatus status = limelight.getStatus();
            if (status != null) {
                limelightFps = status.getFps();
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

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        LLResultTypes.FiducialResult bestDesired = null;
        double bestArea = -1.0;

        if (fiducials != null) {
            for (LLResultTypes.FiducialResult fr : fiducials) {
                if (fr == null) continue;
                int id = fr.getFiducialId();
                visibleTagIds.add(id);
                if (desiredTagIds.isEmpty() || desiredTagIds.contains(id)) {
                    double area = fr.getTargetArea();
                    if (bestDesired == null || area > bestArea) {
                        bestDesired = fr;
                        bestArea = area;
                    }
                }
            }
        }

        // Field pose of robot/camera from Limelight botpose (meters -> inches)
        Pose3D fieldPose = result.getBotpose();
        if (fieldPose == null && bestDesired != null) {
            fieldPose = bestDesired.getRobotPoseFieldSpace();
        }
        if (fieldPose != null && fieldPose.getPosition() != null) {
            Position pos = fieldPose.getPosition();
            if (Math.abs(pos.x) > 1e-5 || Math.abs(pos.y) > 1e-5 || Math.abs(pos.z) > 1e-5) {
                robotFieldXIn = metersToInches(pos.x);
                robotFieldYIn = metersToInches(pos.y);
                YawPitchRollAngles orient = fieldPose.getOrientation();
                robotFieldYawDeg = (orient != null) ? orient.getYaw(AngleUnit.DEGREES) : 0.0;
                hasFieldPose = true;
            }
        }

        if (bestDesired != null) {
            desiredTagVisible = true;
            lockedTagId = bestDesired.getFiducialId();
            rawTxDeg = bestDesired.getTargetXDegrees();
            rawTyDeg = bestDesired.getTargetYDegrees();
            filteredTxDeg = DEFAULT_TX_FILTER_ALPHA * rawTxDeg
                    + (1.0 - DEFAULT_TX_FILTER_ALPHA) * filteredTxDeg;

            // Camera viewing angle relative to tag face (0 deg = looking straight at tag)
            Pose3D camPoseTargetSpace = bestDesired.getCameraPoseTargetSpace();
            if (camPoseTargetSpace != null && camPoseTargetSpace.getOrientation() != null) {
                tagYawDeg = camPoseTargetSpace.getOrientation().getYaw(AngleUnit.DEGREES);
            } else {
                tagYawDeg = 0.0;
            }

            // Distance from camera to tag in inches
            Pose3D targetPoseCamSpace = bestDesired.getTargetPoseCameraSpace();
            if (targetPoseCamSpace != null && targetPoseCamSpace.getPosition() != null) {
                Position tPos = targetPoseCamSpace.getPosition();
                distanceInches = metersToInches(Math.hypot(tPos.x, tPos.z));
            } else {
                distanceInches = 0.0;
            }

            totalOffsetDeg = computeTotalOffsetDeg(staticOffsetDeg, angleOffsetGain, tagYawDeg);
            aimErrorDeg = computeAimErrorDeg(filteredTxDeg, staticOffsetDeg, angleOffsetGain, tagYawDeg);

            if (hasFieldPose) {
                double projDist = (distanceInches > 1.0) ? distanceInches : DEFAULT_REFERENCE_DISTANCE_IN;
                double[] centerField = computeVisionCenterField(
                        robotFieldXIn, robotFieldYIn, robotFieldYawDeg, projDist);
                visionCenterFieldXIn = centerField[0];
                visionCenterFieldYIn = centerField[1];
            }
        } else {
            lockedOnTarget = false;
            if (hasFieldPose) {
                double[] centerField = computeVisionCenterField(
                        robotFieldXIn, robotFieldYIn, robotFieldYawDeg, DEFAULT_REFERENCE_DISTANCE_IN);
                visionCenterFieldXIn = centerField[0];
                visionCenterFieldYIn = centerField[1];
            }
        }
    }

    // ── Pure Calculation Helpers (Unit-Testable) ──────────────────

    public static double metersToInches(double meters) {
        return meters * METERS_TO_INCHES;
    }

    /**
     * Computes total horizontal offset (degrees) combining static mounting/basket offset
     * and an angle-of-incidence term proportional to {@code tagYawDeg}.
     */
    public static double computeTotalOffsetDeg(double staticOffsetDeg,
                                               double angleOffsetGain,
                                               double tagYawDeg) {
        return staticOffsetDeg + (angleOffsetGain * tagYawDeg);
    }

    /**
     * Computes effective aiming error in degrees: {@code txDeg - totalOffsetDeg}.
     */
    public static double computeAimErrorDeg(double txDeg,
                                            double staticOffsetDeg,
                                            double angleOffsetGain,
                                            double tagYawDeg) {
        return txDeg - computeTotalOffsetDeg(staticOffsetDeg, angleOffsetGain, tagYawDeg);
    }

    /**
     * Projects the center of the camera's optical axis into field coordinates (inches).
     *
     * @return {@code double[]{visionCenterXIn, visionCenterYIn}}
     */
    public static double[] computeVisionCenterField(double camFieldXIn,
                                                    double camFieldYIn,
                                                    double camYawDeg,
                                                    double distanceIn) {
        double yawRad = Math.toRadians(camYawDeg);
        double vx = camFieldXIn + distanceIn * Math.cos(yawRad);
        double vy = camFieldYIn + distanceIn * Math.sin(yawRad);
        return new double[]{vx, vy};
    }

    /**
     * Gently adjusts flywheel RPM based on distance, clamped to {@code [minRpm, maxRpm]}.
     */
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

    /**
     * Computes bounded, rate-limited PD turret power with deadband and static-friction floor.
     */
    public static double computeTurretPower(double aimErrorDeg,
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
        if (Math.abs(aimErrorDeg) <= deadbandDeg) {
            return 0.0;
        }

        double safeDt = Math.max(0.001, dtSec);
        double derivative = (aimErrorDeg - prevErrorDeg) / safeDt;
        double rawPower = (kP * aimErrorDeg) + (kD * derivative);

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

    // ── Live-Tuning Getters & Setters ─────────────────────────────

    public double getStaticOffsetDeg() { return staticOffsetDeg; }
    public void setStaticOffsetDeg(double deg) { this.staticOffsetDeg = deg; }
    public void adjustStaticOffsetDeg(double deltaDeg) { this.staticOffsetDeg += deltaDeg; }

    public double getAngleOffsetGain() { return angleOffsetGain; }
    public void setAngleOffsetGain(double gain) { this.angleOffsetGain = gain; }
    public void adjustAngleOffsetGain(double delta) { this.angleOffsetGain += delta; }

    public boolean isInvertTurretDirection() { return invertTurretDirection; }
    public void setInvertTurretDirection(boolean invert) { this.invertTurretDirection = invert; }
    public void toggleInvertTurretDirection() { this.invertTurretDirection = !this.invertTurretDirection; }

    public int getBaseRpm() { return baseRpm; }
    public void setBaseRpm(int baseRpm) { this.baseRpm = baseRpm; }
    public double getRpmPerInch() { return rpmPerInch; }
    public void setRpmPerInch(double rpmPerInch) { this.rpmPerInch = rpmPerInch; }

    // ── State Accessors ───────────────────────────────────────────

    public boolean isLimelightConnected() { return limelightConnected; }
    public boolean isResultValid() { return resultValid; }
    public boolean isDesiredTagVisible() { return desiredTagVisible; }
    public int getLockedTagId() { return lockedTagId; }
    public List<Integer> getVisibleTagIds() { return Collections.unmodifiableList(visibleTagIds); }
    public Set<Integer> getDesiredTagIds() { return Collections.unmodifiableSet(desiredTagIds); }
    public double getRawTxDeg() { return rawTxDeg; }
    public double getFilteredTxDeg() { return filteredTxDeg; }
    public double getRawTyDeg() { return rawTyDeg; }
    public double getTagYawDeg() { return tagYawDeg; }
    public double getTotalOffsetDeg() { return totalOffsetDeg; }
    public double getAimErrorDeg() { return aimErrorDeg; }
    public double getDistanceInches() { return distanceInches; }
    public boolean hasFieldPose() { return hasFieldPose; }
    public double getRobotFieldXIn() { return robotFieldXIn; }
    public double getRobotFieldYIn() { return robotFieldYIn; }
    public double getRobotFieldYawDeg() { return robotFieldYawDeg; }
    public double getVisionCenterFieldXIn() { return visionCenterFieldXIn; }
    public double getVisionCenterFieldYIn() { return visionCenterFieldYIn; }
    public double getCommandedTurretPower() { return commandedTurretPower; }
    public int getComputedTargetRpm() { return computedTargetRpm; }
    public boolean isLockedOnTarget() { return lockedOnTarget; }
    public String getTrackingStatus() { return trackingStatus; }

    /**
     * Emits complete vision, field-coordinate, offset, turret, and distance-RPM telemetry.
     */
    public void addTelemetry(Telemetry telemetry) {
        if (telemetry == null) return;

        telemetry.addLine("=== LIMELIGHT TURRET TRACKER ===");
        telemetry.addData("Status", "%s (LL: %s | %.0f FPS | %.1f ms | Pipe %d)",
                trackingStatus,
                limelightConnected ? "OK" : "NOT FOUND",
                limelightFps, limelightLatencyMs, pipelineIndex);
        telemetry.addData("Desired Tag(s)", "%s | Visible: %s | Locked ID: %s",
                desiredTagIds.toString(),
                desiredTagVisible ? "YES" : "NO",
                lockedTagId >= 0 ? String.valueOf(lockedTagId) : "NONE");
        telemetry.addData("All Visible Tags", visibleTagIds.isEmpty() ? "NONE" : visibleTagIds.toString());

        if (hasFieldPose) {
            telemetry.addData("Vision Center (Field)", String.format(Locale.US,
                    "(X=%.1f in, Y=%.1f in)", visionCenterFieldXIn, visionCenterFieldYIn));
            telemetry.addData("Camera Pose (Field)", String.format(Locale.US,
                    "(X=%.1f in, Y=%.1f in, Yaw=%.1f°)",
                    robotFieldXIn, robotFieldYIn, robotFieldYawDeg));
        } else {
            telemetry.addData("Vision Center (Field)", "NO FIELD POSE (no AprilTag lock)");
        }

        telemetry.addData("Tag Angles", String.format(Locale.US,
                "tx=%.2f° (filt %.2f°) | ty=%.2f° | tagYaw=%.1f°",
                rawTxDeg, filteredTxDeg, rawTyDeg, tagYawDeg));
        telemetry.addData("Offsets (Live)", String.format(Locale.US,
                "static=%.2f° | angleGain=%.3f | totalOff=%.2f°",
                staticOffsetDeg, angleOffsetGain, totalOffsetDeg));
        telemetry.addData("Turret Aim", String.format(Locale.US,
                "err=%.2f° | pwr=%.3f | inv=%s | %s",
                aimErrorDeg, commandedTurretPower,
                invertTurretDirection ? "YES" : "NO",
                lockedOnTarget ? "LOCKED" : "MOVING"));

        int rpmDelta = computedTargetRpm - baseRpm;
        double actualVel = (shooter != null) ? shooter.getVelocity() : 0.0;
        telemetry.addData("Distance & RPM", String.format(Locale.US,
                "dist=%.1f in | target=%d RPM (%+d) | actual=%.1f",
                distanceInches, computedTargetRpm, rpmDelta, actualVel));
    }
}
