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

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Dedicated Limelight 3A AprilTag vision class for turret tracking.
 *
 * <p>Assumes the Limelight 3A is mounted <b>on the rotating turret</b>. On each {@link #update(double)}
 * call, reads the active AprilTag fiducial and returns an immutable {@link AprilTagReading} containing:
 * <ul>
 *   <li><b>{@code turretTurnAngleDeg}</b>: Angle the turret must turn to center on the AprilTag
 *       ({@code +} = tag is to the right / turn CW, {@code -} = tag is to the left / turn CCW).</li>
 *   <li><b>{@code hiveAngleRelRobotDeg}</b>: Angle of the hive with respect to the robot chassis
 *       ({@code 0°} = straight forward on robot, {@code +} = CCW/left, {@code -} = CW/right,
 *       normalized to {@code (-180°, 180°]}). Computed by combining the turret's current angle
 *       relative to the robot with {@code turretTurnAngleDeg}.</li>
 *   <li><b>{@code distanceInches}</b>: Planar horizontal distance to the AprilTag in inches.</li>
 * </ul>
 *
 * <p>Default Hive Pipeline &amp; AprilTag Configurations:
 * <ul>
 *   <li><b>Red Hive</b>: Pipeline {@code 0}, AprilTag ID {@code 4} ({@link Robot#PIPELINE_ID_RED}, {@link Robot#RED_TARGET_TAG_ID})</li>
 *   <li><b>Blue Hive</b>: Pipeline {@code 2}, AprilTag ID {@code 3} ({@link Robot#PIPELINE_ID_BLUE}, {@link Robot#BLUE_TARGET_TAG_ID})</li>
 * </ul>
 * </p>
 */
public class LimelightVision {

    public static final String DEFAULT_LIMELIGHT_NAME = Robot.LIMELIGHT_NAME;
    public static final double METERS_TO_INCHES = 39.37007874;
    public static final double DEFAULT_BEARING_FILTER_ALPHA = 0.65;
    public static final double DEFAULT_STATIC_OFFSET_DEG = 0.0;
    public static final int ANY_TAG_ID = -1;

    private static final long PIPELINE_REASSERT_INTERVAL_MS = 500L;

    /**
     * Immutable snapshot of one Limelight 3A AprilTag measurement.
     */
    public static final class AprilTagReading {
        public final boolean resultValid;
        public final boolean targetVisible;
        public final int tagId;
        public final List<Integer> visibleTagIds;

        /** Angle the turret must turn to center on the AprilTag (+CW/right, -CCW/left). */
        public final double turretTurnAngleDeg;

        /**
         * Angle of the hive with respect to the robot chassis (+CCW/left, 0° = robot forward,
         * normalized to (-180°, 180°]), or {@code Double.NaN} if no tag is visible or the turret
         * angle is unavailable.
         */
        public final double hiveAngleRelRobotDeg;

        /** Planar horizontal distance from camera to AprilTag in inches. */
        public final double distanceInches;

        public final double rawTxDeg;
        public final double rawBearingDeg;
        public final double filteredBearingDeg;
        public final double targetArea;
        public final double tagRightIn;
        public final double tagUpIn;
        public final double tagForwardIn;
        public final double camRelTagXIn;
        public final double camRelTagZIn;
        public final double camRelTagYawDeg;

        public AprilTagReading(boolean resultValid,
                               boolean targetVisible,
                               int tagId,
                               List<Integer> visibleTagIds,
                               double turretTurnAngleDeg,
                               double hiveAngleRelRobotDeg,
                               double distanceInches,
                               double rawTxDeg,
                               double rawBearingDeg,
                               double filteredBearingDeg,
                               double targetArea,
                               double tagRightIn,
                               double tagUpIn,
                               double tagForwardIn,
                               double camRelTagXIn,
                               double camRelTagZIn,
                               double camRelTagYawDeg) {
            this.resultValid = resultValid;
            this.targetVisible = targetVisible;
            this.tagId = tagId;
            this.visibleTagIds = (visibleTagIds == null)
                    ? Collections.emptyList()
                    : Collections.unmodifiableList(new ArrayList<>(visibleTagIds));
            this.turretTurnAngleDeg = turretTurnAngleDeg;
            this.hiveAngleRelRobotDeg = hiveAngleRelRobotDeg;
            this.distanceInches = distanceInches;
            this.rawTxDeg = rawTxDeg;
            this.rawBearingDeg = rawBearingDeg;
            this.filteredBearingDeg = filteredBearingDeg;
            this.targetArea = targetArea;
            this.tagRightIn = tagRightIn;
            this.tagUpIn = tagUpIn;
            this.tagForwardIn = tagForwardIn;
            this.camRelTagXIn = camRelTagXIn;
            this.camRelTagZIn = camRelTagZIn;
            this.camRelTagYawDeg = camRelTagYawDeg;
        }

        public static AprilTagReading empty(boolean resultValid, List<Integer> visibleTagIds) {
            return new AprilTagReading(
                    resultValid,
                    false,
                    -1,
                    visibleTagIds,
                    0.0,
                    Double.NaN,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0);
        }
    }

    private Limelight3A limelight;
    private boolean connected = false;

    private int pipelineIndex = Robot.PIPELINE_ID_RED;
    private int targetTagId = Robot.RED_TARGET_TAG_ID;
    private int activeLimelightPipeline = -1;
    private long lastPipelineSwitchMs = 0L;
    private String activePipelineType = "UNKNOWN";

    private double bearingFilterAlpha = DEFAULT_BEARING_FILTER_ALPHA;
    private double staticOffsetDeg = DEFAULT_STATIC_OFFSET_DEG;
    private double filteredBearingDeg = 0.0;
    private boolean hasFilteredBearing = false;

    private double fps = 0.0;
    private double latencyMs = 0.0;

    private AprilTagReading latestReading = AprilTagReading.empty(false, Collections.emptyList());

    public LimelightVision(HardwareMap hardwareMap) {
        this(null, hardwareMap, DEFAULT_LIMELIGHT_NAME);
    }

    public LimelightVision(Limelight3A existingLimelight) {
        this(existingLimelight, null, DEFAULT_LIMELIGHT_NAME);
    }

    public LimelightVision(Limelight3A existingLimelight, HardwareMap hardwareMap, String deviceName) {
        if (existingLimelight != null) {
            this.limelight = existingLimelight;
            this.connected = true;
        } else if (hardwareMap != null) {
            String name = (deviceName != null && !deviceName.isEmpty()) ? deviceName : DEFAULT_LIMELIGHT_NAME;
            try {
                this.limelight = hardwareMap.get(Limelight3A.class, name);
                this.connected = true;
            } catch (Exception e) {
                this.limelight = null;
                this.connected = false;
            }
        }
    }

    /**
     * Starts Limelight polling and switches to the configured pipeline.
     */
    public void start() {
        if (limelight != null) {
            try {
                limelight.start();
                sendPipelineSwitchNow(pipelineIndex);
            } catch (Exception ignored) {}
        }
    }

    /**
     * Stops Limelight polling.
     */
    public void stop() {
        if (limelight != null) {
            try {
                limelight.stop();
            } catch (Exception ignored) {}
        }
    }

    /**
     * Configures both the Limelight pipeline index and expected AprilTag ID for a hive target.
     * Pass {@link #ANY_TAG_ID} ({@code -1}) for {@code targetTagId} to accept any visible tag.
     */
    public void configureTarget(int pipelineIndex, int targetTagId) {
        this.targetTagId = targetTagId;
        setPipelineIndex(pipelineIndex);
    }

    /**
     * Commands the Limelight to switch to {@code index}.
     */
    public void setPipelineIndex(int index) {
        this.pipelineIndex = index;
        sendPipelineSwitchNow(index);
    }

    public void setTargetTagId(int targetTagId) {
        this.targetTagId = targetTagId;
    }

    public int getTargetTagId() {
        return targetTagId;
    }

    /**
     * Resets the EMA bearing filter state (call on pipeline switch or controller reset).
     */
    public void resetFilter() {
        filteredBearingDeg = 0.0;
        hasFilteredBearing = false;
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
        if (now - lastPipelineSwitchMs >= PIPELINE_REASSERT_INTERVAL_MS) {
            sendPipelineSwitchNow(pipelineIndex);
        }
    }

    /**
     * Polls the Limelight 3A for AprilTag fiducials and computes both the angle the turret must
     * turn ({@code turretTurnAngleDeg}) and the angle of the hive with respect to the robot
     * ({@code hiveAngleRelRobotDeg}).
     *
     * @param currentTurretAngleDeg Current turret angle relative to robot forward (+CCW/left),
     *                              or {@code Double.NaN} if no turret encoder is available.
     * @return Immutable {@link AprilTagReading} snapshot for this frame.
     */
    public AprilTagReading update(double currentTurretAngleDeg) {
        List<Integer> visibleIds = new ArrayList<>();

        if (limelight == null) {
            latestReading = AprilTagReading.empty(false, visibleIds);
            return latestReading;
        }

        // 1. Check Limelight status & enforce active pipeline
        try {
            LLStatus status = limelight.getStatus();
            if (status != null) {
                fps = status.getFps();
                activeLimelightPipeline = status.getPipelineIndex();
                activePipelineType = (status.getPipelineType() != null) ? status.getPipelineType() : "UNKNOWN";
                if (activeLimelightPipeline != pipelineIndex) {
                    ensurePipelineIndex();
                }
            }
        } catch (Exception ignored) {}

        // 2. Fetch latest result
        LLResult result;
        try {
            result = limelight.getLatestResult();
        } catch (Exception e) {
            latestReading = AprilTagReading.empty(false, visibleIds);
            return latestReading;
        }

        if (result == null || !result.isValid()) {
            latestReading = AprilTagReading.empty(false, visibleIds);
            return latestReading;
        }

        latencyMs = result.getCaptureLatency() + result.getTargetingLatency();
        if (result.getPipelineIndex() != pipelineIndex) {
            ensurePipelineIndex();
        }

        // 3. Select the matching AprilTag (filtered by targetTagId if configured, else largest area)
        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        LLResultTypes.FiducialResult bestTag = null;
        double bestTagArea = -1.0;

        if (fiducials != null) {
            for (LLResultTypes.FiducialResult fr : fiducials) {
                if (fr == null) continue;
                int id = fr.getFiducialId();
                visibleIds.add(id);
                if (targetTagId >= 0 && id != targetTagId) {
                    continue;
                }
                double area = fr.getTargetArea();
                if (bestTag == null || area > bestTagArea) {
                    bestTag = fr;
                    bestTagArea = area;
                }
            }
        }

        if (bestTag == null) {
            latestReading = AprilTagReading.empty(true, visibleIds);
            return latestReading;
        }

        int lockedTagId = bestTag.getFiducialId();
        double rawTxDeg = bestTag.getTargetXDegrees();
        double targetArea = bestTag.getTargetArea();

        // 4. Tag position relative to camera (targetPoseCameraSpace: +X right, +Y up, +Z forward)
        double tagXMeters = 0.0;
        double tagZMeters = 0.0;
        double tagRightIn = 0.0;
        double tagUpIn = 0.0;
        double tagForwardIn = 0.0;
        double distanceInches = 0.0;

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

        // 5. Camera position relative to AprilTag (cameraPoseTargetSpace)
        double camRelTagXIn = 0.0;
        double camRelTagZIn = 0.0;
        double camRelTagYawDeg = 0.0;

        Pose3D camPoseTargetSpace = bestTag.getCameraPoseTargetSpace();
        if (camPoseTargetSpace != null) {
            if (camPoseTargetSpace.getPosition() != null) {
                Position cPos = camPoseTargetSpace.getPosition();
                camRelTagXIn = metersToInches(cPos.x);
                camRelTagZIn = metersToInches(cPos.z);
            }
            if (camPoseTargetSpace.getOrientation() != null) {
                camRelTagYawDeg = camPoseTargetSpace.getOrientation().getYaw(AngleUnit.DEGREES);
            }
        }

        // 6. Compute turret turn angle and hive angle relative to robot
        double rawBearingDeg = computeBearingFromCameraSpace(tagXMeters, tagZMeters, rawTxDeg);
        if (!hasFilteredBearing) {
            filteredBearingDeg = rawBearingDeg;
            hasFilteredBearing = true;
        } else {
            filteredBearingDeg = bearingFilterAlpha * rawBearingDeg
                    + (1.0 - bearingFilterAlpha) * filteredBearingDeg;
        }

        double turretTurnAngleDeg = computeTurretTurnAngleDeg(filteredBearingDeg, staticOffsetDeg);
        double hiveAngleRelRobotDeg = computeHiveAngleRelRobotDeg(currentTurretAngleDeg, turretTurnAngleDeg);

        latestReading = new AprilTagReading(
                true,
                true,
                lockedTagId,
                visibleIds,
                turretTurnAngleDeg,
                hiveAngleRelRobotDeg,
                distanceInches,
                rawTxDeg,
                rawBearingDeg,
                filteredBearingDeg,
                targetArea,
                tagRightIn,
                tagUpIn,
                tagForwardIn,
                camRelTagXIn,
                camRelTagZIn,
                camRelTagYawDeg);
        return latestReading;
    }

    // ── Pure Calculation Helpers (Unit-Testable) ──────────────────

    public static double metersToInches(double meters) {
        return meters * METERS_TO_INCHES;
    }

    /**
     * Computes horizontal bearing (degrees, +right/CW, -left/CCW) from the AprilTag's 3D position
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
     * Computes the angle the turret must turn (degrees, +CW/right, -CCW/left) to center on the
     * AprilTag after applying an optional static trim offset.
     */
    public static double computeTurretTurnAngleDeg(double bearingDeg, double staticOffsetDeg) {
        return bearingDeg - staticOffsetDeg;
    }

    /**
     * Computes the angle of the hive with respect to the robot chassis (degrees, +CCW/left,
     * 0° = straight forward on robot, normalized to {@code (-180°, 180°]}).
     *
     * <p>Because the Limelight is mounted on the rotating turret:
     * {@code hiveAngleRelRobotDeg = normalizeAngleDeg(currentTurretAngleDeg - turretTurnAngleDeg)}.
     * Returns {@code Double.NaN} if either input is {@code NaN}.
     */
    public static double computeHiveAngleRelRobotDeg(double currentTurretAngleDeg,
                                                     double turretTurnAngleDeg) {
        if (Double.isNaN(currentTurretAngleDeg) || Double.isNaN(turretTurnAngleDeg)) {
            return Double.NaN;
        }
        return normalizeAngleDeg(currentTurretAngleDeg - turretTurnAngleDeg);
    }

    /**
     * Normalizes an angle in degrees to {@code (-180.0, 180.0]}.
     */
    public static double normalizeAngleDeg(double angleDeg) {
        if (Double.isNaN(angleDeg) || Double.isInfinite(angleDeg)) {
            return angleDeg;
        }
        double a = angleDeg % 360.0;
        if (a <= -180.0) {
            a += 360.0;
        } else if (a > 180.0) {
            a -= 360.0;
        }
        return (a == -0.0) ? 0.0 : a;
    }

    // ── Configuration & State Accessors ───────────────────────────

    public AprilTagReading getLatestReading() { return latestReading; }

    /** Returns the angle the turret must turn (+CW/right, -CCW/left) from the latest reading. */
    public double getTurretTurnAngleDeg() { return latestReading.turretTurnAngleDeg; }

    /** Returns the angle of the hive with respect to the robot (+CCW/left), or NaN if unavailable. */
    public double getHiveAngleRelRobotDeg() { return latestReading.hiveAngleRelRobotDeg; }

    public double getDistanceInches() { return latestReading.distanceInches; }
    public boolean isResultValid() { return latestReading.resultValid; }
    public boolean isTargetVisible() { return latestReading.targetVisible; }
    public int getLockedTagId() { return latestReading.tagId; }
    public List<Integer> getVisibleTagIds() { return latestReading.visibleTagIds; }

    public boolean isConnected() { return connected; }
    public int getPipelineIndex() { return pipelineIndex; }
    public int getActiveLimelightPipeline() { return activeLimelightPipeline; }
    public String getActivePipelineType() { return activePipelineType; }
    public double getFps() { return fps; }
    public double getLatencyMs() { return latencyMs; }

    public double getStaticOffsetDeg() { return staticOffsetDeg; }
    public void setStaticOffsetDeg(double staticOffsetDeg) { this.staticOffsetDeg = staticOffsetDeg; }
    public void adjustStaticOffsetDeg(double deltaDeg) { this.staticOffsetDeg += deltaDeg; }

    public double getBearingFilterAlpha() { return bearingFilterAlpha; }
    public void setBearingFilterAlpha(double alpha) {
        this.bearingFilterAlpha = Math.max(0.05, Math.min(1.0, alpha));
    }

    /**
     * Formats an angle in degrees for telemetry, returning {@code "--"} when {@code NaN} or infinite.
     */
    public static String formatAngleDeg(double angleDeg) {
        if (Double.isNaN(angleDeg) || Double.isInfinite(angleDeg)) {
            return "--";
        }
        return String.format(Locale.US, "%.2f°", angleDeg);
    }

    /**
     * Emits Limelight 3A status, AprilTag detection, turret turn angle, and robot-relative
     * hive angle onto FTC Driver Station telemetry.
     */
    public void addTelemetry(Telemetry telemetry) {
        if (telemetry == null) return;

        telemetry.addLine("=== LIMELIGHT VISION ===");
        telemetry.addData("LL Status", "%s | Pipe=%d (LL=%d %s) | TargetTag=%d | %.0f FPS | %.1f ms",
                connected ? "OK" : "NOT FOUND",
                pipelineIndex, activeLimelightPipeline, activePipelineType,
                targetTagId, fps, latencyMs);
        telemetry.addData("AprilTag", "Visible=%s | ID=%d | All=%s | Dist=%.1f\"",
                latestReading.targetVisible ? "YES" : "NO",
                latestReading.tagId,
                latestReading.visibleTagIds.isEmpty() ? "NONE" : latestReading.visibleTagIds.toString(),
                latestReading.distanceInches);
        telemetry.addData("Turret Turn Angle", latestReading.targetVisible
                ? formatAngleDeg(latestReading.turretTurnAngleDeg) + " (+CW/-CCW)"
                : "NO TAG");
        telemetry.addData("Hive Angle (Rel Robot)", latestReading.targetVisible
                ? formatAngleDeg(latestReading.hiveAngleRelRobotDeg) + " (+CCW/-CW)"
                : "NO TAG");
        telemetry.addData("Tag Rel Cam", String.format(Locale.US,
                "X=%.1f\" Z=%.1f\" | bearing=%.2f° (filt %.2f°) | tx=%.2f°",
                latestReading.tagRightIn, latestReading.tagForwardIn,
                latestReading.rawBearingDeg, latestReading.filteredBearingDeg,
                latestReading.rawTxDeg));
        telemetry.addData("Cam Rel Tag", String.format(Locale.US,
                "X=%.1f\" Z=%.1f\" | yaw=%.1f°",
                latestReading.camRelTagXIn, latestReading.camRelTagZIn,
                latestReading.camRelTagYawDeg));
    }
}
