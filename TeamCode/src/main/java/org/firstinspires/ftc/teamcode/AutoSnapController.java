package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import java.util.Locale;

/**
 * Alliance-aware one-button straight-line positioning ("auto-snap") controller for Pedro Pathing 3
 * backed by Pinpoint odometry.
 *
 * <p>Target poses (in Pedro field inches and degrees):
 * <ul>
 *   <li>Red Alliance: {@code (56, 10, 180°)} and {@code (56, 134, 0°)}</li>
 *   <li>Blue Alliance: {@code (80, 10, 180°)} and {@code (80, 134, 0°)}</li>
 * </ul>
 * Headings follow the midline rule: {@code y < 72} uses {@code 180°}; {@code y >= 72} uses {@code 0°}.
 */
public final class AutoSnapController {

    public enum TargetSlot {
        LOW_FENCE("LOW"),
        HIGH_FENCE("HIGH");

        final String label;

        TargetSlot(String label) {
            this.label = label;
        }
    }

    enum Mode {
        IDLE,
        FOLLOWING,
        HOLDING_IN_PLACE
    }

    /** Minimal abstraction over Pedro's Follower so state-machine transitions are unit-testable. */
    interface DriveBackend {
        void follow(Path path);
        void hold(Pose pose);
        boolean isBusy();
    }

    private static final PoseFactory PF = PoseFactory.degrees();

    public static final double RED_SNAP_X_IN = 56.0;
    public static final double BLUE_SNAP_X_IN = 80.0;
    public static final double LOW_FENCE_Y_IN = 10.0;
    public static final double HIGH_FENCE_Y_IN = 134.0;

    public static final double LOW_FENCE_HEADING_DEG = 180.0;
    public static final double HIGH_FENCE_HEADING_DEG = 0.0;

    // Alliance-aware standalone TeleOp start poses (matching RedAuto / BlueAuto starting poses).
    public static final Pose RED_STANDALONE_START_POSE = PF.of(56.0, 8.0, 180.0);
    public static final Pose BLUE_STANDALONE_START_POSE = PF.of(86.7518, 133.6181, 0.0);

    // Minimum distance required to build a Pedro Line (zero-length Line throws IllegalArgumentException).
    public static final double MIN_LINE_DISTANCE_IN = 0.5;
    public static final double IN_PLACE_POS_TOLERANCE_IN = 1.0;
    public static final double IN_PLACE_HEADING_TOLERANCE_DEG = 2.5;
    // Continuous time inside target tolerance before declaring arrival (prevents stiction hangs).
    public static final long SETTLE_TIME_MS = 150L;
    public static final long SNAP_TIMEOUT_MS = 6000L;

    private Mode mode = Mode.IDLE;
    private TargetSlot activeSlot = null;
    private Pose activeTarget = null;
    private long startTimeMs = 0L;
    private long settledSinceMs = -1L;
    private String status = "MANUAL";

    public static double headingDegForY(double yIn) {
        return yIn < Robot.FIELD_MIDLINE_Y_IN ? LOW_FENCE_HEADING_DEG : HIGH_FENCE_HEADING_DEG;
    }

    public static Pose targetPose(boolean blueAlliance, TargetSlot slot) {
        double x = blueAlliance ? BLUE_SNAP_X_IN : RED_SNAP_X_IN;
        double y = (slot == TargetSlot.LOW_FENCE) ? LOW_FENCE_Y_IN : HIGH_FENCE_Y_IN;
        return PF.of(x, y, headingDegForY(y));
    }

    public static Pose standaloneStartPose(boolean blueAlliance) {
        return blueAlliance ? BLUE_STANDALONE_START_POSE : RED_STANDALONE_START_POSE;
    }

    public static Path buildStraightPath(Pose currentPose, Pose targetPose) {
        return Paths.line(currentPose, targetPose).linear(currentPose, targetPose);
    }

    public static boolean shouldUseLinePath(Pose currentPose, Pose targetPose) {
        return currentPose.distance(targetPose) >= MIN_LINE_DISTANCE_IN;
    }

    public static double normalizeAngleDeg(double deg) {
        double wrapped = deg % 360.0;
        if (wrapped > 180.0) {
            wrapped -= 360.0;
        } else if (wrapped <= -180.0) {
            wrapped += 360.0;
        }
        return wrapped;
    }

    public static double headingErrorDeg(Pose currentPose, Pose targetPose) {
        double deltaDeg = Math.toDegrees(targetPose.heading() - currentPose.heading());
        return normalizeAngleDeg(deltaDeg);
    }

    public static boolean isAtTargetPose(Pose currentPose, Pose targetPose) {
        if (!PinpointHiveTracker.hasPose(currentPose) || !PinpointHiveTracker.hasPose(targetPose)) {
            return false;
        }
        return currentPose.distance(targetPose) <= IN_PLACE_POS_TOLERANCE_IN
                && Math.abs(headingErrorDeg(currentPose, targetPose)) <= IN_PLACE_HEADING_TOLERANCE_DEG;
    }

    public static boolean isTimedOut(long elapsedMs) {
        return elapsedMs >= SNAP_TIMEOUT_MS;
    }

    public static String formatTarget(boolean blueAlliance, TargetSlot slot) {
        Pose target = targetPose(blueAlliance, slot);
        String alliance = blueAlliance ? "BLUE" : "RED";
        return String.format(Locale.US, "%s %s (%.0f, %.0f @ %.0f°)",
                alliance, slot.label, target.x(), target.y(), Math.toDegrees(target.heading()));
    }

    public boolean isActive() {
        return mode != Mode.IDLE;
    }

    Mode getMode() {
        return mode;
    }

    public TargetSlot getActiveSlot() {
        return activeSlot;
    }

    public Pose getActiveTarget() {
        return activeTarget;
    }

    public String getStatus() {
        return status;
    }

    public void reset() {
        mode = Mode.IDLE;
        activeSlot = null;
        activeTarget = null;
        startTimeMs = 0L;
        settledSinceMs = -1L;
        status = "MANUAL";
    }

    public void cancel(String reason) {
        mode = Mode.IDLE;
        activeSlot = null;
        activeTarget = null;
        startTimeMs = 0L;
        settledSinceMs = -1L;
        status = (reason == null || reason.isEmpty()) ? "MANUAL" : reason;
    }

    /**
     * Triggers an auto-snap to {@code slot} using Pedro Pathing 3's {@link Follower}.
     * Pressing the same slot while already snapping cancels the move and returns to manual drive.
     *
     * @return {@code true} if a snap move is now active, {@code false} if canceled or blocked.
     */
    public boolean trigger(Follower follower, Pose currentPose, boolean pinpointReady,
                           boolean fieldPoseAvailable, boolean blueAlliance, TargetSlot slot, long nowMs) {
        return trigger(wrapFollower(follower), currentPose, pinpointReady, fieldPoseAvailable,
                blueAlliance, slot, nowMs);
    }

    boolean trigger(DriveBackend backend, Pose currentPose, boolean pinpointReady,
                    boolean fieldPoseAvailable, boolean blueAlliance, TargetSlot slot, long nowMs) {
        if (backend == null || slot == null) {
            cancel("BLOCKED (NO FOLLOWER)");
            return false;
        }
        // Pressing the currently active snap button again acts as a quick cancel toggle.
        if (isActive() && activeSlot == slot) {
            cancel("CANCELED (BUTTON)");
            return false;
        }
        if (!fieldPoseAvailable) {
            cancel("BLOCKED (NO FIELD POSE - RUN AUTO OR G1 A)");
            return false;
        }
        if (!pinpointReady || !PinpointHiveTracker.hasPose(currentPose)) {
            cancel("BLOCKED (PINPOINT NOT READY)");
            return false;
        }

        Pose target = targetPose(blueAlliance, slot);
        if (isAtTargetPose(currentPose, target)) {
            cancel("AT TARGET " + formatTarget(blueAlliance, slot));
            return false;
        }

        if (shouldUseLinePath(currentPose, target)) {
            backend.follow(buildStraightPath(currentPose, target));
            mode = Mode.FOLLOWING;
        } else {
            backend.hold(target);
            mode = Mode.HOLDING_IN_PLACE;
        }

        activeSlot = slot;
        activeTarget = target;
        startTimeMs = nowMs;
        settledSinceMs = -1L;
        status = "SNAPPING -> " + formatTarget(blueAlliance, slot);
        return true;
    }

    /**
     * Evaluates arrival, timeout, and Pinpoint health after {@link Follower#update()} runs.
     *
     * @return {@code true} when an active snap has just ended and the caller should return the
     *         follower to manual control (e.g. {@code follower.manual(0, 0, 0)}).
     */
    public boolean checkCompletionAfterUpdate(Follower follower, Pose currentPose,
                                              boolean pinpointReady, long nowMs) {
        return checkCompletionAfterUpdate(wrapFollower(follower), currentPose, pinpointReady, nowMs);
    }

    boolean checkCompletionAfterUpdate(DriveBackend backend, Pose currentPose,
                                       boolean pinpointReady, long nowMs) {
        if (!isActive()) {
            return false;
        }
        if (!pinpointReady || !PinpointHiveTracker.hasPose(currentPose)) {
            cancel("CANCELED (PINPOINT LOST)");
            return true;
        }
        long elapsedMs = Math.max(0L, nowMs - startTimeMs);
        if (isTimedOut(elapsedMs)) {
            cancel("TIMED OUT");
            return true;
        }
        if (isAtTargetPose(currentPose, activeTarget)) {
            if (settledSinceMs < 0L) {
                settledSinceMs = nowMs;
            }
        } else {
            settledSinceMs = -1L;
        }
        boolean settledAtTarget = settledSinceMs >= 0L && (nowMs - settledSinceMs) >= SETTLE_TIME_MS;

        if (mode == Mode.FOLLOWING) {
            if (backend == null || !backend.isBusy() || settledAtTarget) {
                cancel("ARRIVED");
                return true;
            }
        } else if (mode == Mode.HOLDING_IN_PLACE) {
            if (isAtTargetPose(currentPose, activeTarget)) {
                cancel("ARRIVED");
                return true;
            }
        }
        return false;
    }

    private static DriveBackend wrapFollower(Follower follower) {
        if (follower == null) {
            return null;
        }
        return new DriveBackend() {
            @Override
            public void follow(Path path) {
                follower.follow(path);
            }

            @Override
            public void hold(Pose pose) {
                follower.hold(pose);
            }

            @Override
            public boolean isBusy() {
                return follower.isBusy();
            }
        };
    }
}
