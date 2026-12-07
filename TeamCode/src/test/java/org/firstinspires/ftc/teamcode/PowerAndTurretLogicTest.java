package org.firstinspires.ftc.teamcode;

import org.junit.Test;

import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static org.junit.Assert.*;

/**
 * JVM JUnit 4 unit tests for {@link VoltageCargoTracker} power-drain helpers
 * and {@link TurretTracker} pure math and state helpers.
 */
public class PowerAndTurretLogicTest {

    // ═══════════════════════════════════════════════════════════════
    //  VoltageCargoTracker Power Drain Monitor Tests
    // ═══════════════════════════════════════════════════════════════

    @Test
    public void testPowerDrainMonitorPureMath() {
        assertEquals(24.0, VoltageCargoTracker.computeWatts(12.0, 2.0), 1e-6);
        assertEquals(0.0, VoltageCargoTracker.computeWatts(-1.0, 2.0), 1e-6);

        assertEquals(1.5, VoltageCargoTracker.computeUnaccountedAmps(5.5, 4.0), 1e-6);
        assertEquals(0.0, VoltageCargoTracker.computeUnaccountedAmps(3.0, 4.0), 1e-6);

        assertEquals(25.0, VoltageCargoTracker.computeSharePercent(2.5, 10.0), 1e-6);
        assertEquals(0.0, VoltageCargoTracker.computeSharePercent(2.5, 0.0), 1e-6);

        // 3.6 A for 1000 ms = 3.6 * 1000 / 3600 = 1.0 mAh
        assertEquals(1.0, VoltageCargoTracker.computeDeltaMah(3.6, 1000L), 1e-6);

        // Idle drain detection
        assertTrue(VoltageCargoTracker.isIdleDrain(0.0, 1.5));
        assertFalse(VoltageCargoTracker.isIdleDrain(0.0, 0.4));
        assertFalse(VoltageCargoTracker.isIdleDrain(0.5, 5.0));

        // 0.6 V drop over 30 seconds -> 1.2 V/min
        assertEquals(1.2, VoltageCargoTracker.computeVoltageDropRatePerMin(12.6, 12.0, 30000L), 1e-6);
    }

    @Test
    public void testPowerDrainMonitorProcessSampleAndCulpritDetection() {
        VoltageCargoTracker monitor = new VoltageCargoTracker(null, null, 50L);

        List<VoltageCargoTracker.HubReading> hubs1 = Collections.singletonList(
                new VoltageCargoTracker.HubReading("Control Hub", 173, 12.5, 5.02, 10.0, 34.0));
        Map<String, Double> amps1 = new LinkedHashMap<>();
        amps1.put("shooterMotor", 4.0);
        amps1.put("turretMotor", 2.0);
        amps1.put("intakeMotor", 1.5);
        Map<String, Double> powers1 = new LinkedHashMap<>();
        powers1.put("shooterMotor", 0.8);
        powers1.put("turretMotor", 0.0); // idle drain!
        powers1.put("intakeMotor", 0.5);

        monitor.processPowerSample(1000L, hubs1, 12.5, amps1, powers1);

        assertEquals(12.5, monitor.getBusVoltage(), 1e-6);
        assertEquals(10.0, monitor.getTotalHubAmps(), 1e-6);
        assertEquals(125.0, monitor.getTotalWatts(), 1e-6);
        assertEquals(2.5, monitor.getAuxStats().currentAmps, 1e-6);
        assertTrue(monitor.getAuxStats().idleDrainFlag); // >= 2.0 A aux warning
        assertTrue(monitor.getMotorStats().get("turretMotor").idleDrainFlag);
        assertFalse(monitor.getMotorStats().get("shooterMotor").idleDrainFlag);
        assertEquals("shooterMotor", monitor.getTopCurrentComponent().name);

        // Second sample 10 seconds later with voltage drop to 12.0 V
        List<VoltageCargoTracker.HubReading> hubs2 = Collections.singletonList(
                new VoltageCargoTracker.HubReading("Control Hub", 173, 12.0, 5.01, 10.0, 35.0));
        monitor.processPowerSample(11000L, hubs2, 12.0, amps1, powers1);

        assertEquals(12.0, monitor.getMinVoltage(), 1e-6);
        assertEquals(0.5, monitor.getVoltageDrop(), 1e-6);
        assertEquals(3.0, monitor.getDrainRateVoltsPerMin(), 1e-6);
        assertTrue(monitor.getTotalMah() > 0.0);
        assertEquals("shooterMotor", monitor.getTopEnergyComponent().name);
    }

    // ═══════════════════════════════════════════════════════════════
    //  TurretTracker Tests
    // ═══════════════════════════════════════════════════════════════

    @Test
    public void testVisionCenterFieldProjection() {
        // Facing +X (0 deg) from (10, 20) at distance 50 in -> (60, 20)
        double[] east = TurretTracker.computeVisionCenterField(10.0, 20.0, 0.0, 50.0);
        assertEquals(60.0, east[0], 1e-6);
        assertEquals(20.0, east[1], 1e-6);

        // Facing +Y (90 deg) from (10, 20) at distance 50 in -> (10, 70)
        double[] north = TurretTracker.computeVisionCenterField(10.0, 20.0, 90.0, 50.0);
        assertEquals(10.0, north[0], 1e-6);
        assertEquals(70.0, north[1], 1e-6);

        // Facing -X (180 deg) from (10, 20) at distance 50 in -> (-40, 20)
        double[] west = TurretTracker.computeVisionCenterField(10.0, 20.0, 180.0, 50.0);
        assertEquals(-40.0, west[0], 1e-6);
        assertEquals(20.0, west[1], 1e-6);

        // Facing 45 deg from (0, 0) at distance 100 in -> (70.7107, 70.7107)
        double[] diag = TurretTracker.computeVisionCenterField(0.0, 0.0, 45.0, 100.0);
        assertEquals(100.0 * Math.sqrt(0.5), diag[0], 1e-4);
        assertEquals(100.0 * Math.sqrt(0.5), diag[1], 1e-4);
    }

    @Test
    public void testAngleDependentOffsetAndAimError() {
        double totalOffset = TurretTracker.computeTotalOffsetDeg(2.0, 0.10, 30.0);
        assertEquals(5.0, totalOffset, 1e-6);

        double aimErr = TurretTracker.computeAimErrorDeg(12.0, 2.0, 0.10, 30.0);
        assertEquals(7.0, aimErr, 1e-6);

        // Negative viewing angle reverses the angle-dependent component
        double negOffset = TurretTracker.computeTotalOffsetDeg(0.0, 0.10, -20.0);
        assertEquals(-2.0, negOffset, 1e-6);
    }

    @Test
    public void testGentleDistanceAdjustedRpm() {
        int base = 1525;
        double ref = 72.0;
        double slope = 2.5;
        int minRpm = 1400;
        int maxRpm = 1650;

        // At reference distance -> base RPM
        assertEquals(1525, TurretTracker.computeDistanceAdjustedRpm(72.0, base, ref, slope, minRpm, maxRpm));

        // 20 inches farther -> slight +50 RPM increase
        assertEquals(1575, TurretTracker.computeDistanceAdjustedRpm(92.0, base, ref, slope, minRpm, maxRpm));

        // 20 inches closer -> slight -50 RPM decrease
        assertEquals(1475, TurretTracker.computeDistanceAdjustedRpm(52.0, base, ref, slope, minRpm, maxRpm));

        // Clamped at extremes
        assertEquals(minRpm, TurretTracker.computeDistanceAdjustedRpm(10.0, base, ref, slope, minRpm, maxRpm));
        assertEquals(maxRpm, TurretTracker.computeDistanceAdjustedRpm(200.0, base, ref, slope, minRpm, maxRpm));
    }

    @Test
    public void testTurretPowerDeadbandClampingAndInversion() {
        // Inside deadband -> 0.0
        double inDeadband = TurretTracker.computeTurretPower(
                0.5, 0.5, 0.0, 0.02, 0.025, 0.0, 1.0, 0.08, 0.55, 2.0, false);
        assertEquals(0.0, inDeadband, 1e-6);

        // Positive error -> positive power (with min-power floor and accel limit)
        double posPower = TurretTracker.computeTurretPower(
                10.0, 10.0, 0.2, 0.05, 0.025, 0.0, 1.0, 0.08, 0.55, 5.0, false);
        assertEquals(0.25, posPower, 1e-6);

        // Inverted direction flips sign
        double invPower = TurretTracker.computeTurretPower(
                10.0, 10.0, -0.2, 0.05, 0.025, 0.0, 1.0, 0.08, 0.55, 5.0, true);
        assertEquals(-0.25, invPower, 1e-6);

        // Huge error clamped to maxPower
        double clamped = TurretTracker.computeTurretPower(
                60.0, 60.0, 0.5, 0.1, 0.025, 0.0, 1.0, 0.08, 0.55, 10.0, false);
        assertEquals(0.55, clamped, 1e-6);
    }
}
