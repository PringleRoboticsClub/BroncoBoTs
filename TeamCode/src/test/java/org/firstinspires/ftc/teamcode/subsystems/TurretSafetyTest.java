package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

/**
 * The turret faces BACK (180 deg) when homed and can travel 240 deg: robot-frame [60, 300] (minus the
 * margin). The 120 deg gap in FRONT (around 0 deg) is the wiring dead zone.
 */
public class TurretSafetyTest {
    private static final double MIN = 60, MAX = 300, EPS = 1e-9;

    @Before
    public void setUp() {
        Turret.HOME_DEG = 180;
        Turret.HALF_RANGE_DEG = 120;
        Turret.LIMIT_MARGIN_DEG = 0;
        Turret.SERVO_RANGE_DEG = 300;
        Turret.SERVO_DEG_PER_TURRET_DEG = 1.0;
        Turret.SERVO_HOME_POS = 0.5;
        Turret.SERVO_REVERSED = false;
    }

    @Test
    public void limitsAreCenteredOnHome() {
        assertEquals(MIN, Turret.minDeg(), EPS);
        assertEquals(MAX, Turret.maxDeg(), EPS);
        Turret.LIMIT_MARGIN_DEG = 3;
        assertEquals(63, Turret.minDeg(), EPS);
        assertEquals(297, Turret.maxDeg(), EPS);
    }

    @Test
    public void aimingBackwardsIsReachableDirectly() {
        assertEquals(180, Turret.resolveSafeTarget(180, 180, MIN, MAX), EPS);
        assertEquals(180, Turret.resolveSafeTarget(-180, 180, MIN, MAX), EPS);
        // wrapped aim angles (-180, 180] map into [60, 300]
        assertEquals(270, Turret.resolveSafeTarget(-90, 180, MIN, MAX), EPS);
        assertEquals(90, Turret.resolveSafeTarget(90, 180, MIN, MAX), EPS);
        assertEquals(200, Turret.resolveSafeTarget(-160, 180, MIN, MAX), EPS);
    }

    @Test
    public void targetInFrontParksAtNearestLimit() {
        assertEquals(MIN, Turret.resolveSafeTarget(10, 180, MIN, MAX), EPS);   // slightly left of front
        assertEquals(MAX, Turret.resolveSafeTarget(-10, 180, MIN, MAX), EPS);  // slightly right of front
        assertEquals(MIN, Turret.resolveSafeTarget(40, 100, MIN, MAX), EPS);
    }

    @Test
    public void neverRoutesThroughTheFront() {
        // Turret at 70 (near MIN, looking back-left); target flips to -80 (= 280): must travel the long
        // way through the back (70 -> 280), never through the front dead zone.
        double t = Turret.resolveSafeTarget(-80, 70, MIN, MAX);
        assertEquals(280, t, EPS);
    }

    @Test
    public void resolvedTargetAlwaysWithinLimits() {
        for (double desired = -1080; desired <= 1080; desired += 0.5) {
            for (double current = MIN; current <= MAX; current += 17) {
                double t = Turret.resolveSafeTarget(desired, current, MIN, MAX);
                assertTrue("desired=" + desired + " current=" + current + " -> " + t, t >= MIN && t <= MAX);
            }
        }
    }

    @Test
    public void servoMappingRoundTripsAndHomeIsCenter() {
        assertEquals(0.5, Turret.servoPosition(180), EPS);
        for (double a = 60; a <= 300; a += 7.5) {
            assertEquals(a, Turret.angleForServoPosition(Turret.servoPosition(a)), 1e-9);
        }
        // 300 deg servo, 1:1 -> 120 deg each side = +/-0.4 of travel
        assertEquals(0.5 + 0.4, Turret.servoPosition(300), EPS);
        assertEquals(0.5 - 0.4, Turret.servoPosition(60), EPS);
    }

    @Test
    public void reversedServoFlipsDirection() {
        Turret.SERVO_REVERSED = true;
        assertEquals(0.5 - 0.4, Turret.servoPosition(300), EPS);
        assertEquals(240.0, Turret.angleForServoPosition(Turret.servoPosition(240)), EPS);
    }

    @Test
    public void servoRangeCheckCatchesTooMuchGearing() {
        assertTrue(Turret.servoCoversRange());          // 150 deg reach >= 120
        Turret.SERVO_DEG_PER_TURRET_DEG = 2.0;          // servo turns twice as far -> only 75 deg reach
        assertFalse(Turret.servoCoversRange());
        assertEquals(75, Turret.servoReachDeg(), EPS);
    }
}
