package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;

import org.junit.Before;
import org.junit.Test;

/** Flywheel RPM line + hood mapping from the team's measured fit. */
public class ShotFitTest {

    @Before
    public void setUp() {
        Shooter.RPM_SLOPE = 11.87297346;   // 0.4674399 RPM/mm * 25.4
        Shooter.RPM_INTERCEPT = 1871.9197;
        Shooter.MIN_SHOT_RPM = 2200;
        Shooter.MAX_SHOT_RPM = 2900;
        Shooter.RPM_OFFSET = 0;
        Shooter.DEFAULT_RPM = 2350;
        Hood.MIN_POS = 0.30;
        Hood.MAX_POS = 0.80;
        Hood.DEFAULT_POS = 0.30;
    }

    @Test
    public void rpmFollowsTheTeamsMeasuredLine() {
        // the inch form must give the same RPM as the original mm fit
        double dMm = 1500;
        assertEquals(0.4674399 * dMm + 1871.9197, Shooter.rpmForDistance(dMm / 25.4), 1e-4);
        assertEquals(27.63, Shooter.distanceForRpm(2200), 0.01);  // closest shot (in)
        assertEquals(86.59, Shooter.distanceForRpm(2900), 0.01);  // farthest shot (in)
    }

    @Test
    public void rpmIsClampedToClosestAndFarthest() {
        assertEquals(2200, Shooter.rpmForDistance(5), 1e-9);    // very close
        assertEquals(2900, Shooter.rpmForDistance(200), 1e-9);  // very far
    }

    @Test
    public void hoodGoesFromMinAtClosestToMaxAtFarthest() {
        double closeIn = Shooter.distanceForRpm(2200);
        double farIn = Shooter.distanceForRpm(2900);
        assertEquals(0.30, Hood.positionForDistance(closeIn), 1e-9);
        assertEquals(0.80, Hood.positionForDistance(farIn), 1e-9);
        assertEquals(0.55, Hood.positionForDistance((closeIn + farIn) / 2), 1e-9);
        assertEquals(0.30, Hood.positionForDistance(closeIn - 10), 1e-9);
        assertEquals(0.80, Hood.positionForDistance(farIn + 10), 1e-9);
    }

    @Test
    public void noDistanceUsesDefaults() {
        assertEquals(2350, Shooter.rpmForDistance(Double.NaN), 1e-9);
        assertEquals(0.30, Hood.positionForDistance(Double.NaN), 1e-9);
    }
}
