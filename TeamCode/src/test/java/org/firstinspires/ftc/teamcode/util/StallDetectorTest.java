package org.firstinspires.ftc.teamcode.util;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class StallDetectorTest {
    private static final double THRESH = 5, STALL = 0.2, GRACE = 0.15;

    private boolean step(StallDetector d, boolean cmd, double amps, double t) {
        return d.update(cmd, amps, t, THRESH, STALL, GRACE);
    }

    @Test
    public void highCurrentForStallTimeLatches() {
        StallDetector d = new StallDetector();
        assertFalse(step(d, true, 8, 0.0));
        assertFalse(step(d, true, 8, 0.2));   // still in the start-up grace until 0.15, above-timer starts at 0.2
        assertFalse(step(d, true, 8, 0.3));
        assertTrue(step(d, true, 8, 0.41));
        assertTrue(step(d, true, 1, 0.5));    // stays latched even if the current drops
    }

    @Test
    public void inrushDuringGraceIsIgnored() {
        StallDetector d = new StallDetector();
        for (double t = 0; t < 0.15; t += 0.02) assertFalse(step(d, true, 12, t));
        assertFalse(step(d, true, 2, 0.2));
        assertFalse(d.isStalled());
    }

    @Test
    public void shortSpikeDoesNotLatch() {
        StallDetector d = new StallDetector();
        step(d, true, 1, 0.0);
        assertFalse(step(d, true, 9, 0.3));
        assertFalse(step(d, true, 9, 0.4));
        assertFalse(step(d, true, 1, 0.45)); // dropped before 0.2 s
        assertFalse(step(d, true, 9, 0.5));
        assertFalse(step(d, true, 9, 0.6));
    }

    @Test
    public void releasingRestartsTheMotor() {
        StallDetector d = new StallDetector();
        step(d, true, 8, 0.0);
        step(d, true, 8, 0.2);
        assertTrue(step(d, true, 8, 0.5));
        assertFalse(step(d, false, 0, 0.6));  // released
        assertFalse(step(d, true, 8, 0.7));   // pressed again: grace restarts
        assertFalse(d.isStalled());
    }
}
