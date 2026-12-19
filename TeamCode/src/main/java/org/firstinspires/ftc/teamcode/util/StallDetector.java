package org.firstinspires.ftc.teamcode.util;

/**
 * Detects a motor stall from its current draw: the motor must be commanded AND draw more than the
 * threshold continuously for the stall time. The first {@code graceSec} after a (re)start is ignored
 * because a motor's start-up inrush is high. Once stalled it stays latched until {@link #reset()}
 * (the caller resets it when the driver releases and re-presses the button).
 *
 * Pure logic (time and current are passed in) so it is unit-testable.
 */
public class StallDetector {
    private double startedAt = Double.NaN;
    private double aboveSince = Double.NaN;
    private boolean stalled = false;

    /**
     * @param commanded   true while the motor is being driven
     * @param amps        measured motor current
     * @param nowSec      monotonic time in seconds
     * @return true while the stall latch is set
     */
    public boolean update(boolean commanded, double amps, double nowSec,
                          double thresholdAmps, double stallSec, double graceSec) {
        if (!commanded) {
            reset();
            return false;
        }
        if (Double.isNaN(startedAt)) startedAt = nowSec;
        if (stalled) return true;
        if (nowSec - startedAt < graceSec) {
            aboveSince = Double.NaN;
            return false;
        }
        if (amps > thresholdAmps) {
            if (Double.isNaN(aboveSince)) aboveSince = nowSec;
            if (nowSec - aboveSince >= stallSec) stalled = true;
        } else {
            aboveSince = Double.NaN;
        }
        return stalled;
    }

    public boolean isStalled() { return stalled; }

    public void reset() {
        startedAt = Double.NaN;
        aboveSince = Double.NaN;
        stalled = false;
    }
}
