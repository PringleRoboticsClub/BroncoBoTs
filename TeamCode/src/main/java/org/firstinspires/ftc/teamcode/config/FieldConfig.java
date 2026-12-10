package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Field geometry the turret aims with. EVERYTHING here is in FIELD coordinates: inches, Pedro
 * convention (origin = a field corner, x/y 0..144, heading 0 = +x, counter-clockwise positive).
 * The Pinpoint is initialised to these coordinates, so its pose IS the field pose.
 *
 * There are two hives per alliance, one in each half of the field. The turret aims at the hive of
 * OUR alliance that is in the half the robot is currently in ({@link #select}).
 *
 * TODO(measure): every number below is a placeholder. Measure the real hive centres (the point the
 * ball should go through) and the start poses on the field, then set HIVES_MEASURED = true to
 * silence the TeleOp warning. Use "Tune: Aim" to check the turret points where you expect.
 */
@Config
@Configurable
public final class FieldConfig {
    private FieldConfig() {}

    public static boolean HIVES_MEASURED = false;

    /** The two halves are split along one axis: false = split on Y (y < SPLIT is "low"), true = on X. */
    public static boolean SPLIT_ON_X = false;
    public static double SPLIT_AT_IN = 72.0;
    /** The robot must cross the split by this much before the target switches (stops flip-flopping). */
    public static double SPLIT_HYSTERESIS_IN = 6.0;

    // Hive centres. "LOW" = the half with coordinate < SPLIT_AT_IN, "HIGH" = the other half.
    public static double RED_LOW_X = 140, RED_LOW_Y = 4;     // TODO(measure)
    public static double RED_HIGH_X = 140, RED_HIGH_Y = 140; // TODO(measure)
    public static double BLUE_LOW_X = 4, BLUE_LOW_Y = 4;     // TODO(measure)
    public static double BLUE_HIGH_X = 4, BLUE_HIGH_Y = 140; // TODO(measure)

    // Where each alliance's robot is placed at the start of Auto (heading in degrees, 0 = +x).
    public static double RED_START_X = 120, RED_START_Y = 24, RED_START_H_DEG = 180;  // TODO(measure)
    public static double BLUE_START_X = 24, BLUE_START_Y = 24, BLUE_START_H_DEG = 0;  // TODO(measure)

    /** One aim point. */
    public static final class Hive {
        public final Alliance alliance;
        public final boolean high;
        public final double x, y;

        Hive(Alliance alliance, boolean high, double x, double y) {
            this.alliance = alliance;
            this.high = high;
            this.x = x;
            this.y = y;
        }

        public String name() { return alliance + (high ? " HIGH" : " LOW") + " hive"; }
    }

    public static Hive hive(Alliance a, boolean high) {
        if (a == Alliance.RED) {
            return high ? new Hive(a, true, RED_HIGH_X, RED_HIGH_Y) : new Hive(a, false, RED_LOW_X, RED_LOW_Y);
        }
        return high ? new Hive(a, true, BLUE_HIGH_X, BLUE_HIGH_Y) : new Hive(a, false, BLUE_LOW_X, BLUE_LOW_Y);
    }

    /**
     * Picks the hive to aim at: our alliance's hive in the half the robot is in.
     *
     * @param previous the hive returned last time (null on the first call); it is kept until the robot
     *                 is SPLIT_HYSTERESIS_IN past the split into the other half
     */
    public static Hive select(Alliance alliance, double robotX, double robotY, Hive previous) {
        double c = SPLIT_ON_X ? robotX : robotY;
        boolean high;
        if (previous == null || previous.alliance != alliance) {
            high = c > SPLIT_AT_IN;
        } else if (previous.high) {
            high = c > SPLIT_AT_IN - SPLIT_HYSTERESIS_IN;
        } else {
            high = c > SPLIT_AT_IN + SPLIT_HYSTERESIS_IN;
        }
        return hive(alliance, high);
    }

    public static Pose startPose(Alliance a) {
        return a == Alliance.RED
                ? new Pose(RED_START_X, RED_START_Y, Math.toRadians(RED_START_H_DEG))
                : new Pose(BLUE_START_X, BLUE_START_Y, Math.toRadians(BLUE_START_H_DEG));
    }
}
