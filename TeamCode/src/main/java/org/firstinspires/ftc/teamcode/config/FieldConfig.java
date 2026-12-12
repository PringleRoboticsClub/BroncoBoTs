package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * BIOBUZZ field geometry the turret aims with, in FIELD coordinates (inches, radians).
 *
 * FIELD FRAME (same as Pedro Pathing and the Panels field view with the "Pedro Pathing" preset):
 *   origin (0, 0) = the corner where the RED alliance wall meets the AUDIENCE wall
 *   +x            = from the red wall toward the blue wall (tile columns A -> F)
 *   +y            = from the audience wall toward the far wall (tile rows 1 -> 6)
 *   heading 0     = facing +x (toward the blue wall), counter-clockwise positive (90 = facing the far wall)
 *   field = 144 x 144 in, centre (72, 72), tiles are 24 in.
 * The Pinpoint is initialised in this frame, so its pose IS the field pose.
 *
 * HIVE (Competition Manual 9.6, Figures 9-5, 9-8, 9-9): ONE structure at the centre of the field. The
 * red hive sits on the red side (tile column C) and the blue hive on the blue side (column D). Each
 * hive is a seesaw on a pivot 43.95 in above the tiles with 2 CELLS: one toward the AUDIENCE and one
 * toward the FAR wall. Exactly one cell faces UP at a time and only the up cell can be scored (launching
 * into it is the only way to TIP the hive). Each TIP swaps which cell is up. At the start of a match the
 * red hive has its AUDIENCE cell up and the blue hive its FAR cell up (Field Setup Guide 11.1).
 * So the turret aims at OUR alliance's UP cell; the operator tells the robot when the hive tips.
 *
 * Numbers marked "from figures" were measured off the official drawings: confirm them on a real field
 * (Tune: Aim) and then set HIVES_MEASURED = true.
 */
@Config
@Configurable
public final class FieldConfig {
    private FieldConfig() {}

    public static boolean HIVES_MEASURED = false;

    // ---------- Hive ----------
    /** x of each hive's pivot (centre of its two cells). From figures: ~12.75 in either side of centre. */
    public static double RED_HIVE_X = 59.0;
    public static double BLUE_HIVE_X = 85.0;
    /** y of both pivots: the hive structure is centred on the field. */
    public static double HIVE_Y = 72.0;
    /**
     * Horizontal distance from the pivot to the centre of the UP cell's opening (along y). The cells
     * are 18.84 in apart and 12.04 in deep (Figure 9-9); the up cell is tilted toward the pivot, so its
     * opening is ~11 in from the pivot in the official top view. TODO(measure)
     */
    public static double CELL_OFFSET_IN = 11.0;
    /** Which cell is up when a match starts. */
    public static boolean RED_FAR_CELL_UP_AT_START = false;  // red: AUDIENCE cell up
    public static boolean BLUE_FAR_CELL_UP_AT_START = true;  // blue: FAR cell up

    // ---------- Start poses (heading in degrees) ----------
    // Legal start (G304): on your side (red: columns A-C = x < 72, blue: D-F = x > 72), touching a wall,
    // not in the LOADING ZONE, not touching a FLOWER.
    // Our spots (team-measured): INTAKE facing AWAY from the hive, so the shooter (back of the robot)
    // faces the hive and the turret starts at HOME (straight back) already pointing at the up cell.
    //   RED : (60, 10) near the AUDIENCE wall, intake toward the audience (heading 270)
    //   BLUE: (84, 132) near the FAR wall, intake toward the far wall (heading 90)
    public static double RED_START_X = 60, RED_START_Y = 10, RED_START_H_DEG = 270;
    public static double BLUE_START_X = 84, BLUE_START_Y = 132, BLUE_START_H_DEG = 90;

    // RED PARK start (RED PARK AUTO / RED PARK TELEOP): near the FAR wall on the red side, intake facing
    // AWAY from the hive = toward the far wall (heading 90), square to the tiles.
    public static double RED_PARK_START_X = 11, RED_PARK_START_Y = 132, RED_PARK_START_H_DEG = 90;
    // BLUE PARK start (BLUE PARK AUTO / BLUE PARK TELEOP): near the AUDIENCE wall on the blue side, intake
    // facing the HIVE side = toward the far wall (heading 90), square to the tiles.
    public static double BLUE_PARK_START_X = 132, BLUE_PARK_START_Y = 11, BLUE_PARK_START_H_DEG = 90;

    /** One aim point: a hive cell opening (x, y). */
    public static final class Cell {
        public final Alliance alliance;
        public final boolean far;
        public final double x, y;

        Cell(Alliance alliance, boolean far, double x, double y) {
            this.alliance = alliance;
            this.far = far;
            this.x = x;
            this.y = y;
        }

        public String name() { return alliance + " hive " + (far ? "FAR" : "AUDIENCE") + " cell"; }
    }

    public static double hiveX(Alliance a) {
        return a == Alliance.RED ? RED_HIVE_X : BLUE_HIVE_X;
    }

    public static boolean farCellUpAtStart(Alliance a) {
        return a == Alliance.RED ? RED_FAR_CELL_UP_AT_START : BLUE_FAR_CELL_UP_AT_START;
    }

    /** The cell of {@code a}'s hive at the far end ({@code far} = true) or the audience end. */
    public static Cell cell(Alliance a, boolean far) {
        return new Cell(a, far, hiveX(a), HIVE_Y + (far ? CELL_OFFSET_IN : -CELL_OFFSET_IN));
    }

    public static Pose redParkStartPose() {
        return new Pose(RED_PARK_START_X, RED_PARK_START_Y, Math.toRadians(RED_PARK_START_H_DEG));
    }

    public static Pose blueParkStartPose() {
        return new Pose(BLUE_PARK_START_X, BLUE_PARK_START_Y, Math.toRadians(BLUE_PARK_START_H_DEG));
    }

    public static Pose startPose(Alliance a) {
        return a == Alliance.RED
                ? new Pose(RED_START_X, RED_START_Y, Math.toRadians(RED_START_H_DEG))
                : new Pose(BLUE_START_X, BLUE_START_Y, Math.toRadians(BLUE_START_H_DEG));
    }
}
