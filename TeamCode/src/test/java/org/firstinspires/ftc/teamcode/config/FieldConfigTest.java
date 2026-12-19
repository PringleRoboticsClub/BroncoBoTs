package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.aim.TurretAimer;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.junit.Before;
import org.junit.Test;

/** BIOBUZZ hive model: one central structure, red hive left of centre, blue right; aim at the UP cell. */
public class FieldConfigTest {
    private static final double EPS = 1e-9;

    @Before
    public void setUp() {
        FieldConfig.RED_HIVE_X = 59; FieldConfig.BLUE_HIVE_X = 85;
        FieldConfig.HIVE_Y = 72; FieldConfig.CELL_OFFSET_IN = 11;
        FieldConfig.RED_FAR_CELL_UP_AT_START = false;
        FieldConfig.BLUE_FAR_CELL_UP_AT_START = true;
        TurretAimer.TURRET_X_IN = 0; TurretAimer.TURRET_Y_IN = 0; TurretAimer.AIM_OFFSET_DEG = 0;
    }

    @Test
    public void cellsSitOnEachAlliancesSideOfCentre() {
        FieldConfig.Cell redAud = FieldConfig.cell(Alliance.RED, false);
        FieldConfig.Cell blueFar = FieldConfig.cell(Alliance.BLUE, true);
        assertTrue(redAud.x < 72);          // red hive on the red (x < 72) side
        assertTrue(blueFar.x > 72);
        assertEquals(61, redAud.y, EPS);    // audience cell: toward y = 0
        assertEquals(83, blueFar.y, EPS);   // far cell: toward y = 144
    }

    @Test
    public void aimerStartsOnTheMatchStartUpCellAndToggles() {
        TurretAimer aimer = new TurretAimer();
        aimer.update(new Pose(36, 9, Math.toRadians(90)), Alliance.RED);
        assertFalse(aimer.getTarget().far);  // red starts with its AUDIENCE cell up
        aimer.toggleUpCell();
        aimer.update(new Pose(36, 9, Math.toRadians(90)), Alliance.RED);
        assertTrue(aimer.getTarget().far);

        aimer.forget();
        aimer.update(new Pose(108, 9, Math.toRadians(90)), Alliance.BLUE);
        assertTrue(aimer.getTarget().far);   // blue starts with its FAR cell up
    }

    @Test
    public void desiredTurretAngleIsInTheRobotFrame() {
        TurretAimer aimer = new TurretAimer();
        // robot directly on the audience side of the red cell, facing the AUDIENCE (heading 270):
        // the cell is straight behind the robot -> turret 180 (home)
        aimer.update(new Pose(59, 31, Math.toRadians(270)), Alliance.RED);
        assertEquals(180, Math.abs(aimer.getDesiredTurretDeg()), 1e-6);
        assertEquals(30, aimer.getDistanceIn(), 1e-6);
    }

    @Test
    public void startPosesAreOnOwnSideFacingAwayFromTheHive() {
        Pose red = FieldConfig.startPose(Alliance.RED), blue = FieldConfig.startPose(Alliance.BLUE);
        assertTrue(red.x() < 72);
        assertTrue(blue.x() > 72);
        assertEquals(144 - red.x(), blue.x(), EPS); // mirror images
        // turret at HOME (180, straight back) already points at the start up cell (within a few deg)
        for (Alliance a : Alliance.values()) {
            TurretAimer aimer = new TurretAimer();
            aimer.update(FieldConfig.startPose(a), a);
            assertEquals(180, Math.abs(aimer.getDesiredTurretDeg()), 5);
        }
    }
}
