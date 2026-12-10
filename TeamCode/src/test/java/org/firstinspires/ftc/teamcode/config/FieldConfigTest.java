package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.util.Alliance;
import org.junit.Before;
import org.junit.Test;

public class FieldConfigTest {
    @Before
    public void setUp() {
        FieldConfig.SPLIT_ON_X = false;
        FieldConfig.SPLIT_AT_IN = 72;
        FieldConfig.SPLIT_HYSTERESIS_IN = 6;
        FieldConfig.RED_LOW_X = 140; FieldConfig.RED_LOW_Y = 4;
        FieldConfig.RED_HIGH_X = 140; FieldConfig.RED_HIGH_Y = 140;
        FieldConfig.BLUE_LOW_X = 4; FieldConfig.BLUE_LOW_Y = 4;
        FieldConfig.BLUE_HIGH_X = 4; FieldConfig.BLUE_HIGH_Y = 140;
    }

    @Test
    public void picksOurAllianceHiveInTheCurrentHalf() {
        FieldConfig.Hive h = FieldConfig.select(Alliance.RED, 60, 20, null);
        assertEquals(Alliance.RED, h.alliance);
        assertFalse(h.high);
        assertEquals(140, h.x, 0);
        assertEquals(4, h.y, 0);

        h = FieldConfig.select(Alliance.BLUE, 60, 100, null);
        assertEquals(Alliance.BLUE, h.alliance);
        assertTrue(h.high);
        assertEquals(140, h.y, 0);
    }

    @Test
    public void hysteresisPreventsFlipFlopAtTheSplit() {
        FieldConfig.Hive h = FieldConfig.select(Alliance.RED, 60, 70, null);
        assertFalse(h.high);
        // just past the split, but inside the hysteresis band: stay on LOW
        h = FieldConfig.select(Alliance.RED, 60, 75, h);
        assertFalse(h.high);
        // clearly in the other half: switch
        h = FieldConfig.select(Alliance.RED, 60, 79, h);
        assertTrue(h.high);
        // back across the split by less than the band: stay HIGH
        h = FieldConfig.select(Alliance.RED, 60, 68, h);
        assertTrue(h.high);
        h = FieldConfig.select(Alliance.RED, 60, 65, h);
        assertFalse(h.high);
    }

    @Test
    public void canSplitOnX() {
        FieldConfig.SPLIT_ON_X = true;
        assertTrue(FieldConfig.select(Alliance.RED, 100, 10, null).high);
        assertFalse(FieldConfig.select(Alliance.RED, 20, 130, null).high);
    }

    @Test
    public void changingAllianceResetsSelection() {
        FieldConfig.Hive red = FieldConfig.select(Alliance.RED, 60, 100, null);
        FieldConfig.Hive blue = FieldConfig.select(Alliance.BLUE, 60, 100, red);
        assertEquals(Alliance.BLUE, blue.alliance);
        assertTrue(blue.high);
    }
}
