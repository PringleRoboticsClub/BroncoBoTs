package org.firstinspires.ftc.teamcode.util;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.aim.TurretAimer;
import org.firstinspires.ftc.teamcode.config.FieldConfig;

import java.util.UUID;

/**
 * Draws the robot on the Panels "Field" tab (http://192.168.43.1:8001), on the official BIOBUZZ field
 * image, in our field frame (Pedro Pathing preset: red wall on the LEFT, audience at the BOTTOM):
 *   BLUE circle + line  = robot position and the way its FRONT (intake) faces
 *   GREEN line          = the way the turret/shooter is pointing (from the turret axis)
 *   filled dot          = the cell being aimed at (alliance colour); thin line = aim line to it
 *   hollow dot          = our hive's other (down) cell
 * Call {@link #init()} once in init() and {@link #draw} every loop; it only sends at the Panels rate.
 */
@Configurable
public final class FieldView {
    private FieldView() {}

    public static double ROBOT_RADIUS_IN = 9;
    public static double TURRET_LINE_IN = 24;
    public static String ROBOT_COLOR = "#2962FF";
    public static String TURRET_COLOR = "#00C853";

    private static UUID background = null;

    private static FieldManager field() {
        return PanelsField.INSTANCE.getField();
    }

    /** Field preset + BIOBUZZ background. The image is registered once per app run. */
    public static void init() {
        FieldManager f = field();
        f.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
        if (background == null || !f.getImages().containsKey(background)) {
            background = f.registerImage(PanelsField.INSTANCE.getImages().getBIOBUZZ().getLIGHT());
        }
        f.setBackground(background);
    }

    /**
     * @param pose          robot pose (field frame)
     * @param turretRobotDeg turret angle in the ROBOT frame (0 = forward, CCW+), NaN to skip
     * @param target        aimed cell, null to skip
     */
    public static void draw(Pose pose, double turretRobotDeg, FieldConfig.Cell target) {
        FieldManager f = field();
        if (!f.getShouldUpdateCanvas()) return; // items would pile up until the next send

        double x = pose.x(), y = pose.y(), h = pose.heading();

        if (target != null) {
            String c = target.alliance == Alliance.RED ? PanelsField.INSTANCE.getRED() : PanelsField.INSTANCE.getBLUE();
            FieldConfig.Cell other = FieldConfig.cell(target.alliance, !target.far);
            f.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), c, 0.5);
            f.moveCursor(other.x, other.y);
            f.circle(3);
            f.setStyle(c, c, 0.5);
            f.moveCursor(target.x, target.y);
            f.circle(3);
        }

        double[] pivot = TurretAimer.turretPivot(pose);
        if (target != null) {
            f.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), TURRET_COLOR, 0.25);
            f.moveCursor(pivot[0], pivot[1]);
            f.line(target.x, target.y);
        }

        f.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), ROBOT_COLOR, 1);
        f.moveCursor(x, y);
        f.circle(ROBOT_RADIUS_IN);
        f.line(x + ROBOT_RADIUS_IN * Math.cos(h), y + ROBOT_RADIUS_IN * Math.sin(h));

        if (!Double.isNaN(turretRobotDeg)) {
            double a = h + Math.toRadians(turretRobotDeg);
            f.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), TURRET_COLOR, 1);
            f.moveCursor(pivot[0], pivot[1]);
            f.line(pivot[0] + TURRET_LINE_IN * Math.cos(a), pivot[1] + TURRET_LINE_IN * Math.sin(a));
        }
        f.update();
    }
}
