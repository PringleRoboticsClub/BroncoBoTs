package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.InterpLUT;
import org.firstinspires.ftc.teamcode.util.MathUtil;

/**
 * Adjustable hood of the underarm shooter, driven by a goBILDA dual-mode speed servo in SERVO mode.
 * It changes the ball's trajectory with the distance to the hive: position comes from a distance
 * table (DISTANCE_IN -> POSITION), plus a driver trim.
 *
 * Find the table with "Tune: Hood" (hood positions) and "Tune: Shot Table" (distance + RPM + hood together).
 */
@Config
@Configurable
public class Hood {
    public static boolean REVERSED = false;
    /** Mechanical limits of the hood in servo position. TODO(measure) so the hood never hits its stops. */
    public static double MIN_POS = 0.0, MAX_POS = 1.0;
    /** Position at INIT and whenever there is no distance estimate. TODO(tune) */
    public static double DEFAULT_POS = 0.30;

    // Distance (inches from the turret pivot to the hive) -> hood servo position. TODO(tune)
    public static double[] DISTANCE_IN = {24, 36, 48, 60, 72, 96, 120};
    public static double[] POSITION    = {0.20, 0.28, 0.36, 0.44, 0.52, 0.62, 0.72};

    private final Servo servo;
    private double position;
    private double lastSent = Double.NaN;

    public Hood(HardwareMap hw) {
        servo = hw.get(Servo.class, RobotConfig.HOOD_SERVO);
        servo.setDirection(REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        position = clampPos(DEFAULT_POS);
        servo.setPosition(position);
        lastSent = position;
    }

    public static double positionForDistance(double distanceIn) {
        if (Double.isNaN(distanceIn)) return DEFAULT_POS;
        return new InterpLUT(DISTANCE_IN, POSITION).get(distanceIn);
    }

    private static double clampPos(double p) {
        return MathUtil.clamp(p, Math.min(MIN_POS, MAX_POS), Math.max(MIN_POS, MAX_POS));
    }

    /** Hood for a shot from {@code distanceIn} (NaN = default), with a driver trim in servo units. */
    public void setFromDistance(double distanceIn, double trim) {
        position = clampPos(positionForDistance(distanceIn) + trim);
    }

    /** Direct position (used by tuners and the manual override). */
    public void setPosition(double pos) {
        position = clampPos(pos);
    }

    public void update() {
        if (Double.isNaN(lastSent) || Math.abs(position - lastSent) > 0.001) {
            servo.setPosition(position);
            lastSent = position;
        }
    }

    public double getPosition() { return position; }

    public void addTelemetry(Telemetry t) {
        t.addData("hood/position", position);
    }
}
