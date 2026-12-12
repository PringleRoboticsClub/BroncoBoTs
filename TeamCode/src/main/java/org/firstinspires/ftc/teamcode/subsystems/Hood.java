package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.MathUtil;

/**
 * Adjustable hood of the underarm shooter, driven by a goBILDA dual-mode speed servo in SERVO mode.
 * It changes the ball's trajectory with the distance to the hive: MIN_POS at the closest shot rising
 * linearly to MAX_POS at the farthest shot (the same span as the flywheel fit in Shooter), plus a
 * driver trim.
 */
@Config
@Configurable
public class Hood {
    public static boolean REVERSED = false;
    /** Mechanical limits of the hood in servo position (measured on the robot). */
    public static double MIN_POS = 0.30, MAX_POS = 0.80;
    /** Position at INIT and whenever there is no distance estimate. TODO(tune) */
    public static double DEFAULT_POS = 0.30;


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
        double f = Shooter.shotFraction(distanceIn); // 0 = closest shot, 1 = farthest
        if (Double.isNaN(f)) return DEFAULT_POS;
        return MIN_POS + (MAX_POS - MIN_POS) * f;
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
