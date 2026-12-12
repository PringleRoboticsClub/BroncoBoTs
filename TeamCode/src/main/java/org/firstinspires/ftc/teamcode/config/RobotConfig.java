package org.firstinspires.ftc.teamcode.config;

/**
 * Hardware-map names for the BIOBUZZ robot. These MUST match the names in the
 * Driver Station robot configuration exactly (case sensitive).
 *
 * Motors
 *   frontLeft / frontRight / backLeft / backRight  goBILDA drive motors
 *   shooterMotor    goBILDA 5203 6000 RPM (1:1), drives the flywheel on the turret
 *   intakeMotor     FRONT intake: drives two sets of shafts that pull balls fast into the funnel
 *   transferMotor   FUNNEL wheels: moves the ball through the funnel and lifts it into the turret
 * Servos (all goBILDA dual-mode speed servos, used in SERVO (positional) mode)
 *   turretServo     rotates the turret (120 deg of travel, +/-60 about home = pointing BACK)
 *   hoodServo       adjustable hood on the underarm shooter (changes the shot trajectory)
 *   armLeft / armRight   arm in front of the robot (mirrored pair)
 * I2C
 *   pinpoint   goBILDA Pinpoint odometry computer (configure as "goBILDA Pinpoint Odometry Computer")
 *   imu        Control Hub IMU (used by field-centric drive)
 * There is no camera and no gate.
 */
public final class RobotConfig {
    private RobotConfig() {}

    // Drive
    public static final String FRONT_LEFT  = "frontLeft";
    public static final String FRONT_RIGHT = "frontRight";
    public static final String BACK_LEFT   = "backLeft";
    public static final String BACK_RIGHT  = "backRight";
    public static final String IMU         = "imu";
    public static final String PINPOINT    = "pinpoint";

    // Mechanisms
    public static final String SHOOTER      = "shooterMotor";
    public static final String INTAKE       = "intakeMotor";
    public static final String TRANSFER     = "transferMotor";
    public static final String TURRET_SERVO = "turretServo";
    public static final String HOOD_SERVO   = "hoodServo";
    public static final String ARM_LEFT     = "armLeft";
    public static final String ARM_RIGHT    = "armRight";
}
