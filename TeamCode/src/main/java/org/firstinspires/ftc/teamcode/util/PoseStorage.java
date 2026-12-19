package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;

/**
 * Hands state from Autonomous to TeleOp. Static fields survive between OpModes as long as the
 * Robot Controller app is not restarted.
 */
public final class PoseStorage {
    private PoseStorage() {}

    /**
     * Last robot pose from the Pinpoint at the end of auto, in FIELD coordinates (Pedro: inches /
     * radians, see FieldConfig). Null = unknown, TeleOp starts from the alliance start pose.
     */
    public static Pose pose = null;

    /**
     * True only when {@link #pose} was written by Autonomous and no TeleOp has used it yet. TeleOp only
     * trusts {@link #pose} when this is set; otherwise it starts from the alliance start pose (a pose
     * left over from an earlier TeleOp or tuner would put the robot in the wrong place).
     */
    public static boolean poseFromAuto = false;

    /** Alliance that was last run, so TeleOp can default to it. */
    public static Alliance alliance = Alliance.RED;

    /** Last turret angle the servo was commanded to (robot frame, deg). NaN = unknown (assume home). */
    public static double turretDeg = Double.NaN;
}
