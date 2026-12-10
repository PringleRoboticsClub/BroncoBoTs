package org.firstinspires.ftc.teamcode.aim;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.MathUtil;

/**
 * Keeps the turret pointed at our alliance's hive using ONLY the Pinpoint pose (no camera).
 *
 * Every loop:
 *   1. pick the hive: our alliance + the half of the field the robot is currently in
 *      (FieldConfig.select, with hysteresis at the split line)
 *   2. compute the field vector from the turret pivot to the hive, then express its direction in the
 *      ROBOT frame: that is the angle the turret must be at (0 = robot forward, CCW positive; the
 *      shooter faces BACK at 180)
 *   3. the rate of change of that angle is passed on as velocity feedforward so the turret leads
 *      while the robot drives and spins.
 *
 * Geometry: robot frame is x = forward, y = left (inches), angles CCW-positive, matching Pedro.
 */
@Config
@Configurable
public class TurretAimer {
    /** Turret rotation axis relative to the robot centre (inches; x forward, y left). TODO(measure) */
    public static double TURRET_X_IN = 0.0, TURRET_Y_IN = 0.0;
    /** Aim trim (deg, + = CCW), e.g. to compensate for ball spin curving the shot. */
    public static double AIM_OFFSET_DEG = 0.0;
    /** 0 = no filtering of the feedforward rate, 0.9 = heavy filtering. */
    public static double FF_FILTER = 0.7;
    /** Feedforward is clamped to this (deg/s) so a pose glitch can't whip the turret. */
    public static double MAX_FF_DEG_PER_SEC = 400;

    private FieldConfig.Hive hive = null;
    private double desiredTurretDeg = 0;
    private double prevDesired = Double.NaN;
    private long prevNanos = 0;
    private double ffDegPerSec = 0;
    private double distanceIn = Double.NaN;
    private boolean valid = false;

    public void update(Pose robotPose, Alliance alliance) {
        long now = System.nanoTime();
        hive = FieldConfig.select(alliance, robotPose.x(), robotPose.y(), hive);

        double h = robotPose.heading();
        double pivotX = robotPose.x() + TURRET_X_IN * Math.cos(h) - TURRET_Y_IN * Math.sin(h);
        double pivotY = robotPose.y() + TURRET_X_IN * Math.sin(h) + TURRET_Y_IN * Math.cos(h);
        double dx = hive.x - pivotX, dy = hive.y - pivotY;
        distanceIn = Math.hypot(dx, dy);
        desiredTurretDeg = MathUtil.wrapDeg(Math.toDegrees(Math.atan2(dy, dx) - h) + AIM_OFFSET_DEG);
        valid = true;

        if (!Double.isNaN(prevDesired) && now > prevNanos) {
            double dt = (now - prevNanos) / 1e9;
            double rate = MathUtil.wrapDeg(desiredTurretDeg - prevDesired) / dt;
            ffDegPerSec = FF_FILTER * ffDegPerSec + (1 - FF_FILTER) * rate;
            ffDegPerSec = MathUtil.clamp(ffDegPerSec, -MAX_FF_DEG_PER_SEC, MAX_FF_DEG_PER_SEC);
        }
        prevDesired = desiredTurretDeg;
        prevNanos = now;
    }

    /** True once a pose has been processed. */
    public boolean hasTarget() { return valid; }

    /** Robot-frame turret angle that faces the hive (deg, CCW+, wrapped to +/-180). */
    public double getDesiredTurretDeg() { return desiredTurretDeg; }

    public double getFeedforwardDegPerSec() { return ffDegPerSec; }

    /** Horizontal distance from the turret axis to the hive (inches), NaN until the first update. */
    public double getDistanceIn() { return distanceIn; }

    public FieldConfig.Hive getHive() { return hive; }

    /** Forget the selected hive (call when the alliance changes). */
    public void forget() {
        hive = null;
        valid = false;
        prevDesired = Double.NaN;
        ffDegPerSec = 0;
    }

    public void addTelemetry(Telemetry t) {
        t.addData("aim/hive", hive == null ? "none" : hive.name());
        t.addData("aim/desiredDeg", desiredTurretDeg);
        t.addData("aim/ffDegPerSec", ffDegPerSec);
        t.addData("aim/distanceIn", distanceIn);
    }
}
