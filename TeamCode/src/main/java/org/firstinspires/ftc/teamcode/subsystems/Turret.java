package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.MathUtil;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

/**
 * Turret driven by a goBILDA dual-mode SPEED servo used in SERVO (positional) mode.
 *
 * ANGLE CONVENTION: degrees in the ROBOT frame, 0 = shooter facing robot-forward, positive =
 * counter-clockwise seen from above. The shooter fires out the BACK of the robot (the intake is at
 * the front), so the turret's HOME is 180 deg.
 *
 * TRAVEL: the servo drives a small gear on a big turret gear, so the servo's full stroke gives only
 * 120 deg of turret travel, centred on home: the turret can reach [120, 240] deg (+/-60 from back).
 * Everything outside that (the front and both sides) is the dead zone it never crosses.
 *   - Any requested angle is resolved to an equivalent angle (+/- n*360) INSIDE the limits, choosing
 *     the one closest to where the turret is now. If the target is in the dead zone, the turret parks
 *     at the nearer limit; once the target comes out the other side it unwinds the long way round
 *     (never through the wires). WRAP_HYSTERESIS_DEG stops it flip-flopping near the seam.
 *   - The servo command is always clamped inside the limits, so a bad target can't wind the wires.
 *
 * NO FEEDBACK: a positional servo reports nothing, so {@link #getAngleDeg()} is a MODEL: the
 * commanded angle, rate-limited to SLEW_DEG_PER_SEC (set it to the turret's real speed with
 * "Tune: Turret" STEP mode). Readiness ("on target") uses that model.
 *
 * HOMING: the constructor commands HOME (directly back), so the turret finds home every INIT.
 * If a previous OpMode left it elsewhere (PoseStorage.turretDeg) it travels home during INIT.
 *
 * Tune with "Tune: Turret" + Panels ("Turret" configurables).
 */
@Config
@Configurable
public class Turret {
    // ---------- Wiring-safe travel ----------
    public static double HOME_DEG = 180;             // direction the turret faces when homed: directly BACK
    public static double HALF_RANGE_DEG = 60;        // travel each side of home (120 total: the servo's full stroke through the gears)
    public static double LIMIT_MARGIN_DEG = 3;       // stay this far inside the limit
    public static double WRAP_HYSTERESIS_DEG = 15;

    // ---------- Servo mapping ----------
    public static double SERVO_RANGE_DEG = 300;        // servo shaft travel for position 0 -> 1 in servo mode TODO(verify)
    public static double SERVO_DEG_PER_TURRET_DEG = 2.5; // servo deg per turret deg: small gear drives big gear, 300 servo deg -> 120 turret deg
    public static double SERVO_HOME_POS = 0.5;         // servo position when the turret faces HOME_DEG TODO(measure)
    public static boolean SERVO_REVERSED = false;      // TODO(verify): + turret deg (CCW) must be + servo position

    // ---------- Motion ----------
    public static double SLEW_DEG_PER_SEC = 300;     // model of the real turret speed TODO(measure)
    public static double LEAD_SEC = 0.0;             // aim this many seconds ahead using the feedforward rate
    public static double TOLERANCE_DEG = 2.0;

    private final ServoImplEx servo;

    private double desiredDeg = HOME_DEG;  // what the caller asked for (any wrap)
    private double targetDeg = HOME_DEG;   // wiring-safe resolved target inside limits
    private double ffDegPerSec = 0;
    private double angleDeg;               // modelled actual angle
    private double cmdServoPos;
    private long lastNanos = 0;
    private boolean clamped = false;
    private boolean enabled = true;
    private boolean rawMode = false;

    public Turret(HardwareMap hw) {
        servo = hw.get(ServoImplEx.class, RobotConfig.TURRET_SERVO);
        double start = Double.isNaN(PoseStorage.turretDeg) ? HOME_DEG : PoseStorage.turretDeg;
        angleDeg = MathUtil.clamp(start, minDeg(), maxDeg());
        targetDeg = HOME_DEG;
        desiredDeg = HOME_DEG;
        cmdServoPos = servoPosition(angleDeg);
        servo.setPosition(cmdServoPos);
    }

    // ------------------------------------------------------------------ limits & mapping

    public static double minDeg() { return HOME_DEG - HALF_RANGE_DEG + LIMIT_MARGIN_DEG; }
    public static double maxDeg() { return HOME_DEG + HALF_RANGE_DEG - LIMIT_MARGIN_DEG; }

    /** Servo position (0..1) that points the turret at {@code angleDeg} (robot frame). */
    public static double servoPosition(double angleDeg) {
        double sgn = SERVO_REVERSED ? -1 : 1;
        double pos = SERVO_HOME_POS + sgn * (angleDeg - HOME_DEG) * SERVO_DEG_PER_TURRET_DEG / SERVO_RANGE_DEG;
        return MathUtil.clamp(pos, 0.0, 1.0);
    }

    /** Inverse of {@link #servoPosition}. */
    public static double angleForServoPosition(double pos) {
        double sgn = SERVO_REVERSED ? -1 : 1;
        return HOME_DEG + sgn * (pos - SERVO_HOME_POS) * SERVO_RANGE_DEG / SERVO_DEG_PER_TURRET_DEG;
    }

    /** Turret degrees the servo can travel each side of home before hitting 0 or 1. */
    public static double servoReachDeg() {
        return Math.min(SERVO_HOME_POS, 1 - SERVO_HOME_POS) * SERVO_RANGE_DEG / SERVO_DEG_PER_TURRET_DEG;
    }

    /** False when the servo's range can't cover the wiring-safe travel (fix the gearing or SERVO_HOME_POS). */
    public static boolean servoCoversRange() {
        return servoReachDeg() >= HALF_RANGE_DEG - LIMIT_MARGIN_DEG;
    }

    // ------------------------------------------------------------------ commands

    /** Requests a robot-frame angle (any value; it is wrapped safely). */
    public void setTargetDeg(double deg) {
        desiredDeg = deg;
        targetDeg = resolveWithHysteresis(deg);
        clamped = Math.abs(MathUtil.wrapDeg(targetDeg - deg)) > 0.5;
    }

    /** Velocity feedforward in deg/s (the rate the aim angle is changing). */
    public void setFeedforwardDegPerSec(double degPerSec) {
        ffDegPerSec = degPerSec;
    }

    /** Disabled = servo PWM off (turret goes limp). Used by tuners for hand-positioning. */
    public void setEnabled(boolean enabled) {
        if (enabled == this.enabled) return;
        this.enabled = enabled;
        if (enabled) servo.setPwmEnable(); else servo.setPwmDisable();
    }

    /**
     * Calibration: send a raw servo position (0..1), bypassing the wiring limits. The modelled angle
     * jumps to it. ONLY for use while measuring the servo mapping with the turret clear of the wires.
     */
    public void setRawServoPosition(double pos) {
        rawMode = true;
        cmdServoPos = MathUtil.clamp(pos, 0, 1);
        angleDeg = angleForServoPosition(cmdServoPos);
        servo.setPosition(cmdServoPos);
    }

    /** Leave raw mode; normal limited control resumes from the current modelled angle. */
    public void exitRawMode() {
        rawMode = false;
        angleDeg = MathUtil.clamp(angleDeg, minDeg(), maxDeg());
    }

    public void update() {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0.02 : Math.min(0.1, (now - lastNanos) / 1e9);
        lastNanos = now;
        if (rawMode) return;

        double cmdTarget = MathUtil.clamp(targetDeg + LEAD_SEC * ffDegPerSec, minDeg(), maxDeg());
        double maxStep = Math.max(1e-6, SLEW_DEG_PER_SEC) * dt;
        angleDeg += MathUtil.clamp(cmdTarget - angleDeg, -maxStep, maxStep);
        angleDeg = MathUtil.clamp(angleDeg, minDeg(), maxDeg());
        cmdServoPos = servoPosition(angleDeg);
        if (enabled) servo.setPosition(cmdServoPos);
        PoseStorage.turretDeg = angleDeg;
    }

    // ------------------------------------------------------------------ target resolution

    private double resolveWithHysteresis(double desired) {
        double t = resolveSafeTarget(desired, angleDeg, minDeg(), maxDeg());
        // Avoid a near-full-rotation swing when the target hovers around the dead zone seam.
        if (Math.abs(t - angleDeg) > 180) {
            double mid = HOME_DEG;
            double nearLimit = angleDeg >= mid ? maxDeg() : minDeg();
            if (Math.abs(MathUtil.wrapDeg(desired - nearLimit)) < WRAP_HYSTERESIS_DEG) return nearLimit;
        }
        return t;
    }

    /**
     * Picks the equivalent of {@code desired} (mod 360) inside [min, max] closest to {@code current}.
     * If no equivalent is inside the limits (target is in the wiring dead zone), returns the limit
     * angularly closest to the desired direction.
     */
    public static double resolveSafeTarget(double desired, double current, double min, double max) {
        double base = MathUtil.wrapDeg(desired);
        double best = Double.NaN;
        double bestDist = Double.POSITIVE_INFINITY;
        for (int k = -3; k <= 3; k++) {
            double c = base + 360.0 * k;
            if (c >= min && c <= max && Math.abs(c - current) < bestDist) {
                best = c;
                bestDist = Math.abs(c - current);
            }
        }
        if (!Double.isNaN(best)) return best;
        double toMin = Math.abs(MathUtil.wrapDeg(desired - min));
        double toMax = Math.abs(MathUtil.wrapDeg(desired - max));
        return toMin < toMax ? min : max;
    }

    // ------------------------------------------------------------------ getters

    /** Modelled actual angle (robot frame, deg). */
    public double getAngleDeg() { return angleDeg; }
    public double getTargetDeg() { return targetDeg; }
    public double getDesiredDeg() { return desiredDeg; }
    /** True when the requested angle is in the wiring dead zone and we are parked at a limit. */
    public boolean isClamped() { return clamped; }
    public boolean atTarget() { return Math.abs(targetDeg - angleDeg) <= TOLERANCE_DEG; }
    public double getServoPosition() { return cmdServoPos; }

    public void addTelemetry(Telemetry t) {
        t.addData("turret/angleDeg", angleDeg);
        t.addData("turret/targetDeg", targetDeg);
        t.addData("turret/desiredDeg", desiredDeg);
        t.addData("turret/servoPos", cmdServoPos);
        t.addData("turret/atLimit", clamped);
    }
}
