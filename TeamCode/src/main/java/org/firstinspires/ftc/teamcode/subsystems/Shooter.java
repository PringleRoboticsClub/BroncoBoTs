package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.MathUtil;

/**
 * Turret flywheel: goBILDA 5203 6000 RPM (1:1, 28 CPR) -> 2 mm GT2 belt -> 96 mm wheel + added mass.
 *
 * Control law (all "power" values are normalized to 12 V, then voltage-compensated):
 *   power = kV * targetRPM + kS + kP * error + kI * integral(error) - kD * d(rpm)/dt
 *
 * Why custom instead of DcMotorEx.setVelocity(): we get voltage compensation, an integral that only
 * acts near the setpoint (no wind-up during spin-up), and every term is visible on FTC Dashboard.
 *
 * Tune with the "Tune: Flywheel" OpMode + Panels (http://192.168.43.1:8001, Graph + Configurables):
 *   1. Run "Tune: Flywheel FF Characterize" to get kV / kS.
 *   2. In "Tune: Flywheel", raise kP until recovery after a shot is fast without oscillation.
 *   3. Add a little kI only if a steady-state error remains.
 * All fields below are live-editable on the Panels "Shooter" configurables card.
 */
@Config
@Configurable
public class Shooter {
    // ---------- Hardware geometry ----------
    public static double MOTOR_TICKS_PER_REV = 28.0;     // 5203 6000 RPM bare motor encoder
    public static double WHEEL_PER_MOTOR = 1.0;          // belt ratio (wheel revs per motor rev); TODO(measure)
    public static boolean REVERSED = false;              // TODO(verify) flip if wheel spins backwards

    // ---------- Controller (power per wheel RPM, at 12 V) ----------
    public static double kV = 0.00022;       // FF characterize: ~4500 RPM at full power (12 V) TODO(paste exact RESULT)
    public static double kS = 0.03;          // TODO(tune)
    public static double kP = 0.0006;        // TODO(tune)
    public static double kI = 0.0;
    public static double kD = 0.0;           // on measured RPM (no kick when the target changes); usually 0 for a flywheel
    public static double I_ZONE_RPM = 250;   // integral only accumulates inside this error band
    public static double I_MAX = 0.15;       // max integral contribution (power)
    public static double NOMINAL_VOLTAGE = 12.0;
    public static double VELOCITY_FILTER = 0.6; // 0 = no filtering, 0.9 = heavy filtering

    // ---------- Readiness ----------
    public static double READY_TOLERANCE_RPM = 80;
    public static double READY_HOLD_SEC = 0.08;

    // ---------- Distance -> RPM: linear fit measured by the team ----------
    //   rpm = RPM_SLOPE * d + RPM_INTERCEPT, d = inches from the turret axis to the target cell,
    //   clamped to [MIN_SHOT_RPM, MAX_SHOT_RPM] (closest ~27.6 in, farthest ~86.6 in).
    // Measured in mm as rpm = 0.4674399 * d_mm + 1871.9197; slope * 25.4 gives the inch form below.
    // The hood follows the same span: MIN_POS at the closest shot, MAX_POS at the farthest.
    public static double RPM_SLOPE = 11.87297346;   // RPM per inch
    public static double RPM_INTERCEPT = 1871.9197;
    public static double MIN_SHOT_RPM = 2200;       // closest shot
    public static double MAX_SHOT_RPM = 2900;       // farthest shot
    public static double RPM_OFFSET = 0;     // driver trim, also editable from gamepad
    public static double DEFAULT_RPM = 2350; // used when we have no distance estimate

    private final DcMotorEx motor;
    private final VoltageMonitor voltage;

    private double targetRpm = 0;
    private double filteredRpm = 0;
    private double integral = 0;
    private double lastPower = 0;
    private double lastError = 0;
    private double prevRpm = 0;
    private boolean hasPrevError = false;
    private long lastNanos = 0;
    private double inToleranceSince = -1;

    public Shooter(HardwareMap hw, VoltageMonitor voltage) {
        this.voltage = voltage;
        motor = hw.get(DcMotorEx.class, RobotConfig.SHOOTER);
        motor.setDirection(REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // we close the loop ourselves
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // let the flywheel coast
    }

    /** Target wheel speed in RPM. 0 = coast to stop. */
    public void setTargetRpm(double rpm) {
        if (rpm != targetRpm) inToleranceSince = -1;
        targetRpm = Math.max(0, rpm);
    }

    /** Target from distance to the goal (inches), using the shot table + driver trim. */
    public void setTargetFromDistance(double distanceIn) {
        setTargetRpm(rpmForDistance(distanceIn));
    }

    public static double rpmForDistance(double distanceIn) {
        double base = Double.isNaN(distanceIn)
                ? DEFAULT_RPM
                : MathUtil.clamp(fitRpm(distanceIn), MIN_SHOT_RPM, MAX_SHOT_RPM);
        return base + RPM_OFFSET;
    }

    /** The fitted line, unclamped (distance in inches). */
    public static double fitRpm(double distanceIn) {
        return RPM_SLOPE * distanceIn + RPM_INTERCEPT;
    }

    /**
     * Where a shot from {@code distanceIn} sits between the closest (0) and farthest (1) shot, from the
     * fitted line. The hood uses this so it goes MIN_POS -> MAX_POS over the same distances.
     */
    public static double shotFraction(double distanceIn) {
        double span = MAX_SHOT_RPM - MIN_SHOT_RPM;
        if (Double.isNaN(distanceIn) || span <= 0) return Double.NaN;
        return MathUtil.clamp((fitRpm(distanceIn) - MIN_SHOT_RPM) / span, 0, 1);
    }

    /** Distance (inches) at which the fit gives {@code rpm}, e.g. the closest/farthest shot. */
    public static double distanceForRpm(double rpm) {
        return (rpm - RPM_INTERCEPT) / RPM_SLOPE;
    }

    public void stop() {
        setTargetRpm(0);
    }

    /** Call once per loop (after bulk cache clear). */
    public void update() {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0.02 : (now - lastNanos) / 1e9;
        lastNanos = now;

        double rawRpm = motor.getVelocity() / MOTOR_TICKS_PER_REV * 60.0 * WHEEL_PER_MOTOR;
        filteredRpm = VELOCITY_FILTER * filteredRpm + (1.0 - VELOCITY_FILTER) * rawRpm;

        if (targetRpm <= 0) {
            integral = 0;
            lastError = 0;
            hasPrevError = false;
            lastPower = 0;
            motor.setPower(0);
            return;
        }

        double error = targetRpm - filteredRpm;
        lastError = error;
        if (Math.abs(error) < I_ZONE_RPM) {
            integral += error * dt;
            if (kI != 0) integral = MathUtil.clamp(integral, -I_MAX / Math.abs(kI), I_MAX / Math.abs(kI));
        } else {
            integral = 0;
        }

        double dTerm = 0;
        if (hasPrevError && dt > 1e-4) dTerm = -kD * (filteredRpm - prevRpm) / dt;
        prevRpm = filteredRpm;
        hasPrevError = true;

        double power12v = kV * targetRpm + kS + kP * error + kI * integral + dTerm;
        double power = power12v * NOMINAL_VOLTAGE / voltage.getVoltage();
        lastPower = MathUtil.clamp(power, 0.0, 1.0); // never drive the flywheel backwards
        motor.setPower(lastPower);

        double t = now / 1e9;
        if (Math.abs(error) <= READY_TOLERANCE_RPM) {
            if (inToleranceSince < 0) inToleranceSince = t;
        } else {
            inToleranceSince = -1;
        }
    }

    /** True when the wheel has been inside the tolerance band for READY_HOLD_SEC. */
    public boolean isReady() {
        return targetRpm > 0 && inToleranceSince >= 0
                && (System.nanoTime() / 1e9 - inToleranceSince) >= READY_HOLD_SEC;
    }

    /** True when the wheel is within {@code toleranceRpm} of the target right now (no hold time). */
    public boolean isWithin(double toleranceRpm) {
        return targetRpm > 0 && Math.abs(targetRpm - filteredRpm) <= toleranceRpm;
    }

    /** Motor current, for diagnostics only (a separate, slower hub read). */
    public double readCurrentAmps() {
        return motor.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS);
    }

    public double getTargetRpm() { return targetRpm; }
    public double getRpm() { return filteredRpm; }
    public double getPower() { return lastPower; }

    /** Raw open-loop power, used by the feedforward characterization OpMode. */
    public void setRawPower(double power) {
        targetRpm = 0;
        motor.setPower(power);
        lastPower = power;
    }

    /** Updates the velocity estimate without running the controller (for characterization). */
    public double measureRpm() {
        double rawRpm = motor.getVelocity() / MOTOR_TICKS_PER_REV * 60.0 * WHEEL_PER_MOTOR;
        filteredRpm = VELOCITY_FILTER * filteredRpm + (1.0 - VELOCITY_FILTER) * rawRpm;
        return filteredRpm;
    }

    /** Numeric keys are graphable on FTC Dashboard. */
    public void addTelemetry(Telemetry t) {
        t.addData("shooter/targetRpm", targetRpm);
        t.addData("shooter/rpm", filteredRpm);
        t.addData("shooter/error", lastError);
        t.addData("shooter/power", lastPower);
        t.addData("shooter/ready", isReady());
    }
}
