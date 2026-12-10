package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.VoltageMonitor;
import org.firstinspires.ftc.teamcode.util.Tel;

import java.util.List;

/**
 * Flywheel PID tuning with Panels.
 *
 * SETUP: connect to the robot Wi-Fi and open Panels at http://192.168.43.1:8001
 *   - Graph widget: add shooter/targetRpm, shooter/rpm (and shooter/power, shooter/error).
 *   - Configurables: edit kV, kS, kP, kI, kD, I_ZONE_RPM... on the "Shooter" card, and the test
 *     targets on the "FlywheelTuner" card. Edits apply immediately.
 *
 * HOW TO TUNE
 *   1. Run "Tune: Flywheel FF Characterize" first for kV / kS (set kP, kI, kD = 0 to see FF alone).
 *   2. SQUARE for STEP mode (square wave LOW <-> HIGH). After every step this OpMode prints
 *      rise time, overshoot, settling time and steady-state error.
 *   3. Raise kP until the rise is quick without ringing. Add a little kI only if the steady-state error
 *      stays; kD only if kP rings.
 *   4. Hold R1 to FEED balls: it prints the RPM dip of each shot and the recovery time. Aim for a
 *      small dip and fast recovery (that is what limits your shot rate).
 *   5. Copy the final values into Shooter.java.
 *
 * gamepad1 (PS5):  CROSS = flywheel on/off   SQUARE = step mode on/off   dpad up/down = TARGET_RPM +/-100
 *                  R1 (hold) = feed balls (both intake motors) to measure shot recovery
 */
@Config
@Configurable
@TeleOp(name = "Tune: Flywheel", group = "Tuning")
public class FlywheelTuner extends OpMode {
    public static double TARGET_RPM = 3000;
    public static double STEP_LOW_RPM = 2500;
    public static double STEP_HIGH_RPM = 3500;
    public static double STEP_PERIOD_SEC = 3.0;
    /** "Settled" = within this many RPM of the target. */
    public static double SETTLE_BAND_RPM = 80;

    private List<LynxModule> hubs;
    private Shooter shooter;
    private Intake intake;
    private Telemetry tel;
    private boolean on = false;
    private boolean stepMode = false;

    // ---- step response metrics ----
    private double lastTarget = 0;
    private double stepStartSec, stepFromRpm, stepPeak, lastOutsideBandSec;
    private boolean measuring = false;
    private double riseSec = Double.NaN;
    private double mRise = Double.NaN, mOvershootPct = Double.NaN, mSettle = Double.NaN, mSsError = Double.NaN;

    // ---- shot recovery metrics ----
    private boolean feedingPrev = false;
    private double feedMinRpm, feedStartRpm, feedEndSec;
    private boolean recovering = false;
    private double mDip = Double.NaN, mRecover = Double.NaN;

    @Override
    public void init() {
        tel = Tel.create(telemetry);
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule h : hubs) h.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        shooter = new Shooter(hardwareMap, new VoltageMonitor(hardwareMap));
        intake = new Intake(hardwareMap);
        tel.addLine("Panels: http://192.168.43.1:8001  (Graph: shooter/targetRpm, shooter/rpm)");
        tel.addLine("CROSS: on/off   SQUARE: step mode   dpad: +/-100 rpm   R1: feed");
        tel.update();
    }

    @Override
    public void loop() {
        for (LynxModule h : hubs) h.clearBulkCache();
        double now = getRuntime();

        if (gamepad1.crossWasPressed()) on = !on;
        if (gamepad1.squareWasPressed()) stepMode = !stepMode;
        if (gamepad1.dpadUpWasPressed()) TARGET_RPM += 100;
        if (gamepad1.dpadDownWasPressed()) TARGET_RPM = Math.max(0, TARGET_RPM - 100);

        double target = TARGET_RPM;
        if (stepMode) {
            boolean high = ((long) (now / STEP_PERIOD_SEC)) % 2 == 1;
            target = high ? STEP_HIGH_RPM : STEP_LOW_RPM;
        }
        target = on ? target : 0;
        shooter.setTargetRpm(target);

        boolean feed = gamepad1.right_bumper;
        intake.set(feed ? Intake.State.FEED : Intake.State.OFF);

        shooter.update();
        intake.update();
        double rpm = shooter.getRpm();

        trackStep(now, target, rpm);
        trackFeed(now, feed, target, rpm);

        tel.addData("mode", stepMode ? "STEP" : "CONSTANT");
        tel.addData("on", on);
        shooter.addTelemetry(tel);
        tel.addData("step/riseSec(90%)", mRise);
        tel.addData("step/overshootPct", mOvershootPct);
        tel.addData("step/settleSec", mSettle);
        tel.addData("step/steadyStateErrRpm", mSsError);
        tel.addData("shot/dipRpm", mDip);
        tel.addData("shot/recoverySec", mRecover);
        tel.update();
    }

    /** Measures the response of the last change of target (only for upward steps and spin-up). */
    private void trackStep(double now, double target, double rpm) {
        if (target != lastTarget) {
            // finalize the previous step's steady-state error before starting a new one
            if (measuring && lastTarget > 0) mSsError = lastTarget - rpm;
            measuring = target > 0 && target > rpm;
            stepStartSec = now;
            stepFromRpm = rpm;
            stepPeak = rpm;
            riseSec = Double.NaN;
            lastOutsideBandSec = now;
            lastTarget = target;
            return;
        }
        if (!measuring) return;
        stepPeak = Math.max(stepPeak, rpm);
        if (Double.isNaN(riseSec) && rpm >= stepFromRpm + 0.9 * (target - stepFromRpm)) {
            riseSec = now - stepStartSec;
            mRise = riseSec;
        }
        if (Math.abs(target - rpm) > SETTLE_BAND_RPM) lastOutsideBandSec = now;
        double sinceOutside = now - lastOutsideBandSec;
        if (sinceOutside > 0.5) { // inside the band for 0.5 s -> settled
            mSettle = lastOutsideBandSec - stepStartSec;
            mOvershootPct = Math.max(0, (stepPeak - target) / Math.max(1, target - stepFromRpm) * 100);
            mSsError = target - rpm;
            measuring = false;
        }
    }

    /** Measures the RPM dip while feeding and how long the flywheel takes to recover afterwards. */
    private void trackFeed(double now, boolean feeding, double target, double rpm) {
        if (feeding && !feedingPrev) {
            feedStartRpm = rpm;
            feedMinRpm = rpm;
            recovering = false;
        }
        if (feeding) feedMinRpm = Math.min(feedMinRpm, rpm);
        if (!feeding && feedingPrev) {
            mDip = feedStartRpm - feedMinRpm;
            feedEndSec = now;
            recovering = true;
        }
        if (recovering && !feeding) {
            feedMinRpm = Math.min(feedMinRpm, rpm);
            if (target > 0 && Math.abs(target - rpm) <= SETTLE_BAND_RPM) {
                mRecover = now - feedEndSec;
                mDip = feedStartRpm - feedMinRpm;
                recovering = false;
            }
        }
        feedingPrev = feeding;
    }

    @Override
    public void stop() {
        shooter.stop();
        shooter.update();
        intake.set(Intake.State.OFF);
        intake.update();
    }
}
