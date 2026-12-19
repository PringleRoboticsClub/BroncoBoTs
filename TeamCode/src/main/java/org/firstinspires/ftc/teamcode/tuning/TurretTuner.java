package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Tel;

import java.util.List;

/**
 * Turret servo setup + testing. The turret servo has NO feedback, so the angles come from a model
 * (Turret.SERVO_* settings) that you calibrate here.
 *
 * Modes (gamepad1 TRIANGLE cycles):
 *   CALIBRATE  RAW servo positions, no wiring limits - go slowly and watch the wires.
 *              dpad up/down = +/-0.01, dpad left/right = +/-0.05, SHARE = SERVO_HOME_POS.
 *              1. Move the turret to point directly BACK, press CIRCLE to record point A, and set
 *                 POINT_A_DEG = 180 (Panels: "TurretTuner").
 *              2. Move it a known angle away (e.g. 90 deg toward the side, measure with a protractor),
 *                 press SQUARE to record point B and set POINT_B_DEG to its robot-frame angle
 *                 (0 = forward, + = counter-clockwise from above).
 *              3. Copy the computed SERVO_DEG_PER_TURRET_DEG, SERVO_HOME_POS and SERVO_REVERSED into
 *                 Turret (Panels "Turret" card), then check that +angle really is counter-clockwise.
 *   STEP       square wave between HOME +/- STEP_DEG. Raise Turret.SLEW_DEG_PER_SEC until the turret
 *              just keeps up with the model (time a move with a stopwatch / phone video: SLEW_DEG_PER_SEC
 *              should equal STEP_DEG*2 / travel time). Set SLEW very high to see the servo's own speed.
 *   STICK      gamepad1 right stick direction = desired angle (stick up = robot FRONT). Point it at the
 *              front to see the wiring dead zone: the turret must park at a limit, never cross it.
 *   SWEEP      desired angle increases forever at SWEEP_DEG_PER_SEC. The turret must stop at the limit,
 *              then unwind the long way round - it must NEVER cross the dead zone.
 * gamepad1 CROSS (STEP/STICK) = go home (directly back), CIRCLE = home - 90, SQUARE = home + 90.
 */
@Config
@Configurable
@TeleOp(name = "Tune: Turret", group = "Tuning")
public class TurretTuner extends OpMode {
    public static double STEP_DEG = 45;
    public static double STEP_PERIOD_SEC = 2.0;
    public static double SWEEP_DEG_PER_SEC = 45;
    public static double POINT_A_DEG = 180;   // robot-frame angle of the turret at calibration point A
    public static double POINT_B_DEG = 90;    // robot-frame angle of the turret at calibration point B

    private enum Mode { CALIBRATE, STEP, STICK, SWEEP }

    private Mode mode = Mode.CALIBRATE;
    private List<LynxModule> hubs;
    private Turret turret;
    private Telemetry tel;
    private double rawPos = Turret.SERVO_HOME_POS;
    private double posA = Double.NaN, posB = Double.NaN;
    private double sweepDeg = Turret.HOME_DEG;
    private double manualTarget = Double.NaN;
    private double lastT = 0;

    @Override
    public void init() {
        tel = Tel.create(telemetry);
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule h : hubs) h.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        turret = new Turret(hardwareMap); // commands HOME
        tel.addLine("Turret commanded to HOME (directly back).");
        tel.addLine("TRIANGLE: cycle mode (starts in CALIBRATE: raw servo positions, NO limits)");
        tel.update();
    }

    @Override
    public void loop() {
        double t = getRuntime();
        double dt = Math.max(1e-3, t - lastT);
        lastT = t;
        for (LynxModule h : hubs) h.clearBulkCache();

        if (gamepad1.triangleWasPressed()) {
            mode = Mode.values()[(mode.ordinal() + 1) % Mode.values().length];
            sweepDeg = turret.getAngleDeg();
            manualTarget = Double.NaN;
            if (mode == Mode.CALIBRATE) rawPos = turret.getServoPosition(); else turret.exitRawMode();
        }
        if (gamepad1.crossWasPressed()) manualTarget = Turret.HOME_DEG;
        if (gamepad1.circleWasPressed()) manualTarget = Turret.HOME_DEG - 90;
        if (gamepad1.squareWasPressed()) manualTarget = Turret.HOME_DEG + 90;

        switch (mode) {
            case CALIBRATE:
                if (gamepad1.dpadUpWasPressed()) rawPos += 0.01;
                if (gamepad1.dpadDownWasPressed()) rawPos -= 0.01;
                if (gamepad1.dpadRightWasPressed()) rawPos += 0.05;
                if (gamepad1.dpadLeftWasPressed()) rawPos -= 0.05;
                if (gamepad1.shareWasPressed()) rawPos = Turret.SERVO_HOME_POS;
                rawPos = Math.max(0, Math.min(1, rawPos));
                turret.setRawServoPosition(rawPos);
                if (gamepad1.circleWasPressed()) posA = rawPos;
                if (gamepad1.squareWasPressed()) posB = rawPos;
                break;
            case STEP:
                if (!Double.isNaN(manualTarget)) {
                    turret.setTargetDeg(manualTarget);
                } else {
                    boolean pos = ((long) (t / STEP_PERIOD_SEC)) % 2 == 0;
                    turret.setTargetDeg(Turret.HOME_DEG + (pos ? STEP_DEG : -STEP_DEG));
                }
                break;
            case STICK:
                double sx = gamepad1.right_stick_x, sy = -gamepad1.right_stick_y;
                if (Math.hypot(sx, sy) > 0.6) {
                    // stick up = robot-forward (0 deg), stick left = +90 (CCW)
                    turret.setTargetDeg(Math.toDegrees(Math.atan2(-sx, sy)));
                } else if (!Double.isNaN(manualTarget)) {
                    turret.setTargetDeg(manualTarget);
                }
                break;
            case SWEEP:
                sweepDeg += SWEEP_DEG_PER_SEC * dt;
                turret.setTargetDeg(sweepDeg);
                break;
        }
        turret.setFeedforwardDegPerSec(0);
        turret.update();

        tel.addData("mode", mode);
        tel.addData("limits", String.format("[%.0f, %.0f] deg, home %.0f", Turret.minDeg(), Turret.maxDeg(), Turret.HOME_DEG));
        if (!Turret.servoCoversRange()) {
            tel.addLine("!! servo range covers only +/-" + Math.round(Turret.servoReachDeg())
                    + " deg of turret: fix SERVO_DEG_PER_TURRET_DEG / SERVO_HOME_POS !!");
        }
        if (mode == Mode.CALIBRATE) addCalibration();
        turret.addTelemetry(tel);
        tel.update();
    }

    private void addCalibration() {
        tel.addData("raw servo position", rawPos);
        tel.addData("point A (CIRCLE)", Double.isNaN(posA) ? "not recorded" : String.format("pos %.3f = %.0f deg", posA, POINT_A_DEG));
        tel.addData("point B (SQUARE)", Double.isNaN(posB) ? "not recorded" : String.format("pos %.3f = %.0f deg", posB, POINT_B_DEG));
        if (!Double.isNaN(posA) && !Double.isNaN(posB) && posA != posB && POINT_A_DEG != POINT_B_DEG) {
            double dPos = posB - posA, dDeg = POINT_B_DEG - POINT_A_DEG;
            boolean reversed = dPos * dDeg < 0;
            double ratio = Math.abs(dPos) * Turret.SERVO_RANGE_DEG / Math.abs(dDeg); // servo deg per turret deg
            double sgn = reversed ? -1 : 1;
            double homePos = posA - sgn * (POINT_A_DEG - Turret.HOME_DEG) * ratio / Turret.SERVO_RANGE_DEG;
            tel.addLine("RESULT -> Turret.SERVO_DEG_PER_TURRET_DEG = " + String.format("%.3f", ratio));
            tel.addLine("RESULT -> Turret.SERVO_HOME_POS = " + String.format("%.3f", homePos));
            tel.addLine("RESULT -> Turret.SERVO_REVERSED = " + reversed);
            double reach = Math.min(homePos, 1 - homePos) * Turret.SERVO_RANGE_DEG / ratio;
            tel.addLine(String.format("servo can reach +/-%.0f deg about home (need %.0f)", reach, Turret.HALF_RANGE_DEG));
        }
    }

    @Override
    public void stop() {
        turret.exitRawMode();
    }
}
