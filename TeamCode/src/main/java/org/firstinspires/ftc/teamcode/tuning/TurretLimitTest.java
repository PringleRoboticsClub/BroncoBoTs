package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.MathUtil;
import org.firstinspires.ftc.teamcode.util.Tel;

import java.util.List;

/**
 * Validates the turret's wiring-safe travel, slowly. Run "Tune: Turret" CALIBRATE first so the angles
 * are right. The turret homes to directly BACK at INIT.
 *
 * gamepad1 (PS5), all HOLD-to-move (release = the turret holds where it is):
 *   L1     turn slowly toward the MIN limit and stop there
 *   R1     turn slowly toward the MAX limit and stop there
 *   CROSS  turn slowly back to home (directly back)
 *
 * At each limit, check the wires still have slack. If not, lower Turret.HALF_RANGE_DEG (or raise
 * LIMIT_MARGIN_DEG) in Panels - it takes effect immediately - then copy the final values into Turret.java.
 */
@Config
@Configurable
@TeleOp(name = "Tune: Turret Limits", group = "Tuning")
public class TurretLimitTest extends OpMode {
    public static double SLOW_DEG_PER_SEC = 15;

    private List<LynxModule> hubs;
    private Turret turret;
    private Telemetry tel;
    private double target = Turret.HOME_DEG;
    private double lastT = 0;

    @Override
    public void init() {
        tel = Tel.create(telemetry);
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule h : hubs) h.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        turret = new Turret(hardwareMap);
        tel.addLine("Hold L1 = slowly to MIN limit, R1 = slowly to MAX limit, CROSS = back to home.");
        tel.addData("Limits", "MIN %.1f  /  MAX %.1f deg (home %.0f)", Turret.minDeg(), Turret.maxDeg(), Turret.HOME_DEG);
        tel.update();
    }

    @Override
    public void start() {
        lastT = getRuntime();
        target = turret.getAngleDeg();
    }

    @Override
    public void loop() {
        double t = getRuntime();
        double dt = Math.max(1e-3, t - lastT);
        lastT = t;
        for (LynxModule h : hubs) h.clearBulkCache();

        double step = SLOW_DEG_PER_SEC * dt;
        String action = "holding";
        if (gamepad1.left_bumper) {
            target = Math.max(target - step, Turret.minDeg());
            action = "-> MIN";
        } else if (gamepad1.right_bumper) {
            target = Math.min(target + step, Turret.maxDeg());
            action = "-> MAX";
        } else if (gamepad1.cross) {
            target = target > Turret.HOME_DEG ? Math.max(target - step, Turret.HOME_DEG)
                    : Math.min(target + step, Turret.HOME_DEG);
            action = "-> HOME";
        }
        target = MathUtil.clamp(target, Turret.minDeg(), Turret.maxDeg()); // limits can be edited live

        turret.setTargetDeg(target);
        turret.setFeedforwardDegPerSec(0);
        turret.update();

        boolean atMin = target <= Turret.minDeg() + 1e-6;
        boolean atMax = target >= Turret.maxDeg() - 1e-6;
        tel.addData("Status", atMin ? "AT MIN LIMIT - check wire slack"
                : atMax ? "AT MAX LIMIT - check wire slack" : action);
        tel.addData("Limits", "MIN %.1f  /  MAX %.1f deg (home %.0f)", Turret.minDeg(), Turret.maxDeg(), Turret.HOME_DEG);
        tel.addData("Angle / target", "%.1f / %.1f deg", turret.getAngleDeg(), target);
        turret.addTelemetry(tel);
        tel.update();
    }
}
