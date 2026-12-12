package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.Tel;

import java.util.List;

/**
 * Hood servo test. Two modes (TRIANGLE toggles):
 *   MANUAL  dpad up/down = +/-0.01, dpad left/right = +/-0.05. Find the lowest and highest useful
 *           positions and set Hood.MIN_POS / MAX_POS so the hood never hits its stops. Note the
 *           position that gives a good shot at each distance (better: use "Tune: Shot Table").
 *   TABLE   dpad up/down = test distance +/-6 in (left/right +/-24). The hood follows the distance
 *           (MIN_POS at the closest shot -> MAX_POS at the farthest, from the Shooter fit) and the
 *           matching flywheel RPM is shown, so you can check both curves.
 */
@Config
@Configurable
@TeleOp(name = "Tune: Hood", group = "Tuning")
public class HoodTuner extends OpMode {
    public static double START_POS = 0.30;
    public static double TEST_DISTANCE_IN = 60;

    private List<LynxModule> hubs;
    private Hood hood;
    private Telemetry tel;
    private boolean tableMode = false;
    private double pos;

    @Override
    public void init() {
        tel = Tel.create(telemetry);
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule h : hubs) h.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        hood = new Hood(hardwareMap);
        pos = START_POS;
        tel.addLine("TRIANGLE: MANUAL / TABLE.  dpad: adjust.");
        tel.update();
    }

    @Override
    public void loop() {
        for (LynxModule h : hubs) h.clearBulkCache();
        if (gamepad1.triangleWasPressed()) tableMode = !tableMode;

        if (tableMode) {
            if (gamepad1.dpadUpWasPressed()) TEST_DISTANCE_IN += 6;
            if (gamepad1.dpadDownWasPressed()) TEST_DISTANCE_IN -= 6;
            if (gamepad1.dpadRightWasPressed()) TEST_DISTANCE_IN += 24;
            if (gamepad1.dpadLeftWasPressed()) TEST_DISTANCE_IN -= 24;
            TEST_DISTANCE_IN = Math.max(0, TEST_DISTANCE_IN);
            hood.setFromDistance(TEST_DISTANCE_IN, 0);
        } else {
            if (gamepad1.dpadUpWasPressed()) pos += 0.01;
            if (gamepad1.dpadDownWasPressed()) pos -= 0.01;
            if (gamepad1.dpadRightWasPressed()) pos += 0.05;
            if (gamepad1.dpadLeftWasPressed()) pos -= 0.05;
            pos = Math.max(0, Math.min(1, pos));
            hood.setPosition(pos);
        }
        hood.update();

        tel.addData("mode", tableMode ? "TABLE (follows distance)" : "MANUAL");
        if (tableMode) {
            tel.addData("test distance (in)", TEST_DISTANCE_IN);
            tel.addData("fit RPM at this distance", Shooter.rpmForDistance(TEST_DISTANCE_IN));
            tel.addData("closest / farthest shot (in)", String.format("%.0f / %.0f",
                    Shooter.distanceForRpm(Shooter.MIN_SHOT_RPM), Shooter.distanceForRpm(Shooter.MAX_SHOT_RPM)));
        }
        hood.addTelemetry(tel);
        tel.addData("limits", String.format("[%.2f, %.2f]", Hood.MIN_POS, Hood.MAX_POS));
        tel.update();
    }
}
