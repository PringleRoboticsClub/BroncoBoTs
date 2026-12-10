package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.util.Tel;

import java.util.List;

/**
 * Two-motor intake test: powers, current draw and stall protection. There is no gate, so the
 * speed of the transfer motor while intaking is what keeps balls out of the turret.
 *
 * FIND THE SLOW TRANSFER SPEED (Intake.TRANSFER_INTAKE_POWER)
 *   Hold L2 (INTAKE) and feed balls in. Raise/lower the transfer power with dpad up/down (+/-0.05)
 *   until balls reach the top of the funnel but do NOT enter the turret. Re-test with 2-3 balls in a row.
 * FIND THE STALL THRESHOLDS (Intake.FRONT_STALL_AMPS / TRANSFER_STALL_AMPS)
 *   Watch frontAmps / transferAmps (graph them in Panels) while running normally: note the peak.
 *   Then jam a ball by hand: note the current. Put the threshold between the two. The motor stops after
 *   the current stays above it for STALL_TIME_SEC; release and press again to restart.
 *
 * gamepad1 (PS5):
 *   L2 (hold)  INTAKE state (front full, transfer limited)    R2 (hold)  FEED state (both)
 *   L1 (hold)  OUTTAKE (both reversed)
 *   CROSS (hold) MANUAL: front = MANUAL_FRONT, transfer = MANUAL_TRANSFER (editable in Panels)
 *   dpad up/down  TRANSFER_INTAKE_POWER +/-0.05      dpad left/right  FRONT_STALL_AMPS/TRANSFER_STALL_AMPS -/+0.5
 *   SHARE  reset the peak-current readings
 */
@Config
@Configurable
@TeleOp(name = "Tune: Intake", group = "Tuning")
public class IntakeTuner extends OpMode {
    public static double MANUAL_FRONT = 0.5;
    public static double MANUAL_TRANSFER = 0.3;

    private List<LynxModule> hubs;
    private Intake intake;
    private Telemetry tel;
    private double peakFront = 0, peakTransfer = 0;

    @Override
    public void init() {
        tel = Tel.create(telemetry);
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule h : hubs) h.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        intake = new Intake(hardwareMap);
        tel.addLine("L2 intake | R2 feed | L1 outtake | CROSS manual | dpad U/D transfer power | dpad L/R stall amps");
        tel.update();
    }

    @Override
    public void loop() {
        for (LynxModule h : hubs) h.clearBulkCache();

        if (gamepad1.dpadUpWasPressed()) Intake.TRANSFER_INTAKE_POWER = Math.min(1, Intake.TRANSFER_INTAKE_POWER + 0.05);
        if (gamepad1.dpadDownWasPressed()) Intake.TRANSFER_INTAKE_POWER = Math.max(0, Intake.TRANSFER_INTAKE_POWER - 0.05);
        if (gamepad1.dpadRightWasPressed()) { Intake.FRONT_STALL_AMPS += 0.5; Intake.TRANSFER_STALL_AMPS += 0.5; }
        if (gamepad1.dpadLeftWasPressed()) { Intake.FRONT_STALL_AMPS -= 0.5; Intake.TRANSFER_STALL_AMPS -= 0.5; }
        if (gamepad1.shareWasPressed()) { peakFront = 0; peakTransfer = 0; }

        if (gamepad1.left_bumper) intake.set(Intake.State.OUTTAKE);
        else if (gamepad1.right_trigger > 0.1) intake.set(Intake.State.FEED);
        else if (gamepad1.left_trigger > 0.1) intake.set(Intake.State.INTAKE);
        else if (gamepad1.cross) intake.setManual(MANUAL_FRONT, MANUAL_TRANSFER);
        else intake.set(Intake.State.OFF);
        intake.update();

        peakFront = Math.max(peakFront, intake.getFrontAmps());
        peakTransfer = Math.max(peakTransfer, intake.getTransferAmps());

        tel.addData("TRANSFER_INTAKE_POWER", Intake.TRANSFER_INTAKE_POWER);
        tel.addData("stall thresholds (front / transfer)", String.format("%.1f / %.1f A", Intake.FRONT_STALL_AMPS, Intake.TRANSFER_STALL_AMPS));
        tel.addData("peak front amps", peakFront);
        tel.addData("peak transfer amps", peakTransfer);
        intake.addTelemetry(tel);
        tel.update();
    }

    @Override
    public void stop() {
        intake.set(Intake.State.OFF);
        intake.update();
    }
}
