package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldView;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.util.Tel;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Records (distance, flywheel RPM, hood position) shots to check or refit the Shooter line
 * (rpm = RPM_SLOPE * d + RPM_INTERCEPT, d in inches). Turret auto-aims from the Pinpoint at our UP cell.
 *
 *   1. Drive to a spot (the distance to the hive is shown), turn the flywheel on, and shoot.
 *   2. Adjust RPM (dpad up/down +/-50) and hood (dpad left/right +/-0.01) until the shot goes in.
 *   3. Press SQUARE to record (distance, rpm, hood). Repeat at 5-7 distances from close to far.
 *   4. Fit a line to the printed (distance in, rpm) pairs and put slope/intercept into Shooter.RPM_SLOPE /
 *      RPM_INTERCEPT. The hood is linear MIN_POS -> MAX_POS over the same span. CIRCLE removes the last record.
 *
 * gamepad1 (PS5): left stick drive (robot-centric), right stick X rotate
 *   CROSS flywheel on/off      R2 (hold) feed balls (both intake motors) - only when the flywheel is ready
 *   L2 (hold) intake           L1 (hold) reverse
 *   dpad up/down  RPM +/-50    dpad left/right  hood -/+0.01      TRIANGLE  alliance RED/BLUE
 *   SQUARE record   CIRCLE undo last   SHARE reset pose to the alliance start pose
 *   OPTIONS the hive tipped: aim at the other cell
 */
@Config
@Configurable
@TeleOp(name = "Tune: Shot Table", group = "Tuning")
public class ShotTableTuner extends OpMode {
    public static double START_RPM = 2350;
    public static double START_HOOD = 0.40;
    public static double DRIVE_SCALE = 0.5;

    private Robot robot;
    private Drivetrain drive;
    private PinpointLocalizer localizer;
    private Telemetry tel;
    private double rpm, hoodPos;
    private Alliance alliance = PoseStorage.alliance;
    private final List<double[]> records = new ArrayList<>();

    @Override
    public void init() {
        tel = Tel.create(telemetry);
        robot = new Robot(hardwareMap, alliance);
        drive = new Drivetrain(hardwareMap);
        localizer = Constants.createLocalizer(hardwareMap);
        localizer.setPose(FieldConfig.startPose(alliance));
        FieldView.init();
        rpm = START_RPM;
        hoodPos = START_HOOD;
        robot.autoAim = true;
    }

    @Override
    public void init_loop() {
        robot.clearBulkCache();
        localizer.update();
        robot.initLoop(localizer.pose());
        tel.addLine("Turret homing. START when ready.");
        tel.update();
    }

    @Override
    public void loop() {
        robot.clearBulkCache();
        localizer.update();
        Pose pose = localizer.pose();

        if (gamepad1.triangleWasPressed()) {
            alliance = alliance.other();
            robot.setAlliance(alliance);
        }
        if (gamepad1.shareWasPressed()) localizer.setPose(FieldConfig.startPose(alliance));
        if (gamepad1.optionsWasPressed()) robot.aimer.toggleUpCell();
        if (gamepad1.crossWasPressed()) robot.shooterOn = !robot.shooterOn;
        if (gamepad1.dpadUpWasPressed()) rpm += 50;
        if (gamepad1.dpadDownWasPressed()) rpm = Math.max(0, rpm - 50);
        if (gamepad1.dpadRightWasPressed()) hoodPos = Math.min(1, hoodPos + 0.01);
        if (gamepad1.dpadLeftWasPressed()) hoodPos = Math.max(0, hoodPos - 0.01);

        drive.driveRobotCentric(gamepad1.left_stick_x * DRIVE_SCALE, -gamepad1.left_stick_y * DRIVE_SCALE,
                gamepad1.right_stick_x * DRIVE_SCALE);

        robot.fixedRpm = rpm;
        robot.fixedHoodPos = hoodPos;
        robot.shootRequested = gamepad1.right_trigger > 0.1;
        if (gamepad1.left_bumper) robot.intakeRequest = Intake.State.OUTTAKE;
        else if (gamepad1.left_trigger > 0.1) robot.intakeRequest = Intake.State.INTAKE;
        else robot.intakeRequest = Intake.State.OFF;
        robot.update(pose);

        double dist = robot.aimer.getDistanceIn();
        if (gamepad1.squareWasPressed() && !Double.isNaN(dist)) records.add(new double[]{dist, rpm, hoodPos});
        if (gamepad1.circleWasPressed() && !records.isEmpty()) records.remove(records.size() - 1);

        tel.addData("alliance", alliance);
        tel.addData("target", robot.aimer.getTargetName());
        tel.addData("distance to target (in)", dist);
        tel.addData("fit says RPM / hood", String.format(Locale.US, "%.0f / %.2f",
                Shooter.rpmForDistance(dist), Hood.positionForDistance(dist)));
        tel.addData("test RPM", rpm);
        tel.addData("test hood", hoodPos);
        tel.addData("ready to shoot", robot.isReadyToShoot());
        if (robot.turret.isClamped()) tel.addLine(">> hive in the turret dead zone - rotate the robot <<");
        tel.addData("records", records.size());
        printRecords();
        robot.addTelemetry(tel);
        FieldView.draw(pose, robot.turret.getAngleDeg(), robot.aimer.getTarget());
        tel.update();
    }

    private void printRecords() {
        if (records.isEmpty()) return;
        List<double[]> sorted = new ArrayList<>(records);
        sorted.sort((a, b) -> Double.compare(a[0], b[0]));
        tel.addLine("d (in), rpm, hood:");
        for (double[] rec : sorted) {
            tel.addLine(String.format(Locale.US, "  %.1f, %.0f, %.2f", rec[0], rec[1], rec[2]));
        }
    }

    @Override
    public void stop() {
        drive.stop();
        robot.stop();
    }
}
