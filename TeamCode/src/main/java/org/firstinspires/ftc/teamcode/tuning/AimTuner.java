package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.aim.TurretAimer;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldView;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.util.Tel;

import java.util.List;

/**
 * Pinpoint + auto-aim check (no shooting). Open the Panels Field tab to watch the robot (blue), the
 * turret direction (green) and the target cell. Put the robot on its alliance start spot (FieldConfig),
 * press INIT (the turret homes to directly back), START, then drive it around (or push it by hand):
 *   - the blue robot on the Panels field moves exactly like the real one (Pinpoint check)
 *   - the target is our alliance's UP cell (OPTIONS = the hive tipped, switch cell)
 *   - the turret keeps pointing at that hive while driving and spinning (look along the shooter)
 *   - the turret parks at its limit (never crossing the front dead zone) when the hive is in front
 *   - the hood follows the distance
 * Tune TurretAimer.TURRET_X_IN / Y_IN / AIM_OFFSET_DEG, FieldConfig hive positions and Turret.LEAD_SEC
 * in Panels until it points exactly at the hive from several spots.
 *
 * gamepad1 (PS5): left stick drive (robot-centric), right stick X rotate
 *   SQUARE = BLUE, CIRCLE = RED, CROSS = turret auto-aim on/off (starts ON)
 *   SHARE = reset the Pinpoint pose to the alliance start pose (robot must be on its start spot)
 *   OPTIONS = switch the target to our hive's other cell
 */
@Config
@Configurable
@TeleOp(name = "Tune: Aim (Pinpoint)", group = "Tuning")
public class AimTuner extends OpMode {
    public static double DRIVE_SCALE = 0.5;

    private List<LynxModule> hubs;
    private PinpointLocalizer localizer;
    private Turret turret;
    private Hood hood;
    private Drivetrain drive;
    private Telemetry tel;
    private final TurretAimer aimer = new TurretAimer();
    private Alliance alliance = PoseStorage.alliance;
    private boolean aimOn = true;

    @Override
    public void init() {
        tel = Tel.create(telemetry);
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule h : hubs) h.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        localizer = Constants.createLocalizer(hardwareMap);
        localizer.setPose(FieldConfig.startPose(alliance));
        FieldView.init();
        turret = new Turret(hardwareMap);
        hood = new Hood(hardwareMap);
        drive = new Drivetrain(hardwareMap);
    }

    @Override
    public void init_loop() {
        for (LynxModule h : hubs) h.clearBulkCache();
        localizer.update();
        turret.setTargetDeg(Turret.HOME_DEG);
        turret.update();
        hood.update();
        if (gamepad1.squareWasPressed()) { alliance = Alliance.BLUE; aimer.forget(); localizer.setPose(FieldConfig.startPose(alliance)); }
        if (gamepad1.circleWasPressed()) { alliance = Alliance.RED; aimer.forget(); localizer.setPose(FieldConfig.startPose(alliance)); }
        if (gamepad1.shareWasPressed()) localizer.setPose(FieldConfig.startPose(alliance));
        Pose p = localizer.pose();
        tel.addLine("Turret homing to directly back. Put the robot on its start spot:");
        tel.addData("alliance (SQUARE blue / CIRCLE red)", alliance);
        tel.addData("start pose", "x %.1f  y %.1f  h %.0f", p.x(), p.y(), Math.toDegrees(p.heading()));
        FieldView.draw(p, turret.getAngleDeg(), null);
        tel.update();
    }

    @Override
    public void loop() {
        for (LynxModule h : hubs) h.clearBulkCache();
        localizer.update();
        Pose pose = localizer.pose();

        if (gamepad1.squareWasPressed()) { alliance = Alliance.BLUE; aimer.forget(); }
        if (gamepad1.circleWasPressed()) { alliance = Alliance.RED; aimer.forget(); }
        if (gamepad1.crossWasPressed()) aimOn = !aimOn;
        if (gamepad1.shareWasPressed()) localizer.setPose(FieldConfig.startPose(alliance));
        if (gamepad1.optionsWasPressed()) aimer.toggleUpCell();

        drive.driveRobotCentric(gamepad1.left_stick_x * DRIVE_SCALE, -gamepad1.left_stick_y * DRIVE_SCALE,
                gamepad1.right_stick_x * DRIVE_SCALE);

        aimer.update(pose, alliance);
        if (aimOn) {
            turret.setTargetDeg(aimer.getDesiredTurretDeg());
            turret.setFeedforwardDegPerSec(aimer.getFeedforwardDegPerSec());
        } else {
            turret.setTargetDeg(Turret.HOME_DEG);
            turret.setFeedforwardDegPerSec(0);
        }
        turret.update();
        hood.setFromDistance(aimer.getDistanceIn(), 0);
        hood.update();

        tel.addData("alliance", alliance);
        tel.addData("auto-aim", aimOn ? "ON" : "OFF (turret holds home)");
        if (!FieldConfig.HIVES_MEASURED) tel.addLine("!! Hive cell positions are from the manual drawings - check them !!");
        tel.addData("pose", "x %.1f y %.1f h %.1f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        tel.addData("pose/x", pose.x());
        tel.addData("pose/y", pose.y());
        tel.addData("pose/headingDeg", Math.toDegrees(pose.heading()));
        if (turret.isClamped()) tel.addLine(">> hive is in the dead zone: turret parked at its limit <<");
        aimer.addTelemetry(tel);
        turret.addTelemetry(tel);
        hood.addTelemetry(tel);
        FieldView.draw(pose, turret.getAngleDeg(), aimer.getTarget());
        tel.update();
    }

    @Override
    public void stop() {
        drive.stop();
    }
}
