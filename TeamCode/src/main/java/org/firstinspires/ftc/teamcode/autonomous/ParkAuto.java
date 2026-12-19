package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldView;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.util.Tel;

/**
 * Park autos (RED PARK / BLUE PARK): start at a fixed spot, drive STRAIGHT forward or backward on the
 * drive-motor ENCODERS only (no strafe, no turn), stop. The Pinpoint tracks the pose so the matching
 * PARK TELEOP continues from where the robot parked.
 */
@Config
@Configurable
public abstract class ParkAuto extends LinearOpMode {
    public static double MOVE_POWER = 0.4;
    public static double MOVE_TIMEOUT_SEC = 4.0;
    // Encoder scale (same as BroncoBotAutoBase): goBILDA 312 RPM motor (537.7 ticks/rev), 104 mm wheel.
    public static double DRIVE_TICKS_PER_REV = 537.7;   // TODO(verify) motor
    public static double WHEEL_DIAMETER_IN = 4.09;      // TODO(verify) wheel

    protected abstract Alliance alliance();
    protected abstract Pose startPose();
    /** Inches to drive: + = forward (intake first), - = backward. */
    protected abstract double moveIn();

    @Override
    public void runOpMode() {
        Telemetry tel = Tel.create(telemetry);
        PoseStorage.alliance = alliance();
        PoseStorage.pose = null;
        PoseStorage.poseFromAuto = false;
        FieldView.init();

        DcMotor[] all = {
                motor(RobotConfig.FRONT_LEFT, Drivetrain.FRONT_LEFT_DIR),
                motor(RobotConfig.BACK_LEFT, Drivetrain.BACK_LEFT_DIR),
                motor(RobotConfig.FRONT_RIGHT, Drivetrain.FRONT_RIGHT_DIR),
                motor(RobotConfig.BACK_RIGHT, Drivetrain.BACK_RIGHT_DIR) };
        PinpointLocalizer localizer = Constants.createLocalizer(hardwareMap);
        Pose start = startPose();
        localizer.setPose(start);
        Robot robot = new Robot(hardwareMap, alliance()); // only so the turret/hood home during INIT
        robot.autoAim = false;
        robot.arm.stow();

        while (opModeInInit()) {
            robot.clearBulkCache();
            localizer.update();
            robot.initLoop(localizer.pose());
            Pose p = localizer.pose();
            tel.addData("Start", "x %.1f  y %.1f  h %.0f",
                    start.x(), start.y(), Math.toDegrees(start.heading()));
            tel.addData("Pinpoint", "x %.1f  y %.1f  h %.0f", p.x(), p.y(), Math.toDegrees(p.heading()));
            tel.addLine("Plan: drive " + (moveIn() >= 0 ? "FORWARD " : "BACKWARD ") + Math.abs(moveIn()) + " in, then stop");
            FieldView.draw(p, robot.turret.getAngleDeg(), robot.aimer.getTarget());
            tel.update();
        }
        if (isStopRequested()) {
            robot.stop();
            return;
        }

        int ticks = (int) Math.round(moveIn() * DRIVE_TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_IN));
        for (DcMotor m : all) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setTargetPosition(ticks);
            m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            m.setPower(MOVE_POWER);
        }
        ElapsedTime timer = new ElapsedTime();
        boolean moving = true;

        while (opModeIsActive()) {
            robot.clearBulkCache();
            localizer.update();
            Pose p = localizer.pose();

            if (moving) {
                boolean busy = false;
                for (DcMotor m : all) busy |= m.isBusy();
                if ((!busy && timer.seconds() > 0.2) || timer.seconds() > MOVE_TIMEOUT_SEC) {
                    for (DcMotor m : all) m.setPower(0);
                    moving = false;
                }
            }
            robot.update(p); // turret holds HOME, flywheel/intake off
            PoseStorage.pose = p;
            PoseStorage.poseFromAuto = true;

            tel.addData("step", moving ? "DRIVING" : "PARKED");
            tel.addData("pose", "x %.1f  y %.1f  h %.0f", p.x(), p.y(), Math.toDegrees(p.heading()));
            tel.addData("drive encoders", "FL %d  BL %d  FR %d  BR %d  (target %d)",
                    all[0].getCurrentPosition(), all[1].getCurrentPosition(),
                    all[2].getCurrentPosition(), all[3].getCurrentPosition(), ticks);
            FieldView.draw(p, robot.turret.getAngleDeg(), robot.aimer.getTarget());
            tel.update();
        }
        for (DcMotor m : all) m.setPower(0);
        robot.stop();
    }

    private DcMotor motor(String name, DcMotorSimple.Direction dir) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(dir);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }
}
