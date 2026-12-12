package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldView;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.util.Tel;

/**
 * Simple auto, one OpMode for both alliances:
 *   1. SHOOT the preloaded balls from the start spot (turret auto-aims at our up cell).
 *   2. MOVE 1 ft TOWARD THE HIVE (the robot starts with its back to the hive, so this drives backwards).
 *   3. SPIN in place at full speed for SPIN_SEC, then stop.
 *
 * DRIVE: plain drive-motor ENCODERS (RUN_TO_POSITION), no Pedro / Pinpoint path following.
 * The robot doesn't move while shooting, so the turret aims from the fixed start pose.
 * After the spin the pose is unknown, so TeleOp starts from the start pose (not this auto's pose).
 *
 * INIT: gamepad1 CIRCLE = RED, SQUARE = BLUE (default: the alliance of the last OpMode, else RED).
 * Place the robot on that alliance's start spot (FieldConfig) before pressing START.
 */
@Config
@Configurable
@Autonomous(name = "Auto - Shoot, Move 1ft, Spin", group = "Competition")
public class ShootAndSpinAuto extends LinearOpMode {
    public static double SHOOT_TIME_SEC = 4.0;   // time allowed for spin-up + firing all preloads
    public static double AIM_TIMEOUT_SEC = 2.0;  // fire anyway (flywheel ready) if the turret hasn't locked by then
    public static double MOVE_IN = 12;           // distance toward the hive
    public static double MOVE_POWER = 0.4;
    public static double MOVE_TIMEOUT_SEC = 3.0;
    // Encoder scale (same as BroncoBotAutoBase): goBILDA 312 RPM motor (537.7 ticks/rev), 104 mm wheel.
    public static double DRIVE_TICKS_PER_REV = 537.7;   // TODO(verify) motor
    public static double WHEEL_DIAMETER_IN = 4.09;      // TODO(verify) wheel
    public static double SPIN_POWER = 1.0;       // full speed; + = clockwise, negative spins the other way
    public static double SPIN_SEC = 10.0;

    private enum Step { SHOOT, MOVE, SPIN, DONE }

    @Override
    public void runOpMode() {
        Telemetry tel = Tel.create(telemetry);
        Alliance alliance = PoseStorage.alliance != null ? PoseStorage.alliance : Alliance.RED;
        PoseStorage.pose = null;
        PoseStorage.poseFromAuto = false;
        FieldView.init();

        DcMotor[] left = { motor(RobotConfig.FRONT_LEFT, Drivetrain.FRONT_LEFT_DIR), motor(RobotConfig.BACK_LEFT, Drivetrain.BACK_LEFT_DIR) };
        DcMotor[] right = { motor(RobotConfig.FRONT_RIGHT, Drivetrain.FRONT_RIGHT_DIR), motor(RobotConfig.BACK_RIGHT, Drivetrain.BACK_RIGHT_DIR) };
        DcMotor[] all = { left[0], left[1], right[0], right[1] };
        Robot robot = new Robot(hardwareMap, alliance);
        robot.autoAim = true;
        robot.arm.stow();

        while (opModeInInit()) {
            if (gamepad1.circleWasPressed()) alliance = Alliance.RED;
            if (gamepad1.squareWasPressed()) alliance = Alliance.BLUE;
            if (alliance != robot.getAlliance()) {
                robot.setAlliance(alliance);
                robot.aimer.forget();
            }
            robot.clearBulkCache();
            Pose p = FieldConfig.startPose(alliance);
            robot.initLoop(p);

            tel.addData("Alliance", "%s   (gamepad1 CIRCLE = RED, SQUARE = BLUE)", alliance);
            tel.addData("Start pose", "x %.1f  y %.1f  h %.0f", p.x(), p.y(), Math.toDegrees(p.heading()));
            tel.addData("Aiming at", robot.aimer.getTargetName());
            tel.addLine("Plan: shoot preloads -> 1 ft toward hive -> spin " + SPIN_SEC + " s");
            FieldView.draw(p, robot.turret.getAngleDeg(), robot.aimer.getTarget());
            tel.update();
        }
        if (isStopRequested()) {
            robot.stop();
            return;
        }
        PoseStorage.alliance = alliance;
        Pose startPose = FieldConfig.startPose(alliance);

        Step step = Step.SHOOT;
        ElapsedTime timer = new ElapsedTime();
        robot.shooterOn = true;

        while (opModeIsActive() && step != Step.DONE) {
            robot.clearBulkCache();
            Pose pose = startPose; // aiming only matters while shooting, and the robot is still then

            switch (step) {
                case SHOOT:
                    robot.shootRequested = true;
                    robot.forceFeed = !robot.isReadyToShoot() && timer.seconds() > AIM_TIMEOUT_SEC
                            && robot.shooter.isReady();
                    if (timer.seconds() > SHOOT_TIME_SEC) {
                        robot.shootRequested = false;
                        robot.forceFeed = false;
                        robot.shooterOn = false;
                        // the back of the robot faces the hive: "toward the hive" = straight backwards
                        int ticks = (int) Math.round(-MOVE_IN * DRIVE_TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_IN));
                        for (DcMotor m : all) {
                            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                            m.setTargetPosition(ticks);
                            m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                            m.setPower(MOVE_POWER);
                        }
                        step = Step.MOVE;
                        timer.reset();
                    }
                    break;

                case MOVE:
                    boolean busy = false;
                    for (DcMotor m : all) busy |= m.isBusy();
                    if ((!busy && timer.seconds() > 0.2) || timer.seconds() > MOVE_TIMEOUT_SEC) { // 0.2 s: let RUN_TO_POSITION start
                        // turret home and auto-aim off so it doesn't chase the hive while spinning
                        robot.autoAim = false;
                        robot.manualTurretDeg = Turret.HOME_DEG;
                        for (DcMotor m : all) m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                        setSpin(left, right, SPIN_POWER);
                        step = Step.SPIN;
                        timer.reset();
                    }
                    break;

                case SPIN:
                    setSpin(left, right, SPIN_POWER);
                    if (timer.seconds() > SPIN_SEC) {
                        setSpin(left, right, 0);
                        step = Step.DONE;
                    }
                    break;

                default:
                    break;
            }

            robot.update(pose);

            tel.addData("step", step);
            tel.addData("time in step", "%.1f s", timer.seconds());
            tel.addData("drive encoders", "FL %d  BL %d  FR %d  BR %d",
                    all[0].getCurrentPosition(), all[1].getCurrentPosition(),
                    all[2].getCurrentPosition(), all[3].getCurrentPosition());
            robot.addTelemetry(tel);
            FieldView.draw(pose, robot.turret.getAngleDeg(), robot.aimer.getTarget());
            tel.update();
        }

        // Stay stopped until the period ends.
        setSpin(left, right, 0);
        while (opModeIsActive()) {
            robot.clearBulkCache();
            robot.update(startPose);
        }
        setSpin(left, right, 0);
        robot.stop();
    }

    private DcMotor motor(String name, com.qualcomm.robotcore.hardware.DcMotorSimple.Direction dir) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(dir);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }

    /** + power = left side forward, right side backward (clockwise seen from above). */
    private static void setSpin(DcMotor[] left, DcMotor[] right, double power) {
        for (DcMotor m : left) m.setPower(power);
        for (DcMotor m : right) m.setPower(-power);
    }
}
