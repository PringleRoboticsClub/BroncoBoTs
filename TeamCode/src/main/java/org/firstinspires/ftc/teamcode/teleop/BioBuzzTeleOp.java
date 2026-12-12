package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldView;
import org.firstinspires.ftc.teamcode.util.MathUtil;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.util.Tel;

/**
 * BIOBUZZ driver-controlled period. Use {@link RedTeleOp} / {@link BlueTeleOp}.
 *
 * Both drivers use Sony PS5 (DualSense) controllers. The PS button is not used.
 *
 * The turret aims itself from the Pinpoint pose at the UP cell of our alliance's hive (the hive is in
 * the centre of the field; each TIP swaps which cell is up - tell the robot with gamepad 2 OPTIONS).
 * The shooter fires out the BACK of the robot; the intake is at the front.
 *
 * WHERE THE ROBOT THINKS IT IS (Pinpoint pose, shown live on the Panels Field tab):
 *   - INIT after our Auto: continues from where Auto ended.
 *   - otherwise: the alliance START pose (FieldConfig) - so put the robot on its start spot before INIT.
 *   - re-sync any time: put the robot on its start spot and press SHARE (INIT) / hold SHARE 1 s (running).
 *
 * GAMEPAD 1 (driver)
 *   left stick           field-centric translate       right stick X   rotate
 *   OPTIONS (hold 0.75s) reset field-forward heading (drive only)
 *
 * EITHER gamepad - intake + shoot:
 *   L2 (hold)   INTAKE: front intake full speed, transfer motor limited so balls stay out of the turret
 *   L1 (hold)   REVERSE: both intake motors backwards (clears jams)
 *   R2 (hold)   SHOOT: spins the flywheel up (and keeps it on), then runs BOTH intake motors once the
 *               flywheel is at speed and the turret is on target
 *   (a stalled intake motor stops itself after ~0.2 s of high current; release and press again)
 *
 * GAMEPAD 2 (operator)
 *   CROSS                flywheel on/off               TRIANGLE        auto-aim on/off
 *   SQUARE               arm deploy/stow               CIRCLE (hold)   force feed (ignores readiness)
 *   right stick X        auto-aim ON: trim aim  /  auto-aim OFF: rotate turret manually
 *   left stick Y         hood trim (up = more hood position); the hood holds HOOD_FIXED_POS for now
 *   dpad up/down         flywheel RPM trim +/-50       dpad left       clear all trims
 *   SHARE (hold 1s)      reset the Pinpoint pose to this alliance's start pose (robot must be at its
 *                        start spot, facing the start heading). During INIT a single press does it.
 *   OPTIONS              the hive TIPPED: aim at our hive's other cell (also works during INIT)
 *
 * CONTROLLER FEEDBACK (both controllers)
 *   lightbar: alliance colour = flywheel off, amber = spinning up / aiming, green = READY (a shot will
 *             release), magenta = turret parked at its wiring limit, white = intake motor stalled
 *   rumble:   one blip when ready to shoot, three when an intake motor stalls
 */
@Config
@Configurable
public abstract class BioBuzzTeleOp extends OpMode {
    public static double MANUAL_TURRET_DEG_PER_SEC = 120;
    public static double TRIM_DEG_PER_SEC = 10;
    public static double HOOD_TRIM_PER_SEC = 0.15;
    // Hood does NOT follow distance for now: it holds HOOD_FIXED_POS (+ the gamepad2 left-stick trim).
    // Set HOOD_FOLLOWS_DISTANCE = true (Panels) to go back to the distance fit.
    public static boolean HOOD_FOLLOWS_DISTANCE = false;
    public static double HOOD_FIXED_POS = 0.30;
    public static double RPM_TRIM_STEP = 50;
    public static double LONG_PRESS_SEC = 0.75;
    public static double POSE_RESET_HOLD_SEC = 1.0;

    protected abstract Alliance alliance();

    /** Where the robot starts (and where SHARE resets the pose to). Override for other start spots. */
    protected Pose startPose() {
        return FieldConfig.startPose(alliance());
    }

    private Robot robot;
    private Drivetrain drive;
    private PinpointLocalizer localizer;
    private Telemetry tel;

    private double optionsPressedAt = -1;
    private boolean yawResetLatched = false;
    private double sharePressedAt = -1;
    private boolean poseResetLatched = false;
    private double lastTime = 0;
    private Feedback lastFeedback = null;
    private boolean wasReady = false;
    private String poseSource = "";

    private enum Feedback { IDLE, BUSY, READY, AT_LIMIT, STALLED }

    @Override
    public void init() {
        tel = Tel.create(telemetry);
        PoseStorage.alliance = alliance();

        robot = new Robot(hardwareMap, alliance());
        drive = new Drivetrain(hardwareMap);
        localizer = Constants.createLocalizer(hardwareMap);
        // Field coordinates: continue from where OUR Auto ended, otherwise from the alliance start pose.
        if (PoseStorage.poseFromAuto && PoseStorage.pose != null) {
            localizer.setPose(PoseStorage.pose);
            poseSource = "from Auto";
        } else {
            localizer.setPose(startPose());
            poseSource = "START pose - robot must be on its start spot";
        }
        PoseStorage.poseFromAuto = false; // used once
        FieldView.init();

        updateControllerFeedback();
        tel.addData("Alliance", alliance());
        tel.addData("Pose", poseSource);
        addSetupWarnings();
        tel.update();
    }

    @Override
    public void init_loop() {
        robot.clearBulkCache();
        localizer.update();
        if (gamepad1.shareWasPressed() || gamepad2.shareWasPressed()) {
            localizer.setPose(startPose());
            poseSource = "START pose (reset with SHARE)";
            gamepad1.rumble(200);
            gamepad2.rumble(200);
        }
        if (gamepad2.optionsWasPressed()) robot.aimer.toggleUpCell();
        robot.fixedHoodPos = HOOD_FOLLOWS_DISTANCE ? -1 : HOOD_FIXED_POS;
        robot.initLoop(localizer.pose()); // turret homes to directly back
        Pose p = localizer.pose();
        tel.addData("Alliance", alliance());
        tel.addData("Pose", poseSource);
        tel.addData("pose", "x %.1f  y %.1f  h %.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
        tel.addLine("SHARE = robot is on its start spot (reset pose)   GP2 OPTIONS = switch up cell");
        tel.addData("Aiming at", robot.aimer.getTargetName());
        tel.addData("Turret (homing to back)", "%.0f deg", robot.turret.getAngleDeg());
        addSetupWarnings();
        FieldView.draw(p, robot.turret.getAngleDeg(), robot.aimer.getTarget());
        tel.update();
    }

    @Override
    public void start() {
        lastTime = getRuntime();
        robot.shooterOn = false;
        robot.autoAim = true;
    }

    @Override
    public void loop() {
        double now = getRuntime();
        double dt = Math.max(1e-3, now - lastTime);
        lastTime = now;

        robot.clearBulkCache();
        localizer.update();
        Pose pose = localizer.pose();
        robot.fixedHoodPos = HOOD_FOLLOWS_DISTANCE ? -1 : HOOD_FIXED_POS;

        // ---------------- driver ----------------
        handleYawReset(now);
        drive.driveFieldCentric(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);

        // ---------------- either gamepad: intake + shoot ----------------
        boolean reverse = gamepad1.left_bumper || gamepad2.left_bumper;
        boolean intakeHeld = gamepad1.left_trigger > 0.1 || gamepad2.left_trigger > 0.1;
        boolean shootHeld = gamepad1.right_trigger > 0.1 || gamepad2.right_trigger > 0.1;
        if (reverse) robot.intakeRequest = Intake.State.OUTTAKE;
        else if (intakeHeld) robot.intakeRequest = Intake.State.INTAKE;
        else robot.intakeRequest = Intake.State.OFF;
        robot.shootRequested = shootHeld;
        if (shootHeld) robot.shooterOn = true; // shooting always spins the flywheel up; CROSS turns it off

        // ---------------- operator ----------------
        if (gamepad2.crossWasPressed()) robot.shooterOn = !robot.shooterOn;
        if (gamepad2.triangleWasPressed()) {
            robot.autoAim = !robot.autoAim;
            robot.manualTurretDeg = robot.turret.getAngleDeg(); // no jump when switching to manual
        }
        if (gamepad2.squareWasPressed()) robot.arm.toggle();
        if (gamepad2.optionsWasPressed()) {
            robot.aimer.toggleUpCell(); // the hive tipped
            gamepad2.rumbleBlips(2);
        }
        robot.forceFeed = gamepad2.circle;

        double stick = deadband(gamepad2.right_stick_x);
        if (robot.autoAim) {
            robot.aimTrimDeg = MathUtil.clamp(robot.aimTrimDeg - stick * TRIM_DEG_PER_SEC * dt, -20, 20);
        } else {
            robot.manualTurretDeg = MathUtil.clamp(
                    robot.manualTurretDeg - stick * MANUAL_TURRET_DEG_PER_SEC * dt, Turret.minDeg(), Turret.maxDeg());
        }
        robot.hoodTrim = MathUtil.clamp(robot.hoodTrim - deadband(gamepad2.left_stick_y) * HOOD_TRIM_PER_SEC * dt, -0.3, 0.3);

        if (gamepad2.dpadUpWasPressed()) Shooter.RPM_OFFSET += RPM_TRIM_STEP;
        if (gamepad2.dpadDownWasPressed()) Shooter.RPM_OFFSET -= RPM_TRIM_STEP;
        if (gamepad2.dpadLeftWasPressed()) {
            Shooter.RPM_OFFSET = 0;
            robot.aimTrimDeg = 0;
            robot.hoodTrim = 0;
        }
        handlePoseReset(now);

        robot.update(pose);
        PoseStorage.pose = pose;
        if (robot.intake.consumeStallEvent()) {
            gamepad1.rumbleBlips(3);
            gamepad2.rumbleBlips(3);
        }
        updateControllerFeedback();

        // ---------------- telemetry ----------------
        tel.addData("SHOOTER", robot.shooterOn ? (robot.shooter.isReady() ? "READY" : "spinning up") : "off");
        tel.addData("AIM", robot.autoAim ? "AUTO -> " + robot.aimer.getTargetName() : "MANUAL");
        if (robot.turret.isClamped()) tel.addLine(">> TURRET AT WIRING LIMIT - rotate the robot so the hive is behind you <<");
        if (robot.intake.isStalled()) tel.addLine(">> INTAKE STALL (" + (robot.intake.isFrontStalled() ? "front" : "transfer")
                + ") - release and press again <<");
        tel.addData("RPM trim", Shooter.RPM_OFFSET);
        tel.addData("aim trim deg", robot.aimTrimDeg);
        tel.addData("hood trim", robot.hoodTrim);
        tel.addData("pose", "x %.1f  y %.1f  h %.1f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        drive.addTelemetry(tel);
        robot.addTelemetry(tel);
        FieldView.draw(pose, robot.turret.getAngleDeg(), robot.aimer.getTarget());
        tel.update();
    }

    @Override
    public void stop() {
        drive.stop();
        robot.stop();
    }

    private void addSetupWarnings() {
        if (!FieldConfig.HIVES_MEASURED) tel.addLine("!! Hive cell positions are from the manual drawings - confirm with Tune: Aim, then set FieldConfig.HIVES_MEASURED !!");
        if (!Turret.servoCoversRange()) tel.addLine("!! Turret servo range < wiring range: check Turret gearing / SERVO_HOME_POS !!");
    }

    private void handleYawReset(double now) {
        if (gamepad1.options) {
            if (optionsPressedAt < 0) optionsPressedAt = now;
            if (!yawResetLatched && now - optionsPressedAt > LONG_PRESS_SEC) {
                drive.resetFieldYaw();
                gamepad1.rumble(200);
                yawResetLatched = true;
            }
        } else {
            optionsPressedAt = -1;
            yawResetLatched = false;
        }
    }

    /** Hold SHARE on gamepad 2 with the robot in its start spot to re-sync the Pinpoint to the field. */
    private void handlePoseReset(double now) {
        if (gamepad2.share) {
            if (sharePressedAt < 0) sharePressedAt = now;
            if (!poseResetLatched && now - sharePressedAt > POSE_RESET_HOLD_SEC) {
                localizer.setPose(startPose());
                poseSource = "START pose (reset with SHARE)";
                gamepad2.rumble(300);
                poseResetLatched = true;
            }
        } else {
            sharePressedAt = -1;
            poseResetLatched = false;
        }
    }

    /** DualSense lightbar + rumble. LED commands are only sent when the state changes. */
    private void updateControllerFeedback() {
        boolean ready = robot.isReadyToShoot();
        Feedback f;
        if (robot.intake.isStalled()) f = Feedback.STALLED;
        else if (robot.turret.isClamped()) f = Feedback.AT_LIMIT;
        else if (!robot.shooterOn) f = Feedback.IDLE;
        else if (ready) f = Feedback.READY;
        else f = Feedback.BUSY;

        if (f != lastFeedback) {
            double r, g, b;
            switch (f) {
                case READY:    r = 0; g = 1;   b = 0; break;
                case BUSY:     r = 1; g = 0.4; b = 0; break;
                case AT_LIMIT: r = 1; g = 0;   b = 1; break;
                case STALLED:  r = 1; g = 1;   b = 1; break;
                default:
                    boolean red = alliance() == Alliance.RED;
                    r = red ? 1 : 0; g = 0; b = red ? 0 : 1;
            }
            gamepad1.setLedColor(r, g, b, Gamepad.LED_DURATION_CONTINUOUS);
            gamepad2.setLedColor(r, g, b, Gamepad.LED_DURATION_CONTINUOUS);
            lastFeedback = f;
        }
        if (ready && !wasReady) {
            gamepad1.rumbleBlips(1);
            gamepad2.rumbleBlips(1);
        }
        wasReady = ready;
    }

    private static double deadband(double v) {
        return Math.abs(v) < 0.08 ? 0 : v;
    }
}
