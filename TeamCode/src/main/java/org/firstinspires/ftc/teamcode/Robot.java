package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.aim.TurretAimer;
import org.firstinspires.ftc.teamcode.subsystems.Arm;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.VoltageMonitor;
import org.firstinspires.ftc.teamcode.util.Alliance;

import java.util.List;

/**
 * All scoring mechanisms + Pinpoint-based aiming. Drive/localization stay in the OpMode
 * (field-centric Drivetrain in TeleOp, Pedro Follower in Auto); the OpMode passes the current
 * Pinpoint pose into {@link #update(Pose)}.
 *
 * Loop order: clearBulkCache() -> update localizer -> set requests -> update(pose).
 *
 * There is NO gate: balls are held back by running the transfer motor slowly during INTAKE, and are
 * released into the flywheel by running both intake motors (FEED) once the flywheel is at speed and
 * the turret is on target.
 */
@Config
@Configurable
public class Robot {
    /** Shots only release when the turret is within this many degrees of the aim angle. */
    public static double AIM_TOLERANCE_DEG = 3.0;
    /**
     * Once feeding has started, keep feeding while the flywheel is within this many RPM of target.
     * Wider than Shooter.READY_TOLERANCE_RPM because every ball dips the speed.
     */
    public static double FEED_HOLD_TOLERANCE_RPM = 250;

    public final List<LynxModule> hubs;
    public final VoltageMonitor voltage;
    public final Shooter shooter;
    public final Turret turret;
    public final Hood hood;
    public final Intake intake;
    public final Arm arm;
    public final TurretAimer aimer = new TurretAimer();

    private Alliance alliance;

    // ---------------- requests (set by TeleOp / Auto each loop) ----------------
    /** Point the turret at the hive using the Pinpoint pose. */
    public boolean autoAim = true;
    /** Robot-frame turret angle used when autoAim is off. Defaults to home (directly back). */
    public double manualTurretDeg = Turret.HOME_DEG;
    /** Small driver trim added on top of auto-aim (deg). */
    public double aimTrimDeg = 0;
    /** Spin the flywheel. RPM comes from the distance table unless fixedRpm is set (> 0). */
    public boolean shooterOn = false;
    public double fixedRpm = 0;
    /** Hood: servo-position trim on top of the distance fit, or on top of a fixed position (>= 0 overrides the fit). */
    public double hoodTrim = 0;
    public double fixedHoodPos = -1;
    /** Release balls as soon as the flywheel is ready and the turret is on target. */
    public boolean shootRequested = false;
    /** Release balls regardless of readiness (driver override). */
    public boolean forceFeed = false;
    /** Intake state when not feeding. OUTTAKE always wins: it cancels any feed. */
    public Intake.State intakeRequest = Intake.State.OFF;

    private boolean feeding = false;
    private boolean readyToShoot = false;

    public Robot(HardwareMap hw, Alliance alliance) {
        this.alliance = alliance;
        hubs = hw.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        voltage = new VoltageMonitor(hw);
        shooter = new Shooter(hw, voltage);
        turret = new Turret(hw);   // commands HOME (directly back)
        hood = new Hood(hw);
        intake = new Intake(hw);
        arm = new Arm(hw);
    }

    public void clearBulkCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    public Alliance getAlliance() { return alliance; }

    public void setAlliance(Alliance a) {
        alliance = a;
        aimer.forget();
    }

    /**
     * INIT-time homing: drive the turret (and hood) to home without touching the drivetrain or
     * mechanisms that spin. Call every init_loop.
     */
    public void initLoop(Pose robotPose) {
        aimer.update(robotPose, alliance);
        turret.setTargetDeg(Turret.HOME_DEG);
        turret.setFeedforwardDegPerSec(0);
        turret.update();
        setHood();
        hood.update();
    }

    public void update(Pose robotPose) {
        // ---- aim ----
        aimer.update(robotPose, alliance);
        if (autoAim) {
            turret.setTargetDeg(aimer.getDesiredTurretDeg() + aimTrimDeg);
            turret.setFeedforwardDegPerSec(aimer.getFeedforwardDegPerSec());
        } else {
            turret.setTargetDeg(manualTurretDeg);
            turret.setFeedforwardDegPerSec(0);
        }

        // ---- hood (always follows distance so it is already set when the flywheel is ready) ----
        setHood();

        // ---- flywheel ----
        if (shooterOn) {
            if (fixedRpm > 0) shooter.setTargetRpm(fixedRpm);
            else shooter.setTargetFromDistance(aimer.getDistanceIn());
        } else {
            shooter.stop();
        }

        // ---- feed ----
        boolean aimed = !autoAim || (Math.abs(turret.getTargetDeg() - turret.getAngleDeg()) <= AIM_TOLERANCE_DEG
                && !turret.isClamped());
        boolean speedOk = feeding ? shooter.isWithin(FEED_HOLD_TOLERANCE_RPM) : shooter.isReady();
        readyToShoot = shooterOn && speedOk && aimed;
        boolean outtaking = intakeRequest == Intake.State.OUTTAKE;
        feeding = !outtaking && (forceFeed || (shootRequested && readyToShoot));
        intake.set(feeding ? Intake.State.FEED : intakeRequest);

        shooter.update();
        turret.update();
        hood.update();
        intake.update();
        arm.update();
    }

    /** Fixed position (+ trim) when fixedHoodPos >= 0, otherwise follows the distance (+ trim). */
    private void setHood() {
        if (fixedHoodPos >= 0) hood.setPosition(fixedHoodPos + hoodTrim);
        else hood.setFromDistance(aimer.getDistanceIn(), hoodTrim);
    }

    public boolean isFeeding() { return feeding; }
    /** Flywheel at speed AND turret on target (or auto-aim off): a shot would be released now. */
    public boolean isReadyToShoot() { return readyToShoot; }

    public void stop() {
        shooterOn = false;
        shooter.stop();
        shooter.update();
        intake.set(Intake.State.OFF);
        intake.update();
    }

    public void addTelemetry(Telemetry t) {
        t.addData("robot/feeding", feeding);
        t.addData("robot/ready", readyToShoot);
        t.addData("robot/voltage", voltage.getVoltage());
        shooter.addTelemetry(t);
        turret.addTelemetry(t);
        hood.addTelemetry(t);
        aimer.addTelemetry(t);
        intake.addTelemetry(t);
        arm.addTelemetry(t);
    }
}
