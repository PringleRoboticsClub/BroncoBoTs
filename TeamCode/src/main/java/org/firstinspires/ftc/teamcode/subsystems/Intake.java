package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.StallDetector;

/**
 * Two-motor intake with NO gate:
 *   FRONT motor    ("intakeMotor")   two sets of shafts that bring balls fast into the funnel
 *   TRANSFER motor ("transferMotor") three sets of wheels that move the ball through the funnel and
 *                                    lift it into the turret
 *
 * INTAKE:  front at full speed, transfer at a LIMITED speed (TRANSFER_INTAKE_POWER) so balls are
 *          collected in the funnel but (hopefully) don't reach the turret. Find the highest value that
 *          still holds balls back with "Tune: Intake". With no gate this is the only thing keeping
 *          balls out of the flywheel while intaking.
 * FEED:    both motors on (FEED_*), lifts balls into the flywheel. Used to shoot.
 * OUTTAKE: both reversed, clears jams / spits balls out the front.
 *
 * STALL PROTECTION: each motor's current is sampled (every CURRENT_SAMPLE_MS). If it stays above its
 * threshold for STALL_TIME_SEC the motor is stopped and stays stopped until the driver releases the
 * button and presses again (any change of state clears it). The first STALL_GRACE_SEC after a start
 * are ignored (inrush).
 */
@Config
@Configurable
public class Intake {
    public static boolean FRONT_REVERSED = true;     // + power must pull balls in
    public static boolean TRANSFER_REVERSED = false; // + power must move balls toward the turret

    // Power per state (front, transfer).
    public static double INTAKE_FRONT_POWER = 1.0;
    public static double TRANSFER_INTAKE_POWER = 0.25;  // LIMITED so balls stop before the turret  TODO(tune)
    public static double FEED_FRONT_POWER = 0.8;
    public static double FEED_TRANSFER_POWER = 1.0;
    public static double OUTTAKE_FRONT_POWER = -0.6;
    public static double OUTTAKE_TRANSFER_POWER = -0.6;

    // Stall protection.
    public static boolean STALL_PROTECTION = true;
    public static double FRONT_STALL_AMPS = 5.0;     // TODO(tune): see "Tune: Intake" for normal vs jammed current
    public static double TRANSFER_STALL_AMPS = 5.0;  // TODO(tune)
    public static double STALL_TIME_SEC = 0.2;
    public static double STALL_GRACE_SEC = 0.15;
    public static double CURRENT_SAMPLE_MS = 20;

    public enum State { OFF, INTAKE, FEED, OUTTAKE, MANUAL }

    private final DcMotorEx front, transfer;
    private final StallDetector frontStall = new StallDetector();
    private final StallDetector transferStall = new StallDetector();
    private State state = State.OFF;
    private double manualFront = 0, manualTransfer = 0;
    private double frontAmps = 0, transferAmps = 0;
    private double lastSampleSec = -1;
    private double frontPower = 0, transferPower = 0;
    private boolean stallEvent = false;
    private boolean wasStalled = false;

    public Intake(HardwareMap hw) {
        front = hw.get(DcMotorEx.class, RobotConfig.INTAKE);
        transfer = hw.get(DcMotorEx.class, RobotConfig.TRANSFER);
        front.setDirection(FRONT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        transfer.setDirection(TRANSFER_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        for (DcMotorEx m : new DcMotorEx[]{front, transfer}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    public void set(State s) {
        if (s != state) {
            frontStall.reset();      // a new request (or release + re-press) restarts the motors
            transferStall.reset();
            state = s;
        }
    }

    /** Direct per-motor power (tuning). Does not change state if already MANUAL. */
    public void setManual(double frontPower, double transferPower) {
        set(State.MANUAL);
        manualFront = frontPower;
        manualTransfer = transferPower;
    }

    public State getState() { return state; }

    public void update() {
        double pf, pt;
        switch (state) {
            case INTAKE:  pf = INTAKE_FRONT_POWER;  pt = TRANSFER_INTAKE_POWER;  break;
            case FEED:    pf = FEED_FRONT_POWER;    pt = FEED_TRANSFER_POWER;    break;
            case OUTTAKE: pf = OUTTAKE_FRONT_POWER; pt = OUTTAKE_TRANSFER_POWER; break;
            case MANUAL:  pf = manualFront;         pt = manualTransfer;         break;
            default:      pf = 0;                   pt = 0;
        }

        double now = System.nanoTime() / 1e9;
        boolean wantSample = pf != 0 || pt != 0;
        if (wantSample && (lastSampleSec < 0 || (now - lastSampleSec) * 1000 >= CURRENT_SAMPLE_MS)) {
            lastSampleSec = now;
            frontAmps = pf != 0 ? front.getCurrent(CurrentUnit.AMPS) : 0;
            transferAmps = pt != 0 ? transfer.getCurrent(CurrentUnit.AMPS) : 0;
        } else if (!wantSample) {
            frontAmps = 0;
            transferAmps = 0;
            lastSampleSec = -1;
        }

        if (STALL_PROTECTION) {
            frontStall.update(pf != 0, frontAmps, now, FRONT_STALL_AMPS, STALL_TIME_SEC, STALL_GRACE_SEC);
            transferStall.update(pt != 0, transferAmps, now, TRANSFER_STALL_AMPS, STALL_TIME_SEC, STALL_GRACE_SEC);
        } else {
            frontStall.reset();
            transferStall.reset();
        }
        if (frontStall.isStalled()) pf = 0;
        if (transferStall.isStalled()) pt = 0;

        boolean stalledNow = isStalled();
        if (stalledNow && !wasStalled) stallEvent = true;
        wasStalled = stalledNow;

        frontPower = pf;
        transferPower = pt;
        front.setPower(pf);
        transfer.setPower(pt);
    }

    public boolean isFrontStalled() { return frontStall.isStalled(); }
    public boolean isTransferStalled() { return transferStall.isStalled(); }
    public boolean isStalled() { return frontStall.isStalled() || transferStall.isStalled(); }

    /** True once each time a new stall is detected (use to rumble the controllers). */
    public boolean consumeStallEvent() {
        boolean e = stallEvent;
        stallEvent = false;
        return e;
    }

    public double getFrontAmps() { return frontAmps; }
    public double getTransferAmps() { return transferAmps; }

    public void addTelemetry(Telemetry t) {
        t.addData("intake/state", state);
        t.addData("intake/frontAmps", frontAmps);
        t.addData("intake/transferAmps", transferAmps);
        t.addData("intake/frontPower", frontPower);
        t.addData("intake/transferPower", transferPower);
        t.addData("intake/stalled", isStalled() ? (frontStall.isStalled() ? "FRONT" : "TRANSFER") : "no");
    }
}
