package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.util.Alliance;

/** RED PARK: start (11, 132), intake toward the FAR wall (away from the hive), drive BACKWARD 20 in, stop. */
@Config
@Configurable
@Autonomous(name = "RED PARK AUTO", group = "Competition", preselectTeleOp = "RED PARK TELEOP")
public class RedParkAuto extends ParkAuto {
    public static double RED_PARK_BACKWARD_IN = 20;

    @Override protected Alliance alliance() { return Alliance.RED; }
    @Override protected Pose startPose() { return FieldConfig.redParkStartPose(); }
    @Override protected double moveIn() { return -RED_PARK_BACKWARD_IN; }
}
