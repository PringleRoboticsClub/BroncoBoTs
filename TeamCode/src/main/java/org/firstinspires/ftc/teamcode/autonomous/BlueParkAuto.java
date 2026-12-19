package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.util.Alliance;

/** BLUE PARK: start (132, 11), intake toward the FAR wall (the hive side), drive FORWARD 1 ft, stop. */
@Config
@Configurable
@Autonomous(name = "BLUE PARK AUTO", group = "Competition", preselectTeleOp = "BLUE PARK TELEOP")
public class BlueParkAuto extends ParkAuto {
    public static double BLUE_PARK_FORWARD_IN = 12;

    @Override protected Alliance alliance() { return Alliance.BLUE; }
    @Override protected Pose startPose() { return FieldConfig.blueParkStartPose(); }
    @Override protected double moveIn() { return BLUE_PARK_FORWARD_IN; }
}
