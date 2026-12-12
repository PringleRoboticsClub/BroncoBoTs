package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * BLUE TeleOp for the BLUE PARK start spot (FieldConfig.BLUE_PARK_START_*: x 132, y 11, intake toward the
 * far wall (hive side)). After BLUE PARK AUTO it continues from where the auto stopped; otherwise it starts from
 * that spot, and SHARE resets the pose to it.
 */
@TeleOp(name = "BLUE PARK TELEOP", group = "Competition")
public class BlueParkTeleOp extends BioBuzzTeleOp {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

    @Override
    protected Pose startPose() {
        return FieldConfig.blueParkStartPose();
    }
}
