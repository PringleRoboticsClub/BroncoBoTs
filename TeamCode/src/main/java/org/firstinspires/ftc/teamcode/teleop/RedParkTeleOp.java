package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * RED TeleOp for the RED PARK start spot (FieldConfig.RED_PARK_START_*: x 11, y 132, intake toward the
 * far wall). After RED PARK AUTO it continues from where the auto stopped; otherwise it starts from
 * that spot, and SHARE resets the pose to it.
 */
@TeleOp(name = "RED PARK TELEOP", group = "Competition")
public class RedParkTeleOp extends BioBuzzTeleOp {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected Pose startPose() {
        return FieldConfig.redParkStartPose();
    }
}
