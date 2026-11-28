package org.firstinspires.ftc.teamcode.wildcat.robot;

import com.pedropathing.math.Pose;

public class OpModeStorage {
    public enum Alliance {
        RED,
        BLUE,
    }

    // Default pose using radians for 90 degrees (Math.toRadians(90) = PI/2)
    public static Pose autonomousEndPose = new Pose(0, 0, Math.toRadians(90));
    public static Alliance alliance = Alliance.RED;
}
