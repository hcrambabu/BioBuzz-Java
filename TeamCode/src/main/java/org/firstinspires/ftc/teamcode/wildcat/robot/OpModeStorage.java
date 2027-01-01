package org.firstinspires.ftc.teamcode.wildcat.robot;

import com.pedropathing.math.Pose;

public class OpModeStorage {
    public enum Alliance {
        RED,
        BLUE,
    }

    /**
     * Where the robot is physically placed when TeleOp starts. The turret's odometry aim is only correct if
     * this matches reality. Selected in INIT with Gamepad1 D-pad Up/Down.
     */
    public enum StartPosition {
        AUTO_END_POSE,
        RED_AUDIENCE,
        BLUE_AUDIENCE,
        BLUE_AUDIENCE_FLOWER,
        RED_BACK,
        RED_BACK_FLOWER,
        BLUE_BACK,
        FIELD_CENTER
    }

    /**
     * Toggle for pre-match INIT: Controls whether adaptive Hive trip checking & alternative fallback flows are active.
     */
    public enum AdaptiveStrategyMode {
        ENABLE_ALL,  // Hive Trip Check = ON, Alternative Fallback = ON
        DISABLE_ALL, // Hive Trip Check = OFF, Alternative Fallback = OFF
    }

    // Default pose using radians for 90 degrees (Math.toRadians(90) = PI/2)
    public static Pose autonomousEndPose = new Pose(0, 0, Math.toRadians(90));
    // Autonomous OpModes set this true when they save autonomousEndPose; TeleOp clears it on stop
    public static boolean hasAutonomousEndPose = false;
    public static Alliance alliance = Alliance.RED;
    public static StartPosition startPosition = StartPosition.RED_AUDIENCE;
    public static AdaptiveStrategyMode adaptiveStrategyMode = AdaptiveStrategyMode.ENABLE_ALL;

    public static Pose getStartPose(StartPosition position) {
        Pose redAudience = new Pose(60.0, 8.0, Math.toRadians(90.0));
        Pose blueAudience = new Pose(144.0 - redAudience.x(), redAudience.y(), redAudience.heading()); // (84, 8, 90 deg)
        Pose redBack = new Pose(redAudience.x(), 144.0 - redAudience.y(), Math.toRadians(-90.0)); // (60, 136, -90 deg)
        Pose blueBack = new Pose(144.0 - redAudience.x(), 144.0 - redAudience.y(), Math.toRadians(-90.0)); // (84, 136, -90 deg)

        switch (position) {
            case AUTO_END_POSE:
                // Retain alliance set by Autonomous
                return autonomousEndPose;
            case RED_AUDIENCE:
                alliance = Alliance.RED;
                return redAudience; // (60, 8, 90 deg - facing +Y)
            case RED_BACK:
            case RED_BACK_FLOWER:
                alliance = Alliance.RED;
                return redBack; // (60, 136, -90 deg - facing -Y)
            case BLUE_AUDIENCE:
            case BLUE_AUDIENCE_FLOWER:
                alliance = Alliance.BLUE;
                return blueAudience; // (84, 8, 90 deg - facing +Y)
            case BLUE_BACK:
                alliance = Alliance.BLUE;
                return blueBack; // (84, 136, -90 deg - facing -Y)
            case FIELD_CENTER:
            default:
                return new Pose(72.0, 72.0, Math.toRadians(90.0)); // (72, 72, 90 deg)
        }
    }
}
