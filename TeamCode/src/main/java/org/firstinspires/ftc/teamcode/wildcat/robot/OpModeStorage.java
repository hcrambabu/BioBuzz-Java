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
        FIELD_CENTER
    }

    // Default pose using radians for 90 degrees (Math.toRadians(90) = PI/2)
    public static Pose autonomousEndPose = new Pose(0, 0, Math.toRadians(90));
    // Autonomous OpModes set this true when they save autonomousEndPose; TeleOp clears it on stop
    public static boolean hasAutonomousEndPose = false;
    public static Alliance alliance = Alliance.RED;
    public static StartPosition startPosition = StartPosition.RED_AUDIENCE;

    // Red audience-side start: robot center at (48, 8), front facing +Y (away from audience wall).
    // Blue is mirrored across X = 72 -> (96, 8).
    public static double RED_AUDIENCE_X = 48.0;
    public static double RED_AUDIENCE_Y = 8.0;
    public static double RED_AUDIENCE_HEADING_DEG = 90.0;

    public static Pose getStartPose(StartPosition position) {
        Pose redAudience = new Pose(RED_AUDIENCE_X, RED_AUDIENCE_Y, Math.toRadians(RED_AUDIENCE_HEADING_DEG));
        switch (position) {
            case AUTO_END_POSE:
                return autonomousEndPose;
            case RED_AUDIENCE:
                return redAudience;
            case BLUE_AUDIENCE:
                double h = Math.PI - redAudience.heading();
                return new Pose(144.0 - redAudience.x(), redAudience.y(), Math.atan2(Math.sin(h), Math.cos(h)));
            case FIELD_CENTER:
            default:
                return new Pose(72.0, 72.0, Math.toRadians(90.0)); // handy for turret testing
        }
    }
}
