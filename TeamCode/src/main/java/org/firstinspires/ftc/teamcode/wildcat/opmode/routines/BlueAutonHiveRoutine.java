package org.firstinspires.ftc.teamcode.wildcat.opmode.routines;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.wildcat.opmode.CommonAutoOp;

public class BlueAutonHiveRoutine {

    private final CommonAutoOp autoOp;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose point1 = poseFactory.of(120, 90, 0);
    private final Pose point2 = poseFactory.of(132, 90, 0);
    private final Pose point3 = poseFactory.of(124, 90, 0);
    private final Pose point4 = poseFactory.of(96, 12, 90);
    private final Pose point4Control1 = poseFactory.of(103.3818, 75.3004, 0);
    private final Pose point4Control2 = poseFactory.of(132.7188, 32.1636, 0);
    private final Pose point5 = poseFactory.of(128, 24, 0);

    public BlueAutonHiveRoutine(CommonAutoOp autoOp) {
        this.autoOp = autoOp;
    }

    public Command autoRoutine() {
        return sequential(
                autoOp.intakeStart(),
                waitMs(500),
                autoOp.fireShooter(), // 1. Shoot initial 4 loaded balls into Blue Hive
                parallel(
                        autoOp.follow(path1()),
                        autoOp.flowerKickerDown()
                ),
                autoOp.follow(path2()),
                autoOp.waitUntilTurretAligned(1200), // Vision & Hive Trip Lock Pause: 1.2s wait for Hive to physically tilt & camera to lock

                // 2. Adaptive Branching: Check if Hive tripped (AprilTags shifted downward)
                conditional(
                        autoOp::isHiveTripped, // ENABLE_HIVE_TRIP_CHECK in Turret.java to toggle.
                        // Branch A: Hive HAS tripped! Proceed with standard primary sequence
                        sequential(
                                autoOp.follow(path3()),
                                parallel(
                                        autoOp.flowerKickerUp(),
                                        autoOp.follow(path4())
                                ),
                                autoOp.waitUntilTurretAligned(800), // Alignment Lock: Max 800ms wait for camera/turret alignment
                                autoOp.fireShooter(),
                                autoOp.follow(path5())
                        ),
                        // Branch B: Hive NOT tripped! Return to start pose, shoot collected balls, then drive directly to park (point5)
                        sequential(
                                parallel(
                                        autoOp.flowerKickerUp(),
                                        autoOp.follow(pathReturnToStart()) // Return back to start pose
                                ),
                                autoOp.waitUntilTurretAligned(800), // Lock camera alignment on Hive
                                autoOp.fireShooter(),               // Shoot collected balls from start pose to trip Hive!
                                autoOp.follow(startToEndPath())     // Drive directly from start pose to park (point5)
                        )
                )
        );
    }

    public Path path1() {
        Pose start = autoOp.getStartPose();
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).linear(point1, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).linear(point2, point3);
    }

    public Path pathReturnToStart() {
        Pose start = autoOp.getStartPose();
        return Paths.line(point2, start).linear(point2, start);
    }

    public Path pathCollectBalls() {
        Pose start = autoOp.getStartPose();
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path4FromStart() {
        Pose start = autoOp.getStartPose();
        return Paths.curve(start, point4Control1, point4Control2, point4).linear(start, point4);
    }

    public Path path4() {
        return Paths.curve(point3, point4Control1, point4Control2, point4).linear(point3, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).linear(point4, point5);
    }

    public Path startToEndPath() {
        Pose start = autoOp.getStartPose();
        return Paths.curve(start, poseFactory.of(144, 84, 270), point5).linear(start, point5);
    }
}
