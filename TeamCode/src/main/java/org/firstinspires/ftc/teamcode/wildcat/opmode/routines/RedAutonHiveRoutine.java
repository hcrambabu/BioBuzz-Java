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

public class RedAutonHiveRoutine {

    private final CommonAutoOp autoOp;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose point1 = poseFactory.of(20, 56, 180);
    private final Pose point2 = poseFactory.of(12.5, 56, 180);
    private final Pose point3 = poseFactory.of(48, 132, 270);
    private final Pose point3Control1 = poseFactory.of(13, 97, 0);
    private final Pose point4 = poseFactory.of(6.7, 115, 0);

    public RedAutonHiveRoutine(CommonAutoOp autoOp) {
        this.autoOp = autoOp;
    }

    public Command autoRoutine() {
        return sequential(
                autoOp.intakeStart(),
                waitMs(500),
                autoOp.fireShooter(), // 1. Shoot initial 4 loaded balls into Hive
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
                                parallel(
                                        autoOp.flowerKickerUp(),
                                        autoOp.follow(path3())
                                ),
                                autoOp.waitUntilTurretAligned(800), // Alignment Lock: Max 800ms wait for camera/turret alignment
                                autoOp.fireShooter(),
                                autoOp.follow(path4())
                        ),
                        // Branch B: Hive NOT tripped! Return to start pose, shoot collected balls, then drive directly to park (point4)
                        sequential(
                                parallel(
                                        autoOp.flowerKickerUp(),
                                        autoOp.follow(pathReturnToStart()) // Return back to start pose
                                ),
                                autoOp.waitUntilTurretAligned(800), // Lock camera alignment on Hive
                                autoOp.fireShooter(),               // Shoot collected balls from start pose to trip Hive!
                                autoOp.follow(startToEndPath())     // Drive directly from start pose to park (point4)
                        )
                )
        );
    }

    public Path path1() {
        Pose start = autoOp.getStartPose();
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).tangent();
    }

    public Path pathReturnToStart() {
        Pose start = autoOp.getStartPose();
        return Paths.line(point2, start).linear(point2, start);
    }

    public Path pathCollectBalls() {
        Pose start = autoOp.getStartPose();
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path3FromStart() {
        Pose start = autoOp.getStartPose();
        return Paths.curve(start, point3Control1, point3).linear(start, point3);
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).linear(point2, point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).linear(point3, point4);
    }

    public Path startToEndPath() {
        Pose start = autoOp.getStartPose();
        return Paths.curve(start, poseFactory.of(0, 48, 90), point4).linear(start, point4);
    }
}
