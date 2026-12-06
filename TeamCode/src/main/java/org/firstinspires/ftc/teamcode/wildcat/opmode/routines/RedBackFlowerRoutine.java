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

/**
 * Autonomous strategy for Red Back Start + Flower Intake with 7s Hive Visibility Wait & Fallback:
 * 1. Waits up to 7s for Hive AprilTags to become visible & aligned.
 * 2. If visible -> Shoots 4 pre-loaded balls, drives to Flower, collects, re-shoots, and parks via point5Control1 (37, 108).
 * 3. If NOT visible after 7s -> Drives to (72, 24, 90), aims at other side AprilTags, shoots, and parks via otherSideParkControl (92, 144).
 */
public class RedBackFlowerRoutine {

    private final CommonAutoOp autoOp;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose point1 = poseFactory.of(48, 108, 90);
    private final Pose point1Control1 = poseFactory.of(66, 120, 0);
    private final Pose point2 = poseFactory.of(48, 128, 90);

    // Fallback pose for other side AprilTags if primary side is not visible after 7s
    private final Pose otherSidePose = poseFactory.of(72, 24, 90);

    // Final parking pose with original normal flow control point (36.9978, 108) and fallback control point (92, 144)
    private final Pose point5 = poseFactory.of(10, 118, 270);
    private final Pose point5Control1 = poseFactory.of(36.9978, 108, 0);
    private final Pose otherSideParkControl = poseFactory.of(92, 144, 0);

    public RedBackFlowerRoutine(CommonAutoOp autoOp) {
        this.autoOp = autoOp;
    }

    public Command autoRoutine() {
        return sequential(
                autoOp.intakeStart(),
                waitMs(500),

                // 1. Wait up to 7.0 seconds for Hive AprilTags to become visible & aligned
                autoOp.waitUntilTurretAligned(7000),

                // 2. Check if primary side AprilTags are visible (or skip fallback if disabled)
                conditional(
                        autoOp::isTargetVisibleOrSkipFallback,

                        // ---- PRIMARY ROUTINE (Tags Visible - Normal Flow) ----
                        sequential(
                                autoOp.fireShooter(), // Shoot initial 4 pre-loaded balls into Hive
                                parallel(
                                        autoOp.flowerKickerDown(),
                                        autoOp.follow(path1())
                                ),
                                autoOp.follow(path2()), // Drive into Flower to intake balls
                                autoOp.waitUntilTurretAligned(800),
                                autoOp.fireShooter(),   // Shoot collected balls!

                                // Drive to final pose (10, 118) via point5Control1 (36.9978, 108)
                                parallel(
                                        autoOp.follow(path5()),
                                        sequential(
                                                waitMs(800),
                                                autoOp.flowerKickerUp()
                                        )
                                )
                        ),

                        // ---- FALLBACK ROUTINE (Tags NOT Visible after 7s) ----
                        sequential(
                                autoOp.follow(pathOtherSide()),      // Drive to (72, 24, 90) to look for other side AprilTags
                                autoOp.waitUntilTurretAligned(3000), // Lock turret alignment on other side Hive
                                autoOp.fireShooter(),                // Shoot pre-loaded balls into other side Hive!

                                // Drive to final pose (10, 118) via otherSideParkControl (92, 144)
                                parallel(
                                        autoOp.follow(pathParkFromOtherSide()),
                                        sequential(
                                                waitMs(800),
                                                autoOp.flowerKickerUp()
                                        )
                                )
                        )
                )
        );
    }

    public Path path1() {
        Pose start = autoOp.getStartPose();
        return Paths.curve(start, point1Control1, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).linear(point1, point2);
    }

    public Path pathOtherSide() {
        Pose start = autoOp.getStartPose();
        return Paths.line(start, otherSidePose).linear(start, otherSidePose);
    }

    public Path path5() {
        return Paths.curve(point2, point5Control1, point5).linear(point2, point5);
    }

    public Path pathParkFromOtherSide() {
        return Paths.curve(otherSidePose, otherSideParkControl, point5).linear(otherSidePose, point5);
    }
}
