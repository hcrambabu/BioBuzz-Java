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
 * Autonomous strategy for Red Auton Flower with 7s Primary Visibility Wait & Fallback:
 * 1. Waits up to 7s for primary Hive AprilTags to become visible & aligned.
 * 2. If primary tags visible -> Shoots 4 pre-loaded balls into Hive, drives to path1End (10, 118, 0).
 * 3. If primary tags NOT visible after 7s -> Drives to otherSidePose (72, 24, 90), aims at other side AprilTags, shoots, and parks via control point (92, 144) to (10, 118).
 */
public class RedAutonFlowerRoutine {

    private final CommonAutoOp autoOp;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose path1End = poseFactory.of(10, 118, 0);
    private final Pose path1Control1 = poseFactory.of(50.6887, 109.5997, 0);

    // Fallback pose for other side AprilTags if primary side is not visible after 7s
    private final Pose otherSidePose = poseFactory.of(72, 24, 90);

    // Fallback curve control point (92, 144) to path1End (10, 118)
    private final Pose otherSideParkControl = poseFactory.of(92, 144, 0);

    public RedAutonFlowerRoutine(CommonAutoOp autoOp) {
        this.autoOp = autoOp;
    }

    public Command autoRoutine() {
        return sequential(
                autoOp.intakeStart(),
                waitMs(500),

                // 1. Wait up to 7.0 seconds for primary Hive AprilTags to become visible & aligned
                autoOp.waitUntilTurretAligned(7000),

                // 2. Check if primary side AprilTags are visible (or skip fallback if disabled)
                conditional(
                        autoOp::isTargetVisibleOrSkipFallback,

                        // ---- PRIMARY ROUTINE (Tags Visible) ----
                        sequential(
                                autoOp.fireShooter(), // Shoot initial 4 pre-loaded balls into Hive
                                autoOp.follow(path1()) // Drive to path1End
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
        return Paths.curve(start, path1Control1, path1End).linear(start, path1End);
    }

    public Path pathOtherSide() {
        Pose start = autoOp.getStartPose();
        return Paths.line(start, otherSidePose).linear(start, otherSidePose);
    }

    public Path pathParkFromOtherSide() {
        return Paths.curve(otherSidePose, otherSideParkControl, path1End).linear(otherSidePose, path1End);
    }
}
