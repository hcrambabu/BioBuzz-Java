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
 * Autonomous strategy for Blue Auton Flower with 7s Primary Visibility Wait & Fallback:
 * 1. Waits up to 7s for primary Hive AprilTags to become visible & aligned.
 * 2. If primary tags visible -> Shoots 4 pre-loaded balls into Blue Hive, drives to point1 (128, 24, 0).
 * 3. If primary tags NOT visible after 7s -> Drives to otherSidePose (72, 120, 270), aims at other side AprilTags, shoots, and parks via control point (48, 0) to (128, 24).
 */
public class BlueAutonFlowerRoutine {

    private final CommonAutoOp autoOp;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose point1 = poseFactory.of(128, 24, 0);
    private final Pose point1Control1 = poseFactory.of(75.2488, 31.8426, 0);

    // Fallback pose for other side AprilTags if primary side is not visible after 7s
    private final Pose otherSidePose = poseFactory.of(72, 120, 270);

    // Fallback curve control point (48, 0) to point1 (128, 24)
    private final Pose otherSideParkControl = poseFactory.of(48, 0, 270);

    public BlueAutonFlowerRoutine(CommonAutoOp autoOp) {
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
                                autoOp.follow(path1()) // Drive to point1
                        ),

                        // ---- FALLBACK ROUTINE (Tags NOT Visible after 7s) ----
                        sequential(
                                autoOp.follow(pathOtherSide()),      // Drive to (72, 120, 270) to look for other side AprilTags
                                autoOp.waitUntilTurretAligned(3000), // Lock turret alignment on other side Hive
                                autoOp.fireShooter(),                // Shoot pre-loaded balls into other side Hive!

                                // Drive to final pose (128, 24) via otherSideParkControl (48, 0)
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

    public Path pathOtherSide() {
        Pose start = autoOp.getStartPose();
        return Paths.line(start, otherSidePose).linear(start, otherSidePose);
    }

    public Path pathParkFromOtherSide() {
        return Paths.curve(otherSidePose, otherSideParkControl, point1).linear(otherSidePose, point1);
    }
}
