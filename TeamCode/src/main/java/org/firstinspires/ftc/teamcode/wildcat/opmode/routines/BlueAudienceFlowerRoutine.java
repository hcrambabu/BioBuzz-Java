package org.firstinspires.ftc.teamcode.wildcat.opmode.routines;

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
 * Autonomous strategy for Blue Audience Start + Flower Intake:
 * 1. Shoots 4 pre-loaded balls into Blue Audience Hive.
 * 2. Drives to adjacent Flower structure with Flower Kicker lowered & Intake running to collect balls.
 * 3. Aligns turret to Hive & shoots collected balls directly from Flower pose!
 * 4. Drives away to park and raises Flower Kicker after a 400ms delay so kicker arm doesn't snag on Flower.
 */
public class BlueAudienceFlowerRoutine {

    private final CommonAutoOp autoOp;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose point1 = poseFactory.of(90, 24, -90);
    private final Pose point1Control1 = poseFactory.of(72, 48, 0);
    private final Pose point2 = poseFactory.of(90, 18, 270);
    private final Pose point4 = poseFactory.of(128, 24, 0);
    private final Pose point4Control1 = poseFactory.of(72, 48, 0);

    public BlueAudienceFlowerRoutine(CommonAutoOp autoOp) {
        this.autoOp = autoOp;
    }

    public Command autoRoutine() {
        return sequential(
                // 1. Shoot 4 pre-loaded balls into Blue Audience Hive
                autoOp.intakeStart(),
                waitMs(500),
                autoOp.fireShooter(),

                // 2. Drive to Flower structure with Flower Kicker lowered & Intake active to collect balls
                parallel(
                        autoOp.flowerKickerDown(),
                        autoOp.follow(path1())
                ),
                autoOp.follow(path2()), // Drive into Flower structure to intake balls

                // 3. Align turret & shoot collected balls directly from Flower pose!
                autoOp.waitUntilTurretAligned(800), // Ensure camera & turret lock onto Hive target
                autoOp.fireShooter(),               // Launch collected balls!

                // 4. Drive away to park, raising Flower Kicker after 400ms delay so kicker doesn't snag!
                parallel(
                        autoOp.follow(path4()),
                        sequential(
                                waitMs(800),
                                autoOp.flowerKickerUp()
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

    public Path path4() {
        return Paths.curve(point2, point4Control1, point4).linear(point2, point4);
    }
}
