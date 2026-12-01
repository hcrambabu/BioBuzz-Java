package org.firstinspires.ftc.teamcode.wildcat.opmode;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.wildcat.robot.OpModeStorage;

@Autonomous(name = "blue_auton_hive", group = "WildCat")
public class BlueAutonHive extends CommonAutoOp {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(84, 136, -90);
    private final Pose point1 = poseFactory.of(120, 96, 0);
    private final Pose point2Start = poseFactory.of(120, 96, 0);
    private final Pose point2 = poseFactory.of(132, 96, 0);
    private final Pose point3Start = poseFactory.of(132, 96, 0);
    private final Pose point3 = poseFactory.of(124, 96, 0);
    private final Pose point4Start = poseFactory.of(124, 96, 0);
    private final Pose point4 = poseFactory.of(84, 12, 90);
    private final Pose point4Control1 = poseFactory.of(103.3818, 75.3004, 0);
    private final Pose point4Control2 = poseFactory.of(132.7188, 32.1636, 0);
    private final Pose point5Start = poseFactory.of(84, 12, 90);
    private final Pose point5 = poseFactory.of(135.0585, 28, 0);

    public BlueAutonHive() {
        OpModeStorage.startPosition = OpModeStorage.StartPosition.BLUE_BACK;
    }

    // Autonomous routine with added delays
    @Override
    public Command autoRoutine() {
        return sequential(
                intakeStart(),
                waitMs(500),
                fireShooter(),
                parallel(
                        follow(path1()),
                        flowerKickerDown()
                ),
                // Wait 2.5s after path 1
                follow(path2()),
                waitMs(2500),
                follow(path3()),
                parallel(
                        flowerKickerUp(),
                        follow(path4())
                ),
                fireShooter(),
                follow(path5())
        );
    }

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4Control2, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }
}
