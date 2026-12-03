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

public class BlueAutonHiveRoutine {

    private final CommonAutoOp autoOp;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose point1 = poseFactory.of(120, 96, 0);
    private final Pose point2 = poseFactory.of(132, 96, 0);
    private final Pose point3 = poseFactory.of(124, 96, 0);
    private final Pose point4 = poseFactory.of(84, 12, 90);
    private final Pose point4Control1 = poseFactory.of(103.3818, 75.3004, 0);
    private final Pose point4Control2 = poseFactory.of(132.7188, 32.1636, 0);
    private final Pose point5 = poseFactory.of(135.0585, 28, 0);

    public BlueAutonHiveRoutine(CommonAutoOp autoOp) {
        this.autoOp = autoOp;
    }

    public Command autoRoutine() {
        return sequential(
                autoOp.intakeStart(),
                waitMs(500),
                autoOp.fireShooter(),
                parallel(
                        autoOp.follow(path1()),
                        autoOp.flowerKickerDown()
                ),
                autoOp.follow(path2()),
                waitMs(2500),
                autoOp.follow(path3()),
                parallel(
                        autoOp.flowerKickerUp(),
                        autoOp.follow(path4())
                ),
                autoOp.fireShooter(),
                autoOp.follow(path5())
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

    public Path path4() {
        return Paths.curve(point3, point4Control1, point4Control2, point4).linear(point3, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).linear(point4, point5);
    }
}
