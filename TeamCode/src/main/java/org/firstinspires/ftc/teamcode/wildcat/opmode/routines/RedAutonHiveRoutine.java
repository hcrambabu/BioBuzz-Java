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

public class RedAutonHiveRoutine {

    private final CommonAutoOp autoOp;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose point1 = poseFactory.of(20, 48, 180);
    private final Pose point2 = poseFactory.of(11, 48, 180);
    private final Pose point3 = poseFactory.of(56, 128, 270);
    private final Pose point3Control1 = poseFactory.of(36, 56, 0);
    private final Pose point3Control2 = poseFactory.of(12, 104, 0);
    private final Pose point4 = poseFactory.of(10, 116, 0);

    public RedAutonHiveRoutine(CommonAutoOp autoOp) {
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
                parallel(
                        autoOp.flowerKickerUp(),
                        autoOp.follow(path3())
                ),
                autoOp.fireShooter(),
                autoOp.follow(path4())
        );
    }

    public Path path1() {
        Pose start = autoOp.getStartPose();
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).tangent();
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3Control2, point3).linear(point2, point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).linear(point3, point4);
    }
}
