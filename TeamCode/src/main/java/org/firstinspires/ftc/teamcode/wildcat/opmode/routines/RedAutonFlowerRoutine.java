package org.firstinspires.ftc.teamcode.wildcat.opmode.routines;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.wildcat.opmode.CommonAutoOp;

public class RedAutonFlowerRoutine {
    private final CommonAutoOp autoOp;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose path1End = poseFactory.of(10, 118, 0);
    private final Pose path1Control1 = poseFactory.of(50.6887, 109.5997, 0);

    public RedAutonFlowerRoutine(CommonAutoOp autoOp) {
        this.autoOp = autoOp;
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                waitMs(2000), // Waits 2 seconds before starting path 1
                autoOp.follow(path1())
        );
    }

    public Path path1() {
        Pose start = autoOp.getStartPose();
        return Paths.curve(start, path1Control1, path1End).linear(start, path1End);
    }
}
