package org.firstinspires.ftc.teamcode.wildcat.opmode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.wildcat.robot.OpModeStorage;

@Autonomous(name = "Red_auton_hive", group = "Autonomous")
public class RedAutonHive extends CommonAutoOp {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose path1 = poseFactory.of(20, 48, 180);
    private final Pose point2 = poseFactory.of(11, 48, 180);
    private final Pose point3Start = poseFactory.of(11, 48, 180);
    private final Pose point3 = poseFactory.of(56, 128, 270);
    private final Pose point3Control1 = poseFactory.of(36.5966, 95.3806, 0);
    private final Pose point3Control2 = poseFactory.of(3.3594, 78.1209, 0);
    private final Pose point4Start = poseFactory.of(56, 128, 270);
    private final Pose point4 = poseFactory.of(10, 116, 0);

    public RedAutonHive() {
        OpModeStorage.startPosition = OpModeStorage.StartPosition.RED_AUDIENCE;
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                waitMs(1500),              // Wait 1500ms before path 1 starts
                follow(follower, path1()),
                follow(follower, path2()),
                waitMs(2500),              // Wait 2500ms after path 2
                follow(follower, path3()),
                waitMs(1500),              // Wait 1500ms after path 3
                follow(follower, path4())
        );
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).tangent();
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3Control2, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }
}
