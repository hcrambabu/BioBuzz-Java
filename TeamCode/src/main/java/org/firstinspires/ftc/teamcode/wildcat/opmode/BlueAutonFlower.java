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

@Autonomous(name = "blue_auton_flower", group = "WildCat")
public class BlueAutonFlower extends CommonAutoOp {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(82, 8, 90);
    private final Pose point1 = poseFactory.of(133.0298, 26.7675, 0);
    private final Pose point1Control1 = poseFactory.of(75.2488, 31.8426, 0);

    public BlueAutonFlower() {
        OpModeStorage.startPosition = OpModeStorage.StartPosition.BLUE_AUDIENCE;
    }

    // Autonomous routine with a delay before path 1
    public Command autoRoutine() {
        return sequential(
                waitMs(1500),
                follow(follower, path1())
        );
    }

    public Path path1() {
        return Paths.curve(start, point1Control1, point1).linear(start, point1);
    }
}
