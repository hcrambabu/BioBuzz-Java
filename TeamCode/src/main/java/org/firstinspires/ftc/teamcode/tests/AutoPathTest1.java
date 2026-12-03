package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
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
import org.firstinspires.ftc.teamcode.wildcat.opmode.CommonAutoOp;
import org.firstinspires.ftc.teamcode.wildcat.robot.OpModeStorage;

@Autonomous(name = "AutoPath-Test-1", group = "Autonomous")
public class AutoPathTest1 extends CommonAutoOp {

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose path1 = poseFactory.of(60, 36, 270);

    @Override
    public Command autoRoutine() {
        return sequential(
                intakeStart(),
                follow(follower, path1()),
                intakeStop(),
                flowerKickerDown(),
                fireShooter(),
                flowerKickerUp()
        );
    }

    public Path path1() {
        return Paths.line(startPose, path1).linear(startPose, path1);
    }
}
