package org.firstinspires.ftc.teamcode.wildcat.opmode;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.wildcat.robot.FlowerKicker;
import org.firstinspires.ftc.teamcode.wildcat.robot.InTake;
import org.firstinspires.ftc.teamcode.wildcat.robot.OpModeStorage;
import org.firstinspires.ftc.teamcode.wildcat.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.wildcat.robot.Shooter;
import org.firstinspires.ftc.teamcode.wildcat.robot.Turret;

public abstract class CommonAutoOp extends LinearOpMode {

    protected RobotHardware robot;
    protected Follower follower;
    protected Pose startPose;
    protected InTake intake;
    protected Shooter shooter;
    protected Turret turret;
    protected FlowerKicker flowerKicker;

    public abstract Command autoRoutine();

    // Pedro Pathing Subsystem Commands for Autonomous Routines
    public Command flowerKickerUp() { return robot.flowerKickerUp(); }
    public Command flowerKickerDown() { return robot.flowerKickerDown(); }
    public Command intakeStart() { return robot.intakeStart(); }
    public Command intakeStop() { return robot.intakeStop(); }
    public Command shooterOpen() { return robot.shooterOpen(); }
    public Command shooterClose() { return robot.shooterClose(); }
    public Command fireShooter() { return robot.fireShooter(); }

    /**
     * Returns the active start pose selected during init_loop().
     */
    public Pose getStartPose() {
        return startPose != null ? startPose : robot.startPose;
    }

    /**
     * Follows a Pedro Pathing path using the initialized follower instance.
     */
    public Command follow(Path path) {
        return PedroCommands.follow(follower, path);
    }

    public Command follow(Follower follower, Path path) {
        return PedroCommands.follow(follower != null ? follower : this.follower, path);
    }

    @Override
    public void runOpMode() {
        try {
            Scheduler.reset();
            robot = new RobotHardware(this);
            follower = robot.follower;
            intake = robot.intake;
            shooter = robot.shooter;
            turret = robot.turret;
            flowerKicker = robot.flowerKicker;

            robot.initSetup();

            // Run init_loop while waiting in INIT phase
            while (!isStarted() && !isStopRequested()) {
                robot.initLoop();
                startPose = robot.startPose;
                telemetry.update();
            }

            if (isStopRequested()) return;

            follower.setPose(robot.startPose);
            follower.update();

            schedule(autoRoutine());

            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();

                // Hand the final pose to TeleOp so the turret knows where the robot is
                OpModeStorage.autonomousEndPose = follower.pose();
                OpModeStorage.hasAutonomousEndPose = true;

                robot.updateSubsystems();

                // Telemetry streamed to Driver Station and Panels Dashboard
                telemetry.addData("Status", "Autonomous Running");
                robot.updateTelemetry();

                if (follower.currentPath() != null) {
                    telemetry.addData("Path Distance Remaining", follower.distanceToEndpoint());
                    telemetry.addData("Path Index", follower.pathIndex());
                } else {
                    telemetry.addData("Path State", "Path Completed or Null");
                }

                telemetry.update();
            }
        } finally {
            if (robot != null) {
                robot.stop();
            }
        }
    }
}
