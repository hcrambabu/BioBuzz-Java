package org.firstinspires.ftc.teamcode.wildcat.opmode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.wildcat.robot.FlowerKicker;
import org.firstinspires.ftc.teamcode.wildcat.robot.InTake;
import org.firstinspires.ftc.teamcode.wildcat.robot.OpModeStorage;
import org.firstinspires.ftc.teamcode.wildcat.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.wildcat.robot.Shooter;
import org.firstinspires.ftc.teamcode.wildcat.robot.Turret;

public abstract class CommonTeleOp extends OpMode {

    protected RobotHardware robot;
    protected Follower follower;
    protected InTake intake;
    protected Shooter shooter;
    protected Turret turret;
    protected FlowerKicker flowerKicker;

    @Override
    public void init() {
        robot = new RobotHardware(this);
        follower = robot.follower;
        intake = robot.intake;
        shooter = robot.shooter;
        turret = robot.turret;
        flowerKicker = robot.flowerKicker;

        robot.initSetup();
    }

    @Override
    public void init_loop() {
        robot.initLoop();
        checkServoReleaseButton();
    }

    @Override
    public void start() {
        follower.setPose(OpModeStorage.getStartPose(OpModeStorage.startPosition));
        follower.update();
    }

    @Override
    public void loop() {
        robot.updateSubsystems();
        robot.updateTelemetry();
        checkServoReleaseButton();
    }

    @Override
    public void stop() {
        robot.stop();
        // Auto pose is consumed; next TeleOp without a fresh Auto must use a preset
        OpModeStorage.hasAutonomousEndPose = false;
    }

    private void checkServoReleaseButton() {
        if ((gamepad1 != null && gamepad1.back) || (gamepad2 != null && gamepad2.back)) {
            robot.releaseAllServos();
            telemetry.addData("Servos", "RELEASED BY DRIVER (Back Button)");
        }
    }
}
