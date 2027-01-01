package org.firstinspires.ftc.teamcode.wildcat.robot;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.wildcat.opmode.CommonAutoOp;

/**
 * Centralized Robot Hardware & Subsystems Container.
 * Manages initialization, pre-match init_loop, subsystem updates, and telemetry across Autonomous and TeleOp.
 */
public class RobotHardware {

    public final OpMode opMode;
    public final Follower follower;
    public final InTake intake;
    public final Shooter shooter;
    public final Turret turret;
    public final FlowerKicker flowerKicker;

    public Pose startPose;
    private final ElapsedTime startPoseTimer;

    public RobotHardware(OpMode opMode) {
        this.opMode = opMode;
        this.follower = Constants.create(opMode.hardwareMap);
        this.startPoseTimer = new ElapsedTime();
        this.intake = new InTake(opMode);
        this.shooter = new Shooter(opMode);
        this.turret = new Turret(opMode);
        this.flowerKicker = new FlowerKicker(opMode);
    }

    public void initSetup() {
        // Prefer the pose Autonomous left us in; never default to a stale/empty auto pose
        if (OpModeStorage.hasAutonomousEndPose) {
            OpModeStorage.startPosition = OpModeStorage.StartPosition.AUTO_END_POSE;
        } else if (OpModeStorage.startPosition == OpModeStorage.StartPosition.AUTO_END_POSE) {
            OpModeStorage.startPosition = OpModeStorage.StartPosition.RED_AUDIENCE;
        }
    }

    public void initLoop() {
        // Select where the robot is placed on the field (Gamepad1 D-pad Up/Down)
        if (opMode.gamepad1 != null && startPoseTimer.seconds() > 0.3 && (opMode.gamepad1.dpad_up || opMode.gamepad1.dpad_down)) {
            startPoseTimer.reset();
            OpModeStorage.StartPosition[] options = OpModeStorage.StartPosition.values();
            int step = opMode.gamepad1.dpad_up ? 1 : options.length - 1;
            OpModeStorage.startPosition = options[(OpModeStorage.startPosition.ordinal() + step) % options.length];
        }

        // Toggle Adaptive Strategy Mode during pre-match INIT (Gamepad1 X button)
        if (opMode.gamepad1 != null && startPoseTimer.seconds() > 0.3 && opMode.gamepad1.x) {
            startPoseTimer.reset();
            OpModeStorage.adaptiveStrategyMode = (OpModeStorage.adaptiveStrategyMode == OpModeStorage.AdaptiveStrategyMode.ENABLE_ALL)
                    ? OpModeStorage.AdaptiveStrategyMode.DISABLE_ALL
                    : OpModeStorage.AdaptiveStrategyMode.ENABLE_ALL;
        }

        // Apply selected modes to flags
        boolean isAdaptiveEnabled = (OpModeStorage.adaptiveStrategyMode == OpModeStorage.AdaptiveStrategyMode.ENABLE_ALL);
        Turret.ENABLE_HIVE_TRIP_CHECK = isAdaptiveEnabled;
        CommonAutoOp.ENABLE_FALLBACK_FLOW = isAdaptiveEnabled;

        // getStartPose automatically sets OpModeStorage.alliance based on the selected preset!
        startPose = OpModeStorage.getStartPose(OpModeStorage.startPosition);
        opMode.telemetry.addData("Alliance", OpModeStorage.alliance);
        opMode.telemetry.addData("Start Position (G1 Dpad Up/Down)", OpModeStorage.startPosition);
        opMode.telemetry.addData("Adaptive Strategy (G1 X)", "%s (Hive Trip: %b | Flower Fallback Flow: %b)",
                OpModeStorage.adaptiveStrategyMode, isAdaptiveEnabled, isAdaptiveEnabled);
        opMode.telemetry.addData("Start Pose", "X=%.1f Y=%.1f H=%.0f deg", startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));

        // Continuously runs homing & pre-match target calculations while robot is waiting in INIT phase
        turret.initLoop();
        shooter.setTargetDistance(turret.getShotDistanceInches(), turret.hasShotDistance());
        shooter.initLoop();
    }

    public void updateSubsystems() {
        follower.update();
        intake.loop();
        turret.loop(follower);
        shooter.setTargetDistance(turret.getShotDistanceInches(), turret.hasShotDistance());
        shooter.loop();
        flowerKicker.loop();
    }

    public void updateTelemetry() {
        Pose robotPose = follower.pose();
        opMode.telemetry.addData("Alliance", OpModeStorage.alliance);
        opMode.telemetry.addData("Robot X", robotPose.x());
        opMode.telemetry.addData("Robot Y", robotPose.y());
        opMode.telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
    }

    // Pedro Pathing Ivy Subsystem Commands
    public Command flowerKickerUp() { return flowerKicker.upCommand(); }
    public Command flowerKickerDown() { return flowerKicker.downCommand(); }
    public Command intakeStart() { return intake.startCommand(); }
    public Command intakeStop() { return intake.stopCommand(); }
    public Command shooterOpen() { return shooter.openCommand(); }
    public Command shooterClose() { return shooter.closeCommand(); }
    public Command fireShooter() { return shooter.fireCommand(); }
    public Command waitUntilTurretAligned(long timeoutMs) { return turret.waitUntilAlignedCommand(timeoutMs); }

    /**
     * Releases all motors, CRServos, and position servos across all subsystems when stopping the application.
     */
    public void stop() {
        if (turret != null) turret.stop();
        if (shooter != null) shooter.stop();
        if (flowerKicker != null) flowerKicker.stop();
        if (intake != null) intake.stop();

        releaseAllServos();
    }

    /**
     * Disables PWM signal on every servo, CRServo, and ServoController port in hardwareMap.
     */
    public void releaseAllServos() {
        if (opMode != null && opMode.hardwareMap != null) {
            for (com.qualcomm.robotcore.hardware.Servo servo : opMode.hardwareMap.getAll(com.qualcomm.robotcore.hardware.Servo.class)) {
                if (servo instanceof com.qualcomm.robotcore.hardware.PwmControl) {
                    try {
                        ((com.qualcomm.robotcore.hardware.PwmControl) servo).setPwmDisable();
                    } catch (Exception ignored) {}
                }
            }
            for (com.qualcomm.robotcore.hardware.CRServo crServo : opMode.hardwareMap.getAll(com.qualcomm.robotcore.hardware.CRServo.class)) {
                if (crServo instanceof com.qualcomm.robotcore.hardware.PwmControl) {
                    try {
                        ((com.qualcomm.robotcore.hardware.PwmControl) crServo).setPwmDisable();
                    } catch (Exception ignored) {}
                }
            }
            for (com.qualcomm.robotcore.hardware.ServoController controller : opMode.hardwareMap.getAll(com.qualcomm.robotcore.hardware.ServoController.class)) {
                try {
                    if (controller instanceof com.qualcomm.robotcore.hardware.ServoControllerEx) {
                        com.qualcomm.robotcore.hardware.ServoControllerEx controllerEx = (com.qualcomm.robotcore.hardware.ServoControllerEx) controller;
                        for (int port = 0; port < 6; port++) {
                            controllerEx.setServoPwmDisable(port);
                        }
                    }
                    controller.pwmDisable();
                } catch (Exception ignored) {}
            }
        }
    }
}
