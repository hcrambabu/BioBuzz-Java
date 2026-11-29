package org.firstinspires.ftc.teamcode.wildcat.opmode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.wildcat.robot.FlowerKicker;
import org.firstinspires.ftc.teamcode.wildcat.robot.InTake;
import org.firstinspires.ftc.teamcode.wildcat.robot.OpModeStorage;
import org.firstinspires.ftc.teamcode.wildcat.robot.Shooter;
import org.firstinspires.ftc.teamcode.wildcat.robot.Turret;

public class CommonTeleOp extends OpMode {

    protected Follower follower;
    protected InTake intake;
    protected Shooter shooter;
    protected Turret turret;
    protected FlowerKicker flowerKicker;

    private ElapsedTime allianceTimer;
    private ElapsedTime startPoseTimer;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        this.allianceTimer = new ElapsedTime();
        this.startPoseTimer = new ElapsedTime();
        // Prefer the pose Autonomous left us in; never default to a stale/empty auto pose
        if (OpModeStorage.hasAutonomousEndPose) {
            OpModeStorage.startPosition = OpModeStorage.StartPosition.AUTO_END_POSE;
        } else if (OpModeStorage.startPosition == OpModeStorage.StartPosition.AUTO_END_POSE) {
            OpModeStorage.startPosition = OpModeStorage.StartPosition.RED_AUDIENCE;
        }
        this.intake = new InTake(this);
        this.shooter = new Shooter(this);
        this.turret = new Turret(this);
        this.flowerKicker = new FlowerKicker(this);
    }

    @Override
    public void init_loop() {
        // Toggle Alliance during INIT phase with Gamepad1 B button or D-pad Left/Right
        checkAllianceToggle();

        // Select where the robot is placed on the field (Gamepad1 D-pad Up/Down)
        if (startPoseTimer.seconds() > 0.3 && (gamepad1.dpad_up || gamepad1.dpad_down)) {
            startPoseTimer.reset();
            OpModeStorage.StartPosition[] options = OpModeStorage.StartPosition.values();
            int step = gamepad1.dpad_up ? 1 : options.length - 1;
            OpModeStorage.startPosition = options[(OpModeStorage.startPosition.ordinal() + step) % options.length];
        }
        Pose startPose = OpModeStorage.getStartPose(OpModeStorage.startPosition);
        telemetry.addData("Alliance (G1 B)", OpModeStorage.alliance);
        telemetry.addData("Start Position (G1 Dpad Up/Down)", OpModeStorage.startPosition);
        telemetry.addData("Start Pose", "X=%.1f Y=%.1f H=%.0f deg", startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));

        // Continuously runs homing routine while robot is waiting in INIT phase
         this.turret.initLoop();
    }

    @Override
    public void start() {
        follower.setPose(OpModeStorage.getStartPose(OpModeStorage.startPosition));
        follower.update();
    }

    @Override
    public void loop() {
        follower.update();

        // Toggle Alliance during TeleOp play with Gamepad1 B button or D-pad Left/Right
        checkAllianceToggle();

        this.intake.loop();

        // Pass follower to Turret for smart pose-based alignment & localization correction
        this.turret.loop(this.follower);

        this.shooter.setTargetDistance(this.turret.getShotDistanceInches(), this.turret.hasShotDistance());
        this.shooter.loop();

        this.flowerKicker.loop();

        Pose robotPose = follower.pose(); // returns a Pose object
        telemetry.addData("Alliance (G1 B Toggle)", OpModeStorage.alliance);
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
    }

    @Override
    public void stop() {
        // Auto pose is consumed; next TeleOp without a fresh Auto must use a preset
        OpModeStorage.hasAutonomousEndPose = false;
    }

    /**
     * Toggles alliance between RED and BLUE using Gamepad1 B button or D-pad Left/Right
     */
    private void checkAllianceToggle() {
        if (allianceTimer.seconds() > 0.3 && (gamepad1.b || gamepad1.dpad_left || gamepad1.dpad_right)) {
            allianceTimer.reset();
            OpModeStorage.alliance = (OpModeStorage.alliance == OpModeStorage.Alliance.RED)
                    ? OpModeStorage.Alliance.BLUE
                    : OpModeStorage.Alliance.RED;
        }
    }
}
