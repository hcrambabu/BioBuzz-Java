package org.firstinspires.ftc.teamcode.wildcat.robot;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

public class FlowerKicker {

    private static final double MIN_POS = 0.1;
    private static final double MAX_POS = 0.7;

    private final OpMode opMode;
    private final ServoImplEx leftServo;
    private final ServoImplEx rightServo;

    private final ElapsedTime elapsedTime;
    private double position = MAX_POS;
    private final boolean isAuto;

    public FlowerKicker(OpMode opMode) {
        this.opMode = opMode;
        this.isAuto = this.opMode.getClass().isAnnotationPresent(Autonomous.class);
        this.elapsedTime = new ElapsedTime();
        this.leftServo = this.opMode.hardwareMap.get(ServoImplEx.class, "left-flower");
        this.rightServo = this.opMode.hardwareMap.get(ServoImplEx.class, "right-flower");
    }

    public void loop() {
        if (!isAuto && elapsedTime.seconds() > 0.3 && this.opMode.gamepad1 != null) {
            elapsedTime.reset();
            // Gamepad1 bumpers (Gamepad2 bumpers are used for shooter speed)
            if (this.opMode.gamepad1.right_bumper) {
                down();
            } else if (this.opMode.gamepad1.left_bumper) {
                up();
            }
        }
        this.leftServo.setPosition(position);
        this.rightServo.setPosition(position);

        this.opMode.telemetry.addData("Set Flower Pos", position);
        this.opMode.telemetry.addData("Act Flower Pos", this.leftServo.getPosition() + ", " + this.rightServo.getPosition());
    }

    public void down() {
        position = MIN_POS;
    }

    public void up() {
        position = MAX_POS;
    }

    public Command upCommand() {
        return Commands.instant(this::up);
    }

    public Command downCommand() {
        return Commands.instant(this::down);
    }

    /**
     * Releases flower kicker servos when stopping the application (disables PWM signal so servos unpower completely).
     */
    public void stop() {
        if (this.leftServo != null) {
            this.leftServo.setPwmDisable();
        }
        if (this.rightServo != null) {
            this.rightServo.setPwmDisable();
        }
    }
}
