package org.firstinspires.ftc.teamcode.wildcat.robot;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class InTake {
    private final OpMode opMode;
    private final DcMotorEx leftIntakeMotor; // Controls front intake wheels
    private final DcMotorEx rightIntakeMotor; // Controls right intake wheels

    private double leftPower = 0.0;
    private double rightPower = 1.0;
    private final boolean isAuto;

    public InTake(OpMode opMode) {
        this.opMode = opMode;
        this.leftIntakeMotor = this.opMode.hardwareMap.get(DcMotorEx.class, "left-intake");
        this.rightIntakeMotor = this.opMode.hardwareMap.get(DcMotorEx.class, "right-intake");

        this.leftIntakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        isAuto = this.opMode.getClass().isAnnotationPresent(Autonomous.class);
    }

    public void loop() {
        // Only read Gamepad inputs during TeleOp mode so Autonomous start()/stop() commands are not overwritten
        if (!isAuto) {
            this.leftPower = this.opMode.gamepad2.left_stick_y;
            this.rightPower = 1.0; // this.opMode.gamepad2.right_stick_y;
        }
        this.leftIntakeMotor.setPower(leftPower);
        this.rightIntakeMotor.setPower(rightPower);
    }

    public void start() {
        this.leftPower = 1.0;
        this.rightPower = 1.0;
    }

    public void stop() {
        this.leftPower = 0.0;
        this.rightPower = 0.0;
    }

    public Command startCommand() {
        return Commands.instant(this::start);
    }

    public Command stopCommand() {
        return Commands.instant(this::stop);
    }
}
