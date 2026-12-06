package org.firstinspires.ftc.teamcode.wildcat.robot;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Configurable
public class InTake {

    // goBILDA 5203 Series 5.2:1 Planetary Gear Motor (1150 RPM) Specs
    // Encoder Resolution: 145.1 Ticks / Rev
    public static final double MOTOR_TICKS_PER_REV = 145.1;
    public static final double MOTOR_NO_LOAD_RPM = 1150.0;
    public static final double THEORETICAL_MAX_VELOCITY = (MOTOR_NO_LOAD_RPM / 60.0) * MOTOR_TICKS_PER_REV; // ~2781.0 ticks/sec
    // Keep well below 1.0 (no-load) so RUN_USING_ENCODER actually regulates feed speed as battery voltage drops
    public static double RIGHT_POWER = 0.45; // 45% of 1150 RPM = 517.5 RPM (~1251.5 ticks/sec)
    public static boolean USE_VELOCITY_CONTROL = true;     // Toggle closed-loop velocity vs open-loop power

    private final OpMode opMode;
    private final DcMotorEx leftIntakeMotor;  // Controls front intake wheels
    private final DcMotorEx rightIntakeMotor; // Controls right intake wheels

    private double leftPower = 0.0;
    private double rightPower = RIGHT_POWER;
    private final boolean isAuto;

    public InTake(OpMode opMode) {
        this.opMode = opMode;
        this.leftIntakeMotor = this.opMode.hardwareMap.get(DcMotorEx.class, "left-intake");
        this.rightIntakeMotor = this.opMode.hardwareMap.get(DcMotorEx.class, "right-intake");

        this.leftIntakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        if (USE_VELOCITY_CONTROL) {
            this.rightIntakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        } else {
            this.rightIntakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        isAuto = this.opMode.getClass().isAnnotationPresent(Autonomous.class);
    }

    public void loop() {
        // Only read Gamepad inputs during TeleOp mode so Autonomous start()/stop() commands are not overwritten
        if (!isAuto) {
            double stickY = (this.opMode.gamepad2 != null) ? this.opMode.gamepad2.left_stick_y : 0.0;
            this.leftPower = (Math.abs(stickY) > 0.05) ? stickY : 0.0;
            this.rightPower = RIGHT_POWER;
        }

        this.leftIntakeMotor.setPower(leftPower);

        if (USE_VELOCITY_CONTROL) {
            if (Math.abs(rightPower) > 0.05) {
                double targetVelocity = (MOTOR_NO_LOAD_RPM * rightPower / 60.0) * MOTOR_TICKS_PER_REV;
                this.rightIntakeMotor.setVelocity(targetVelocity);
                this.opMode.telemetry.addData("Right Intake Vel", "%.0f / %.0f ticks/s",
                        this.rightIntakeMotor.getVelocity(), targetVelocity);
            } else {
                this.rightIntakeMotor.setPower(0.0);
            }
        } else {
            this.rightIntakeMotor.setPower(rightPower);
        }
    }

    public void start() {
        this.leftPower = 1.0;
        this.rightPower = RIGHT_POWER;
    }

    public void stop() {
        this.leftPower = 0.0;
//        this.rightPower = 0.0;
    }

    public Command startCommand() {
        return Commands.instant(this::start);
    }

    public Command stopCommand() {
        return Commands.instant(this::stop);
    }
}
