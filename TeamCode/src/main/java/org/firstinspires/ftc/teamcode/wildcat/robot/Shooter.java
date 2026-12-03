package org.firstinspires.ftc.teamcode.wildcat.robot;

import android.graphics.Color;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@Configurable
public class Shooter {

    public enum BallType {
        POLLEN,  // Yellow ball (lighter weight)
        NECTAR,  // Red or Blue ball (heavier weight)
        UNKNOWN  // No ball detected / ambiguous
    }

    // goBILDA 5203 Series 1:1 Motor (6000 RPM) Specs
    // 28 Ticks / Revolution
    private static final double MOTOR_TICKS_PER_REV = 28.0;
    private static final double MOTOR_NO_LOAD_RPM = 6000.0;
    public static final double THEORETICAL_MAX_VELOCITY = (MOTOR_NO_LOAD_RPM / 60.0) * MOTOR_TICKS_PER_REV; // 2800.0 ticks/sec

    private static final double MIN_SPEED = 0.0;
    private static final double MAX_SPEED = THEORETICAL_MAX_VELOCITY;
    private static final double SPEED_CHANGE = 50.0;      // Gamepad2 bumpers
    private static final double SPEED_CHANGE_FINE = 5.0;  // Gamepad2 D-pad left/right
    public static double VELOCITY_TOLERANCE = 80.0; // Ticks/sec tolerance for speed ready (~170 RPM)

    // Distance (inches) -> flywheel speed (ticks/sec) lookup tables, SORTED by ascending distance.
    // Speed is linearly interpolated between neighbouring measured points (a piecewise curve through the data)
    // and clamped to the first/last point outside the measured range.
    // The 2-point defaults below reproduce the old linear curve until real measured data is entered.
    // Pollen: measured midpoints of the scoring band (min/max) - 30..50 in. TODO: extend beyond 50 in.
    public static double[] POLLEN_DISTANCES = {30.0, 35.0, 40.0, 44.0, 50.0};
    public static double[] POLLEN_SPEEDS = {940.0, 950.0, 960.0, 995.0, 1050.0};
    // Nectar: NOT yet measured (old linear placeholder)
    public static double[] NECTAR_DISTANCES = {20.0, 120.0};
    public static double[] NECTAR_SPEEDS = {1400.0, 2500.0};

    // Velocity PIDF Parameters for Flywheel Recovery & Control
    public static double KF = 1.0 / THEORETICAL_MAX_VELOCITY; // ~0.0003571
    public static double KP = 0.0015;
    public static double KI = 0.0001;
    public static double KD = 0.00005;
    public static double MAX_INTEGRAL = 0.2;

    public static double SHOOTER_SERVO_CLOSE_POS = 0.3;
    public static double SHOOTER_SERVO_OPEN_POS = 0.0;

    private final OpMode opMode;
    private final DcMotorEx shooterMotor;
    private final ServoImplEx shooterServo;
    private NormalizedColorSensor colorSensor;

    private final ElapsedTime elapsedTime;
    private final ElapsedTime buttonTimer;
    private final ElapsedTime pidTimer;

    private double manualSpeed = 0.0; // Default OFF (0 RPM) on startup
    private double targetSpeed = MIN_SPEED;
    private boolean autoSpeedEnabled = true;
    private BallType detectedBallType = BallType.UNKNOWN;

    private double currentDistanceInches = 0.0;
    private boolean hasTarget = false;

    private double lastError = 0.0;
    private double integral = 0.0;
    private double lastPidTime = 0.0;
    private double motorPower = 0.0;
    private double smoothedVelocity = 0.0; // display only: averages out the ~20 ticks/s encoder quantization

    private double shooterServoPos = SHOOTER_SERVO_CLOSE_POS;
    public Shooter(OpMode opMode) {
        this.opMode = opMode;
        this.elapsedTime = new ElapsedTime();
        this.buttonTimer = new ElapsedTime();
        this.pidTimer = new ElapsedTime();

        this.shooterMotor = this.opMode.hardwareMap.get(DcMotorEx.class, "shooter");
        this.shooterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        this.shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        this.shooterServo = this.opMode.hardwareMap.get(ServoImplEx.class, "shooter-servo");
        this.shooterServo.setPosition(0);

        this.colorSensor = this.opMode.hardwareMap.get(NormalizedColorSensor.class, "color");
        this.colorSensor.setGain(15.0f);
}

    public void setTargetDistance(double distanceInches, boolean hasTarget) {
        this.currentDistanceInches = distanceInches;
        this.hasTarget = hasTarget;
    }

    public void close() {
        shooterServoPos = SHOOTER_SERVO_CLOSE_POS;
    }

    public void open() {
        shooterServoPos = SHOOTER_SERVO_OPEN_POS;
    }

    /**
     * Calculates the desired target flywheel speed based on mode (AUTO vs MANUAL), distance, and detected ball color.
     */
    public double getDesiredTargetSpeed() {
        if (autoSpeedEnabled && hasTarget && currentDistanceInches > 0) {
            return calculateAutoSpeed(currentDistanceInches, detectedBallType);
        } else {
            return manualSpeed;
        }
    }

    /**
     * Called during FTC OpMode init_loop() to monitor pre-match speed & distance without powering the motor (FTC Rules Compliance).
     */
    public void initLoop() {
        detectedBallType = detectBallType();
        targetSpeed = getDesiredTargetSpeed();
        this.shooterMotor.setPower(0.0); // Motor MUST remain still during INIT phase per FTC Rules <GS03>
        this.opMode.telemetry.addData("Pre-Match Target RPM", "%.0f RPM (Dist: %.1f in)",
                (targetSpeed / MOTOR_TICKS_PER_REV) * 60.0, currentDistanceInches);
    }

    public void loop() {
        // Mode toggle: Gamepad1 X toggles auto/manual speed mode
        if (buttonTimer.seconds() > 0.3 && this.opMode.gamepad2.x) {
            buttonTimer.reset();
            autoSpeedEnabled = !autoSpeedEnabled;
        }

        // Manual speed: Gamepad2 bumpers = +/-50, Gamepad2 D-pad right/left = +/-5 (repeats every 0.15 s while held)
        if (elapsedTime.seconds() > 0.15) {
            double change = 0.0;
            if (this.opMode.gamepad2.right_bumper) {
                change = SPEED_CHANGE;
            } else if (this.opMode.gamepad2.left_bumper) {
                change = -SPEED_CHANGE;
            } else if (this.opMode.gamepad2.dpad_right) {
                change = SPEED_CHANGE_FINE;
            } else if (this.opMode.gamepad2.dpad_left) {
                change = -SPEED_CHANGE_FINE;
            }
            if (change != 0.0) {
                elapsedTime.reset();
                manualSpeed = Math.max(MIN_SPEED, Math.min(MAX_SPEED, manualSpeed + change));
            }
        }

        // Indexer Servo position control (Gamepad2 A = Feed/Fire, B = Reset)
        if (this.opMode.gamepad2.a) {
            open();
        } else {
            close();
        }
        this.shooterServo.setPosition(shooterServoPos);

        // Detect ball type using Color Sensor
        detectedBallType = detectBallType();

        // Compute desired target speed based on mode
        targetSpeed = getDesiredTargetSpeed();

        // Custom Velocity PIDF Control loop
        double currentTime = pidTimer.seconds();
        double elapsed = currentTime - lastPidTime;
        double dt = (elapsed > 0.0 && elapsed <= 0.2) ? elapsed : 0.02;

        double actualVelocity = this.shooterMotor.getVelocity();
        double error = targetSpeed - actualVelocity;
        smoothedVelocity += 0.1 * (actualVelocity - smoothedVelocity);

        if (targetSpeed <= 0.0) {
            motorPower = 0.0;
            integral = 0.0;
        } else {
            double feedforward = KF * targetSpeed;
            integral += error * dt;

            // Anti-windup integral clamp
            double maxI = (KI > 0) ? MAX_INTEGRAL / KI : 0.0;
            integral = Math.max(-maxI, Math.min(maxI, integral));

            double derivative = (error - lastError) / dt;
            motorPower = feedforward + (KP * error) + (KI * integral) + (KD * derivative);
            motorPower = Math.max(0.0, Math.min(1.0, motorPower));
        }

        lastError = error;
        lastPidTime = currentTime;

        this.shooterMotor.setPower(motorPower);

        // Detailed Shooter Flywheel Telemetry
        this.opMode.telemetry.addLine("--- SHOOTER FLYWHEEL & PIDF ---");
        this.opMode.telemetry.addData("Shooter Mode", autoSpeedEnabled ? "AUTO (G2 X Toggle)" : "MANUAL (G2 Bumpers +/-50, Dpad L/R +/-5)");
        // Shot distance shown next to speed so (distance, speed) pairs can be recorded for the curve
        this.opMode.telemetry.addData("Shot Distance", hasTarget ? String.format("%.1f in", currentDistanceInches) : "N/A");
        this.opMode.telemetry.addData("Detected Ball", detectedBallType.name());
        this.opMode.telemetry.addData("Target Speed", "%.1f ticks/s (%.1f RPM)", targetSpeed, (targetSpeed / MOTOR_TICKS_PER_REV) * 60.0);
        this.opMode.telemetry.addData("Actual Speed", "%.1f ticks/s (%.1f RPM)", actualVelocity, (actualVelocity / MOTOR_TICKS_PER_REV) * 60.0);
        this.opMode.telemetry.addData("Actual Speed (smoothed)", "%.1f ticks/s (error %.1f)", smoothedVelocity, targetSpeed - smoothedVelocity);
        this.opMode.telemetry.addData("Velocity Error", "%.1f ticks/s", error);
        this.opMode.telemetry.addData("Motor Power Output", "%.2f", motorPower);
        this.opMode.telemetry.addData("Shooter Speed Ready", isSpeedReady());
    }

    private BallType detectBallType() {
        if (colorSensor == null) {
            return BallType.UNKNOWN;
        }

        NormalizedRGBA colors = colorSensor.getNormalizedColors();
        float[] hsv = new float[3];
        Color.colorToHSV(colors.toColor(), hsv);

        float hue = hsv[0];
        float saturation = hsv[1];
        float value = hsv[2];

        // If brightness or saturation is too low, no ball present
        if (value < 0.05 || saturation < 0.2) {
            return BallType.POLLEN;
        }

        // Pollen: Yellow ball (Hue approx 35 to 85)
        if (hue >= 35.0f && hue <= 85.0f) {
            return BallType.POLLEN;
        }
        // Nectar: Red ball (Hue 0 to 25 or 330 to 360) or Blue ball (Hue 180 to 260)
        if ((hue >= 0.0f && hue <= 25.0f) || (hue >= 330.0f && hue <= 360.0f) || (hue >= 180.0f && hue <= 260.0f)) {
            return BallType.NECTAR;
        }

        return BallType.POLLEN;
    }

    public double calculateAutoSpeed(double distanceInches, BallType ballType) {
        double speed = (ballType == BallType.NECTAR)
                ? interpolate(NECTAR_DISTANCES, NECTAR_SPEEDS, distanceInches)
                : interpolate(POLLEN_DISTANCES, POLLEN_SPEEDS, distanceInches);
        return Math.max(MIN_SPEED, Math.min(MAX_SPEED, speed));
    }

    /**
     * Piecewise-linear interpolation through (xs[i], ys[i]). xs must be sorted ascending.
     * Values outside the table are clamped to the end points (never extrapolated).
     */
    public static double interpolate(double[] xs, double[] ys, double x) {
        int n = Math.min(xs.length, ys.length);
        if (n == 0) return 0.0;
        if (n == 1 || x <= xs[0]) return ys[0];
        if (x >= xs[n - 1]) return ys[n - 1];
        for (int i = 1; i < n; i++) {
            if (x <= xs[i]) {
                double x0 = xs[i - 1];
                double x1 = xs[i];
                if (x1 - x0 <= 1e-9) return ys[i];
                double t = (x - x0) / (x1 - x0);
                return ys[i - 1] + t * (ys[i] - ys[i - 1]);
            }
        }
        return ys[n - 1];
    }

    /**
     * Returns true if the shooter motor is active (targetSpeed > 0) and its velocity is within VELOCITY_TOLERANCE of target speed.
     */
    public boolean isSpeedReady() {
        return isAtSpeed(VELOCITY_TOLERANCE);
    }

    /**
     * Returns true if the shooter motor is active (targetSpeed > 0) and actual velocity is within toleranceTicksPerSec of target.
     */
    public boolean isAtSpeed(double toleranceTicksPerSec) {
        if (targetSpeed <= 0.0) {
            return false; // Not ready if shooter is turned off / idle
        }
        return Math.abs(this.shooterMotor.getVelocity() - targetSpeed) <= toleranceTicksPerSec;
    }

    /**
     * Returns true if the shooter motor is active and actual RPM is within toleranceRPM of target RPM.
     */
    public boolean isAtSpeedRPM(double toleranceRPM) {
        double toleranceTicksPerSec = (toleranceRPM / 60.0) * MOTOR_TICKS_PER_REV;
        return isAtSpeed(toleranceTicksPerSec);
    }

    /**
     * Returns current velocity error in RPM (Actual RPM - Target RPM).
     */
    public double getVelocityErrorRPM() {
        double errorTicksPerSec = this.shooterMotor.getVelocity() - targetSpeed;
        return (errorTicksPerSec / MOTOR_TICKS_PER_REV) * 60.0;
    }

    public BallType getDetectedBallType() {
        return detectedBallType;
    }

    public double getTargetSpeed() {
        return targetSpeed;
    }

    public boolean isAutoSpeedEnabled() {
        return autoSpeedEnabled;
    }

    public void setAutoSpeedEnabled(boolean enabled) {
        this.autoSpeedEnabled = enabled;
    }

    /**
     * Releases shooter flywheel motor and indexer servo when stopping the application.
     */
    public void stop() {
        if (this.shooterMotor != null) {
            this.shooterMotor.setPower(0.0);
        }
        if (this.shooterServo != null) {
            this.shooterServo.setPwmDisable();
        }
    }

    public Command openCommand() {
        return Commands.instant(this::open);
    }

    public Command closeCommand() {
        return Commands.instant(this::close);
    }

    public Command fireCommand() {
        return Groups.sequential(
                Commands.waitUntil(this::isSpeedReady),
                Commands.instant(this::open),
                Commands.waitMs(1500),
                Commands.instant(this::close)
        );
    }
}
