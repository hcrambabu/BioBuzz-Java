package org.firstinspires.ftc.teamcode.wildcat.robot;

import android.graphics.Color;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Configurable
public class Shooter {

    public enum BallType {
        POLLEN,  // Yellow ball (lighter weight)
        NECTAR,  // Red or Blue ball (heavier weight)
        UNKNOWN  // No ball detected / ambiguous
    }

    private enum IndexerState {
        IDLE_CLOSED,
        PULSING_OPEN,
        RECOVERING_CLOSED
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
    public static double[] POLLEN_DISTANCES = {30.0, 35.0, 38.0, 47.0, 50.0};
    public static double[] POLLEN_SPEEDS = {980, 1010, 1020, 1100, 1120};
    // Nectar: NOT yet measured (old linear placeholder)
    public static double[] NECTAR_DISTANCES = {20.0, 120.0};
    public static double[] NECTAR_SPEEDS = {1400.0, 2500.0};

    // Velocity PIDF Parameters for Flywheel Recovery & Control (voltage-compensated to NOMINAL_VOLTAGE)
    public static double NOMINAL_VOLTAGE = 12.0;
    public static double KS = 0.03;                           // Static friction feedforward offset (at 12V)
    public static double KF = 1.0 / THEORETICAL_MAX_VELOCITY; // ~0.0003571 (at 12V)
    public static double KP = 0.0014;
    public static double KP_RECOVERY = 0.0024;                // Boosted gain when speed drops during ball launch
    public static double KI = 0.0004;
    public static double KD = 0.0;                            // Zeroed to avoid amplifying 28 CPR (20 ticks/s) quantization noise
    public static double I_ZONE = 120.0;                      // Only accumulate integral within +/-120 ticks/s to prevent spin-up overshoot
    public static double MAX_INTEGRAL = 0.10;                 // Anti-windup cap on I-term power contribution
    public static double VELOCITY_FILTER_ALPHA = 0.35;        // Smoothing factor for 20 ticks/s encoder quantization

    // Servo Lever (Indexer) Pulse-and-Recover Gating Parameters
    public static double SHOOTER_SERVO_CLOSE_POS = 0.4;
    public static double SHOOTER_SERVO_OPEN_POS = 0.0;
    public static boolean GATED_SHOOTING_ENABLED = false;      // Hold G2 A for speed-gated single-ball pulses; G2 B forces manual open
    public static long INDEXER_PULSE_MS = 130;                // 130ms open pulse so exactly 1 ball feeds per pulse
    public static long INDEXER_CLOSE_SETTLE_MS = 180;         // 180ms closed dwell between balls for Ball 3/4 gravity feed
    public static long SPEED_SETTLE_MS = 20;                  // Flywheel must stay inside tolerance band for this long before firing
    public static int AUTO_SHOT_COUNT = 4;                    // Number of gated shots in Autonomous fireCommand()
    public static long AUTO_SHOT_WAIT_DEADLINE_MS = 400;      // 400ms speed recovery deadline per shot

    private final OpMode opMode;
    private final DcMotorEx shooterMotor;
    private final ServoImplEx shooterServo;
    private final VoltageSensor voltageSensor;
    private NormalizedColorSensor colorSensor;

    private final ElapsedTime elapsedTime;
    private final ElapsedTime buttonTimer;
    private final ElapsedTime pidTimer;
    private final ElapsedTime voltageTimer;
    private final ElapsedTime speedReadyTimer;
    private final ElapsedTime indexerTimer;

    private double manualSpeed = 0.0; // Default OFF (0 RPM) on startup
    private double targetSpeed = MIN_SPEED;
    private double lastTargetSpeed = MIN_SPEED;
    private boolean autoSpeedEnabled = true;
    private BallType detectedBallType = BallType.UNKNOWN;

    private double currentDistanceInches = 0.0;
    private boolean hasTarget = false;

    private double lastError = 0.0;
    private double integral = 0.0;
    private double lastPidTime = 0.0;
    private double motorPower = 0.0;
    private double cachedVoltage = NOMINAL_VOLTAGE;
    private double smoothedVelocity = 0.0; // Filters out the ~20 ticks/s 28-CPR encoder quantization
    private boolean speedSettled = false;

    private double shooterServoPos = SHOOTER_SERVO_CLOSE_POS;
    private IndexerState indexerState = IndexerState.IDLE_CLOSED;
    private final boolean isAuto;

    public Shooter(OpMode opMode) {
        this.opMode = opMode;
        this.isAuto = this.opMode.getClass().isAnnotationPresent(Autonomous.class);
        this.elapsedTime = new ElapsedTime();
        this.buttonTimer = new ElapsedTime();
        this.pidTimer = new ElapsedTime();
        this.voltageTimer = new ElapsedTime();
        this.speedReadyTimer = new ElapsedTime();
        this.indexerTimer = new ElapsedTime();

        this.shooterMotor = this.opMode.hardwareMap.get(DcMotorEx.class, "shooter");
        this.shooterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        this.shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        this.shooterServo = this.opMode.hardwareMap.get(ServoImplEx.class, "shooter-servo");
        close();
        this.shooterServo.setPosition(shooterServoPos);

        this.voltageSensor = this.opMode.hardwareMap.voltageSensor.iterator().hasNext()
                ? this.opMode.hardwareMap.voltageSensor.iterator().next()
                : null;
        if (this.voltageSensor != null) {
            double v = this.voltageSensor.getVoltage();
            if (v > 6.0 && v < 16.0) {
                this.cachedVoltage = v;
            }
        }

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
        // Mode toggle: Gamepad2 X toggles auto/manual speed mode (TeleOp only)
        if (!isAuto && this.opMode.gamepad2 != null && buttonTimer.seconds() > 0.3 && this.opMode.gamepad2.x) {
            buttonTimer.reset();
            autoSpeedEnabled = !autoSpeedEnabled;
        }

        // Manual speed: Gamepad2 bumpers = +/-50, Gamepad2 D-pad right/left = +/-5 (TeleOp only)
        if (!isAuto && this.opMode.gamepad2 != null && elapsedTime.seconds() > 0.15) {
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

        // Detect ball type using Color Sensor
        detectedBallType = detectBallType();

        // Compute desired target speed based on mode
        targetSpeed = getDesiredTargetSpeed();

        // Periodically refresh battery voltage for feedforward compensation (every 150ms)
        if (voltageSensor != null && voltageTimer.seconds() >= 0.15) {
            voltageTimer.reset();
            double v = voltageSensor.getVoltage();
            if (v > 6.0 && v < 16.0) {
                cachedVoltage = v;
            }
        }
        double voltageScale = NOMINAL_VOLTAGE / cachedVoltage;

        // Custom Voltage-Compensated Velocity PIDF Control loop with iZone anti-windup
        double currentTime = pidTimer.seconds();
        double elapsed = currentTime - lastPidTime;
        double dt = (elapsed > 0.0 && elapsed <= 0.2) ? elapsed : 0.02;

        double actualVelocity = this.shooterMotor.getVelocity();
        double error = targetSpeed - actualVelocity;
        double alpha = Math.max(0.05, Math.min(1.0, VELOCITY_FILTER_ALPHA));
        smoothedVelocity += alpha * (actualVelocity - smoothedVelocity);

        if (targetSpeed <= 0.0) {
            motorPower = 0.0;
            integral = 0.0;
            speedSettled = false;
            speedReadyTimer.reset();
        } else {
            if (Math.abs(targetSpeed - lastTargetSpeed) > 150.0) {
                integral = 0.0;
            }

            double feedforward = KS + (KF * targetSpeed);
            // Apply boosted recovery gain when velocity drops during ball launch
            double activeKP = (error > 0.0) ? KP_RECOVERY : KP;

            // Conditional integration (iZone + saturation guard) to prevent spin-up overshoot
            if (Math.abs(error) <= I_ZONE) {
                double tentativeOutput = (feedforward + (activeKP * error) + (KI * integral)) * voltageScale;
                boolean saturatingHigh = tentativeOutput >= 1.0 && error > 0.0;
                boolean saturatingLow = tentativeOutput <= 0.0 && error < 0.0;
                if (!saturatingHigh && !saturatingLow) {
                    integral += error * dt;
                    double maxI = (KI > 0.0) ? MAX_INTEGRAL / KI : 0.0;
                    integral = Math.max(-maxI, Math.min(maxI, integral));
                }
            } else {
                integral = 0.0;
            }

            double derivative = (KD > 0.0) ? (error - lastError) / dt : 0.0;
            double rawPower = feedforward + (activeKP * error) + (KI * integral) + (KD * derivative);
            motorPower = Math.max(0.0, Math.min(1.0, rawPower * voltageScale));

            // Track whether smoothed velocity has settled inside the tight tolerance window
            double smoothedErr = smoothedVelocity - targetSpeed;
            boolean inBand = smoothedErr >= -LOWER_VELOCITY_TOLERANCE && smoothedErr <= UPPER_VELOCITY_TOLERANCE;
            if (!inBand) {
                speedReadyTimer.reset();
                speedSettled = false;
            } else if (speedReadyTimer.milliseconds() >= SPEED_SETTLE_MS) {
                speedSettled = true;
            }
        }

        lastError = error;
        lastTargetSpeed = targetSpeed;
        lastPidTime = currentTime;

        this.shooterMotor.setPower(motorPower);

        // Indexer Servo Lever Control (TeleOp only; Auto drives servo via fireCommand())
        if (!isAuto && this.opMode.gamepad2 != null) {
            if (this.opMode.gamepad2.b) {
                // Emergency manual override: hold G2 B to force lever open regardless of flywheel speed
                indexerState = IndexerState.IDLE_CLOSED;
                open();
            } else if (!GATED_SHOOTING_ENABLED) {
                indexerState = IndexerState.IDLE_CLOSED;
                if (this.opMode.gamepad2.a) {
                    open();
                } else {
                    close();
                }
            } else {
                updateTeleOpGatedIndexer(this.opMode.gamepad2.a);
            }
        }
        this.shooterServo.setPosition(shooterServoPos);

        // Detailed Shooter Flywheel Telemetry
        this.opMode.telemetry.addLine("--- SHOOTER FLYWHEEL & PIDF ---");
        this.opMode.telemetry.addData("Shooter Mode", autoSpeedEnabled ? "AUTO (G2 X Toggle)" : "MANUAL (G2 Bumpers +/-50, Dpad L/R +/-5)");
        // Shot distance shown next to speed so (distance, speed) pairs can be recorded for the curve
        this.opMode.telemetry.addData("Shot Distance", hasTarget ? String.format("%.1f in", currentDistanceInches) : "N/A");
        this.opMode.telemetry.addData("Detected Ball", detectedBallType.name());
        this.opMode.telemetry.addData("Target Speed", "%.1f ticks/s (%.1f RPM)", targetSpeed, (targetSpeed / MOTOR_TICKS_PER_REV) * 60.0);
        this.opMode.telemetry.addData("Actual Speed", "%.1f ticks/s (%.1f RPM)", actualVelocity, (actualVelocity / MOTOR_TICKS_PER_REV) * 60.0);
        this.opMode.telemetry.addData("Actual Speed (smoothed)", "%.1f ticks/s (error %.1f)", smoothedVelocity, targetSpeed - smoothedVelocity);
        this.opMode.telemetry.addData("Velocity Error / I-Term", "%.1f ticks/s | I=%.3f | V=%.2fV", error, KI * integral, cachedVoltage);
        this.opMode.telemetry.addData("Motor Power Output", "%.2f", motorPower);
        this.opMode.telemetry.addData("Shooter Ready / Lever", "%b | %s", isSpeedReady(), indexerState.name());
    }

    /**
     * Pulse-and-recover servo lever gating for TeleOp:
     * Opens for INDEXER_PULSE_MS only when flywheel is settled at target speed, then closes for at least
     * INDEXER_CLOSE_SETTLE_MS and waits for flywheel recovery before releasing the next ball.
     */
    private void updateTeleOpGatedIndexer(boolean fireRequested) {
        switch (indexerState) {
            case IDLE_CLOSED:
                close();
                if (fireRequested && isSpeedReady()) {
                    indexerState = IndexerState.PULSING_OPEN;
                    indexerTimer.reset();
                    open();
                }
                break;

            case PULSING_OPEN:
                open();
                if (indexerTimer.milliseconds() >= INDEXER_PULSE_MS) {
                    close();
                    indexerTimer.reset();
                    indexerState = fireRequested ? IndexerState.RECOVERING_CLOSED : IndexerState.IDLE_CLOSED;
                }
                break;

            case RECOVERING_CLOSED:
                close();
                if (!fireRequested) {
                    indexerState = IndexerState.IDLE_CLOSED;
                } else if (indexerTimer.milliseconds() >= INDEXER_CLOSE_SETTLE_MS && isSpeedReady()) {
                    indexerState = IndexerState.PULSING_OPEN;
                    indexerTimer.reset();
                    open();
                }
                break;
        }
    }

    private BallType detectBallType() {
        return BallType.POLLEN;

//        if (colorSensor == null) {
//            return BallType.UNKNOWN;
//        }
//
//        NormalizedRGBA colors = colorSensor.getNormalizedColors();
//        float[] hsv = new float[3];
//        Color.colorToHSV(colors.toColor(), hsv);
//
//        float hue = hsv[0];
//        float saturation = hsv[1];
//        float value = hsv[2];
//
//        // If brightness or saturation is too low, no ball present
//        if (value < 0.05 || saturation < 0.2) {
//            return BallType.POLLEN;
//        }
//
//        // Pollen: Yellow ball (Hue approx 35 to 85)
//        if (hue >= 35.0f && hue <= 85.0f) {
//            return BallType.POLLEN;
//        }
//        // Nectar: Red ball (Hue 0 to 25 or 330 to 360) or Blue ball (Hue 180 to 260)
//        if ((hue >= 0.0f && hue <= 25.0f) || (hue >= 330.0f && hue <= 360.0f) || (hue >= 180.0f && hue <= 260.0f)) {
//            return BallType.NECTAR;
//        }
//
//        return BallType.POLLEN;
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

    public static double LOWER_VELOCITY_TOLERANCE = 80.0;  // Must be within 80 ticks/s (~170 RPM) below target
    public static double UPPER_VELOCITY_TOLERANCE = 250.0; // Can be up to 250 ticks/s above target (normal overshoot)

    /**
     * Returns true if the shooter motor is active and its velocity is at least (targetSpeed - LOWER_VELOCITY_TOLERANCE).
     */
    public boolean isSpeedReady() {
        if (targetSpeed <= 0.0) return true;
        double vel = this.shooterMotor.getVelocity();
        return vel >= (targetSpeed - LOWER_VELOCITY_TOLERANCE);
    }

    /**
     * Returns true if actual velocity is between (targetSpeed - lowerTolerance) and (targetSpeed + upperTolerance).
     */
    public boolean isAtSpeed(double lowerTolerance, double upperTolerance) {
        if (targetSpeed <= 0.0) {
            return true;
        }
        double error = this.shooterMotor.getVelocity() - targetSpeed;
        return error >= -lowerTolerance && error <= upperTolerance;
    }

    public boolean isAtSpeed(double toleranceTicksPerSec) {
        return isAtSpeed(toleranceTicksPerSec, UPPER_VELOCITY_TOLERANCE);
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

    /**
     * Fires a single ball: waits until flywheel velocity is ready (or until AUTO_SHOT_WAIT_DEADLINE_MS timeout),
     * pulses the servo lever open for INDEXER_PULSE_MS, then closes and dwells for INDEXER_CLOSE_SETTLE_MS.
     */
    public Command fireSingleBallCommand() {
        return Groups.sequential(
                Groups.race(
                        Commands.waitUntil(this::isSpeedReady),
                        Commands.waitMs(AUTO_SHOT_WAIT_DEADLINE_MS)
                ),
                Commands.instant(this::open),
                Commands.waitMs(INDEXER_PULSE_MS),
                Commands.instant(this::close),
                Commands.waitMs(INDEXER_CLOSE_SETTLE_MS)
        );
    }

    /**
     * Firing command for multiple balls: pulses the servo lever once per ball so the flywheel
     * recovers to the exact same velocity before every shot.
     */
    public Command fireCommand(int shotCount) {
        Command[] shots = new Command[Math.max(1, shotCount)];
        for (int i = 0; i < shots.length; i++) {
            shots[i] = fireSingleBallCommand();
        }
        return Groups.sequential(shots);
    }

    /**
     * Default Autonomous firing command: shoots AUTO_SHOT_COUNT (4) speed-gated balls sequentially.
     */
    public Command fireCommand() {
        return fireCommand(AUTO_SHOT_COUNT);
    }
}
