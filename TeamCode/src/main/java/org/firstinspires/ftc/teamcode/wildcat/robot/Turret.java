package org.firstinspires.ftc.teamcode.wildcat.robot;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.List;

/**
 * Vision + odometry guided turret.
 *
 * Angle conventions:
 *  - Field / Pedro headings: degrees CCW from +X (standard math convention).
 *  - Turret relative angle: degrees CLOCKWISE (right) from robot front. Positive servo power = right = ticks increase.
 *  - So the field direction the turret/camera points at is: robotHeading - turretRelativeAngle.
 *
 * Control strategy (every loop):
 *  1. Odometry aim: compute the turret angle that points at the target Hive center from the Pedro pose.
 *     This always works (even with no tag in view) and is what keeps the turret on target while driving.
 *  2. Vision refinement: if tags from the target Hive are visible, the setpoint becomes
 *     currentTurretAngle + txCenter (exact correction from the camera).
 *  3. One position PID on the turret encoder drives to the setpoint, plus a velocity feedforward equal to
 *     how fast the odometry aim angle is changing (robot spin + translation) so the turret leads the motion.
 */
@Configurable
public class Turret {

    private final static int PIPELINE = 0;

    // 54:10 Gear Ratio (5.4 Motor/Encoder Turns = 1 Full Turret Turn)
    public static final double GEAR_RATIO = 54.0 / 10.0;                 // 5.4:1
    public static final double ENCODER_CPR = 8192.0;                      // 8192 counts per encoder revolution
    public static final double TURRET_TICKS_PER_REV = ENCODER_CPR * GEAR_RATIO; // 44,236.8 ticks per full 360 deg turret turn
    public static final double TICKS_PER_DEGREE = TURRET_TICKS_PER_REV / 360.0; // 122.88 ticks / degree

    public static final int CENTER_TICKS = 0;                             // Straight forward = 0 ticks (Magnetic switch)
    public static final int HALF_TURN_TICKS = (int) (180.0 * TICKS_PER_DEGREE); // 22,118 ticks (180 deg)
    public static final int FULL_TURN_TICKS = (int) (360.0 * TICKS_PER_DEGREE); // 44,236 ticks (360 deg)

    public static final int MIN_ALLOWED_TICKS = -HALF_TURN_TICKS;         // Left -180 degrees (-22,118 ticks)
    public static final int MAX_ALLOWED_TICKS = HALF_TURN_TICKS;          // Right +180 degrees (+22,118 ticks)

    // Camera offset: 88.5 mm = 3.48425 inches behind the turret rotation axis (assumed at robot center)
    public static final double LIMELIGHT_OFFSET_BEHIND_CENTER_INCHES = 88.5 / 25.4;

    // Hive (target) field locations, Pedro coordinates in inches
    public static final double RED_HIVE_X = 60.0;
    public static final double BLUE_HIVE_X = 84.0;
    public static final double AUDIENCE_HIVE_Y = 59.25; // Corrected: Audience Hive Center Y
    public static final double BACK_HIVE_Y = 84.75;     // Corrected: Back Hive Center Y (144 - 59.25)

    // Turret position controller (error in degrees -> CR servo power)
    public static double KP = 0.035;
    public static double KI = 0.001;
    public static double KD = 0.003;
    public static double MAX_INTEGRAL_POWER = 0.15;   // anti-windup cap on the I term contribution
    // Velocity feedforward: power per deg/s of required turret motion (robot spin + driving around the target)
    public static double K_VELOCITY_FF = 0.0025;
    public static double VELOCITY_FF_FILTER = 0.5;    // low-pass alpha (0..1); lower = smoother but laggier
    public static double DEADBAND_DEG = 1.0;          // turret stops correcting once error is inside this...
    public static double SETTLE_EXIT_DEG = 2.0;       // ...and only resumes once error exceeds this (hysteresis, stops twitching)
    public static double FF_MIN_RATE_DEG_PER_SEC = 3.0; // ignore aim-rate noise below this when the robot is still
    public static double MAX_TURRET_POWER = 0.8;
    public static double HOMING_POWER = 0.25;         // Search power for magnetic switch
    public static double SETPOINT_LIMIT_MARGIN_DEG = 2.0; // keep setpoints this far inside the +/-180 soft limits

    // Vision / distance options
    public static double HIVE_TAG_MATCH_TOLERANCE_IN = 10.0; // tag must be within this X distance of the target Hive center
    public static boolean USE_ODOMETRY_DISTANCE = true;     // shooter distance from Pedro pose (true) or Limelight ty (false)
    public static boolean ENABLE_VISION_POSE_CORRECTION = false; // nudge Pedro pose toward the AprilTag-derived pose
    public static double POSE_CORRECTION_GAIN = 0.1;        // fraction of the error applied per loop
    public static double POSE_CORRECTION_MAX_JUMP_IN = 12.0; // reject vision poses further than this from odometry
    // Vision correction of the odometry aim (kept after tags drop out, so no jump between vision/odometry)
    public static double VISION_OFFSET_FILTER = 0.3;   // low-pass alpha per loop (0..1)
    public static double MAX_VISION_OFFSET_DEG = 15.0; // bigger disagreement = odometry is badly off, aim by vision directly
    public static double AIM_TRIM_OFFSET_DEG = 2.5;     // Optional manual trim offset (degrees) for fine tuning shot alignment

    // Distance Calculation parameters (inches & degrees)
    public static double CAMERA_HEIGHT_INCHES = 13.7795;
    public static double TARGET_HEIGHT_INCHES = 59.55;
    public static double CAMERA_MOUNT_ANGLE_DEG = 52.0;

    private final OpMode opMode;
    private final CRServoImplEx turretServo;
    private final DcMotorEx revEncoder;
    private final Limelight3A limelight;
    private final IMU imu;
    private final DigitalChannel megSwitch;

    // goBILDA PWM RGB Indicator Light
    private Servo goBildaRgbServo = null;

    private final ElapsedTime timer;
    private final ElapsedTime buttonTimer;

    private boolean autoAlignEnabled = true;
    private boolean targetVisible = false;
    private boolean isAligned = false;
    private boolean isHomed = false;

    private double txRaw = 0.0;
    private double txCenter = 0.0;
    private double ty = 0.0;
    private double distanceInches = 0.0;          // Limelight (ty based) distance to the tag(s)
    private double odometryDistanceInches = 0.0;  // Pedro pose distance to the target Hive center
    private boolean hasOdometryDistance = false;
    private int fiducialId = -1;
    private int visibleHiveTagCount = 0;
    private String rawVisionStatus = "";

    private double lastError = 0.0;
    private double integral = 0.0;
    private double lastTime = 0.0;
    private boolean settled = false;
    private double visionOffsetDeg = 0.0;
    private boolean hasVisionOffset = false;

    private double poseAimDeg = 0.0;
    private double lastPoseAimDeg = 0.0;
    private boolean hasLastPoseAim = false;
    private double aimRateDegPerSec = 0.0;
    private double setpointDeg = 0.0;

    private int homingDirection = 1; // 1 for right, -1 for left
    private int homingStartPos = 0;
    private int lastHomingPos = 0;
    private double lastHomingTime = 0.0;
    private double homingStartTime = -1.0;
    private final boolean isAuto;

    public Turret(OpMode opMode) {
        this.opMode = opMode;
        this.isAuto = this.opMode.getClass().isAnnotationPresent(Autonomous.class);
        this.timer = new ElapsedTime();
        this.buttonTimer = new ElapsedTime();

        this.turretServo = this.opMode.hardwareMap.get(CRServoImplEx.class, "turret");
        this.revEncoder = this.opMode.hardwareMap.get(DcMotorEx.class, "rev-encoder");
        this.revEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        this.revEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        limelight = this.opMode.hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(PIPELINE);
        limelight.start();

        imu = this.opMode.hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot revHubOrientationOnRobot = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD
        );
        imu.initialize(new IMU.Parameters(revHubOrientationOnRobot));

        this.megSwitch = this.opMode.hardwareMap.get(DigitalChannel.class, "magnetic");
        this.megSwitch.setMode(DigitalChannel.Mode.INPUT);
        this.goBildaRgbServo = this.opMode.hardwareMap.get(Servo.class, "rgb-light");

        isHomed = false;
        homingStartPos = revEncoder.getCurrentPosition();
    }

    private boolean isMagSwitchPressed() {
        return !this.megSwitch.getState();
    }

    /**
     * Homing via Magnetic Switch during init_loop():
     * Slowly sweeps right until magnetic switch is pressed (or until physical end stop is reached).
     * If a physical end stop / stall is detected, it reverses direction and sweeps left.
     * Resets revEncoder to 0 when magnetic switch is triggered at straight forward (0 deg).
     */
    public void initLoop() {
        if (isHomed) {
            // Update Limelight vision and RGB indicator light in init_loop so drivers see green alignment in INIT!
            Pose robotPose = OpModeStorage.getStartPose(OpModeStorage.startPosition);
            double robotHeadingDeg = Math.toDegrees(robotPose.heading());
            double currentTurretDeg = getTurretRelativeAngleDeg();
            double cameraFieldDeg = robotHeadingDeg - currentTurretDeg;
            double[] targetHive = getTargetHiveCenter(robotPose, OpModeStorage.alliance);
            updateVision(null, true, targetHive, cameraFieldDeg);
            double error = (currentTurretDeg + txCenter + AIM_TRIM_OFFSET_DEG) - currentTurretDeg;
            updateIndicatorLight(targetVisible && Math.abs(error) <= DEADBAND_DEG, error, targetVisible);

            this.opMode.telemetry.addData("Turret Homing", "HOMED OK at Straight Center! Pos: %d ticks (%.1f deg)",
                    revEncoder.getCurrentPosition(), getTurretRelativeAngleDeg());
            return;
        }

        // Check if magnetic switch is triggered (Straight Center = 0 deg)
        if (isMagSwitchPressed()) {
            this.turretServo.setPower(0.0);
            this.revEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            this.revEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            isHomed = true;
            this.opMode.telemetry.addData("Turret Homing", "COMPLETE! Magnetic Switch Triggered (Zeroed Straight Ahead).");
            return;
        }

        double now = timer.seconds();

        // Initialize homing start timers on first loop pass
        if (homingStartTime < 0.0) {
            homingStartTime = now;
            lastHomingTime = now;
            lastHomingPos = revEncoder.getCurrentPosition();
            homingStartPos = lastHomingPos;
        }

        if (now - lastHomingTime > 0.15) {
            int currentPos = revEncoder.getCurrentPosition();
            int deltaPos = Math.abs(currentPos - lastHomingPos);

            // Stall detection: Enable only after 0.5s acceleration grace period in the active direction
            if (now - homingStartTime > 0.5 && deltaPos < 5) {
                homingDirection = -homingDirection; // Reverse direction on true mechanical hard stop
                homingStartTime = now;              // Reset acceleration grace period for new direction
            } else {
                int travelFromStart = currentPos - homingStartPos;
                if (homingDirection == 1 && travelFromStart >= HALF_TURN_TICKS) {
                    homingDirection = -1;
                    homingStartTime = now;
                } else if (homingDirection == -1 && travelFromStart <= -FULL_TURN_TICKS) {
                    homingDirection = 1;
                    homingStartTime = now;
                }
            }

            lastHomingPos = currentPos;
            lastHomingTime = now;
        }

        this.turretServo.setPower(homingDirection * HOMING_POWER);
        this.opMode.telemetry.addData("Turret Homing", "SEARCHING MAG SWITCH (%s)... Pos: %d ticks",
                (homingDirection > 0 ? "RIGHT" : "LEFT"), revEncoder.getCurrentPosition());
    }

    public void loop() {
        loop(null);
    }

    public void loop(Follower follower) {
        // If not homed yet, run homing step
        if (!isHomed) {
            initLoop();
            return;
        }

        // Toggle auto-align mode using Gamepad2 Y button with debounce (TeleOp only)
        if (!isAuto && this.opMode.gamepad2 != null && buttonTimer.seconds() > 0.3 && this.opMode.gamepad2.y) {
            buttonTimer.reset();
            autoAlignEnabled = !autoAlignEnabled;
        }

        double now = timer.seconds();
        double dt = now - lastTime;
        if (dt <= 0.0 || dt > 0.2) dt = 0.02;
        lastTime = now;

        boolean hasPose = (follower != null);
        Pose robotPose = hasPose ? follower.pose() : new Pose(72, 72, 0);
        double robotHeadingDeg = Math.toDegrees(robotPose.heading());
        double currentTurretDeg = getTurretRelativeAngleDeg();
        double cameraFieldDeg = robotHeadingDeg - currentTurretDeg; // field direction the camera is looking

        double[] targetHive = getTargetHiveCenter(robotPose, OpModeStorage.alliance);

        // ---- 1. Odometry aim + velocity feedforward ----
        if (hasPose) {
            double dx = targetHive[0] - robotPose.x();
            double dy = targetHive[1] - robotPose.y();
            double fieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));
            poseAimDeg = normalizeAngleDeg(robotHeadingDeg - fieldAngleDeg);
            odometryDistanceInches = Math.hypot(dx, dy);
            hasOdometryDistance = true;

            // How fast the required turret angle is changing (robot rotation + translation around the target)
            if (hasLastPoseAim) {
                double rate = normalizeAngleDeg(poseAimDeg - lastPoseAimDeg) / dt;
                aimRateDegPerSec += VELOCITY_FF_FILTER * (rate - aimRateDegPerSec);
            }
            lastPoseAimDeg = poseAimDeg;
            hasLastPoseAim = true;
        } else {
            hasOdometryDistance = false;
            hasLastPoseAim = false;
            // Fallback: IMU yaw rate. Chassis turning CCW (+) means the turret must turn RIGHT (+) to hold aim.
            aimRateDegPerSec = imu.getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;
        }
        double velocityFeedforward = (Math.abs(aimRateDegPerSec) < FF_MIN_RATE_DEG_PER_SEC)
                ? 0.0 : K_VELOCITY_FF * aimRateDegPerSec;

        // ---- 2. Vision (only tags that belong to the Hive we are aiming at) ----
        updateVision(follower, hasPose, targetHive, cameraFieldDeg);

        // ---- 3. Setpoint ----
        // Setpoint = odometry aim + vision correction. Vision updates the correction while tags are visible;
        // when tags drop out the last correction is kept, so the setpoint does not jump.
        boolean haveSetpoint = true;
        boolean directVision = false;
        if (hasPose) {
            if (targetVisible) {
                double measuredOffset = normalizeAngleDeg(currentTurretDeg + txCenter - poseAimDeg);
                if (Math.abs(measuredOffset) <= MAX_VISION_OFFSET_DEG) {
                    visionOffsetDeg = hasVisionOffset
                            ? visionOffsetDeg + VISION_OFFSET_FILTER * (measuredOffset - visionOffsetDeg)
                            : measuredOffset;
                    hasVisionOffset = true;
                } else {
                    directVision = true; // odometry disagrees a lot: trust the camera this loop
                }
            }
            setpointDeg = (directVision
                    ? currentTurretDeg + txCenter
                    : poseAimDeg + (hasVisionOffset ? visionOffsetDeg : 0.0)) + AIM_TRIM_OFFSET_DEG;
        } else if (targetVisible) {
            setpointDeg = currentTurretDeg + txCenter;
        } else {
            haveSetpoint = false;
        }
        double limit = 180.0 - SETPOINT_LIMIT_MARGIN_DEG;
        setpointDeg = Math.max(-limit, Math.min(limit, normalizeAngleDeg(setpointDeg)));

        double manualRight = (!isAuto && this.opMode.gamepad2 != null) ? this.opMode.gamepad2.right_trigger : 0.0;
        double manualLeft = (!isAuto && this.opMode.gamepad2 != null) ? this.opMode.gamepad2.left_trigger : 0.0;
        double turretPower;
        double error = setpointDeg - currentTurretDeg;

        // Manual override takes precedence over auto tracking
        if (manualRight > 0.05) {
            turretPower = manualRight;
            isAligned = false;
            integral = 0.0;
        } else if (manualLeft > 0.05) {
            turretPower = -manualLeft;
            isAligned = false;
            integral = 0.0;
        } else if (autoAlignEnabled && haveSetpoint) {
            // Hysteresis: settle inside DEADBAND_DEG, only start correcting again past SETTLE_EXIT_DEG
            if (Math.abs(error) <= DEADBAND_DEG) {
                settled = true;
            } else if (Math.abs(error) > SETTLE_EXIT_DEG) {
                settled = false;
            }

            if (settled) {
                // On target: only feedforward, so the turret keeps up with robot motion without hunting
                turretPower = velocityFeedforward;
                integral = 0.0;
                isAligned = targetVisible;
            } else {
                isAligned = false;
                integral += error * dt;
                double maxI = (KI > 0) ? MAX_INTEGRAL_POWER / KI : 0.0;
                integral = Math.max(-maxI, Math.min(maxI, integral));
                double derivative = (error - lastError) / dt;
                turretPower = KP * error + KI * integral + KD * derivative + velocityFeedforward;
            }
            turretPower = Math.max(-MAX_TURRET_POWER, Math.min(MAX_TURRET_POWER, turretPower));
        } else {
            turretPower = 0.0;
            isAligned = false;
        }
        lastError = error;

        // Apply power with soft limit protection (-22118 to +22118 ticks)
        setTurretPowerWithSoftLimits(turretPower);

        // Update goBILDA PWM RGB Indicator Light based on alignment error
        updateIndicatorLight(isAligned, error, targetVisible);

        // Detailed Turret Tuning & Status Telemetry
        this.opMode.telemetry.addLine("--- ROBOT POSE & TARGETING ---");
        this.opMode.telemetry.addData("Alliance", OpModeStorage.alliance);
        this.opMode.telemetry.addData("Robot Position (X, Y)", "X=%.2f in, Y=%.2f in", robotPose.x(), robotPose.y());
        this.opMode.telemetry.addData("Robot Heading", "%.1f deg", robotHeadingDeg);
        this.opMode.telemetry.addData("Target Hive Center (X, Y)", "X=%.1f in, Y=%.1f in", targetHive[0], targetHive[1]);
        this.opMode.telemetry.addData("Odometry Distance to Hive", hasOdometryDistance ? String.format("%.1f in", odometryDistanceInches) : "N/A");

        this.opMode.telemetry.addLine("--- TURRET TUNING & STATUS ---");
        this.opMode.telemetry.addData("Turret Homed", isHomed);
        this.opMode.telemetry.addData("Turret Mode", autoAlignEnabled ? "AUTO (G2 Y Toggle)" : "MANUAL (G2 Triggers)");
        this.opMode.telemetry.addData("Aim Source", targetVisible ? "VISION" : (hasPose ? "ODOMETRY" : "NONE"));
        this.opMode.telemetry.addData("Vision Correction", hasVisionOffset ? String.format("%.2f deg", visionOffsetDeg) : "none yet");
        this.opMode.telemetry.addData("Turret Angle / Setpoint", "%.2f / %.2f deg", currentTurretDeg, setpointDeg);
        this.opMode.telemetry.addData("Odometry Aim Angle", "%.2f deg", poseAimDeg);
        this.opMode.telemetry.addData("Turret Field Angle", "%.2f deg", getTurretFieldAngleDeg(robotPose.heading()));
        this.opMode.telemetry.addData("Aim Rate / Vel FF", "%.1f deg/s / %.3f", aimRateDegPerSec, velocityFeedforward);
        this.opMode.telemetry.addData("Turret Servo Power", "%.3f", turretPower);
        this.opMode.telemetry.addData("REV Encoder Ticks", "%d / [-22118, +22118]", revEncoder.getCurrentPosition());

        this.opMode.telemetry.addLine("--- LIMELIGHT TARGETING ---");
        this.opMode.telemetry.addData("Target Visible (hive tags)", "%b (%d)", targetVisible, visibleHiveTagCount);
        this.opMode.telemetry.addData("Turret Aligned to Hive", isAligned);
        this.opMode.telemetry.addData("AprilTag ID", fiducialId);
        this.opMode.telemetry.addData("Limelight txRaw / txCenter", "%.2f / %.2f deg", txRaw, txCenter);
        this.opMode.telemetry.addData("Limelight ty", "%.2f deg", ty);
        this.opMode.telemetry.addData("Vision Distance", "%.2f in", distanceInches);
        this.opMode.telemetry.addData("LL Raw", rawVisionStatus);
    }

    /**
     * Reads Limelight fiducials, keeps only tags on the target Hive, and computes the angle to the Hive center
     * (averaged over all visible Hive tags).
     */
    private void updateVision(Follower follower, boolean hasPose, double[] targetHive, double cameraFieldDeg) {
        LLResult result = limelight.getLatestResult();

        double sumCenter = 0.0;
        double sumDist = 0.0;
        int count = 0;
        int bestId = -1;
        double bestTx = 0.0, bestTy = 0.0, bestDist = 0.0;

        // Diagnostics: what the Limelight actually returned and why each tag was used/rejected
        StringBuilder raw = new StringBuilder();
        if (result == null) {
            raw.append("result=null (no data from Limelight)");
        } else {
            raw.append("valid=").append(result.isValid())
                    .append(" pipe=").append(result.getPipelineIndex())
                    .append(" tags=").append(result.getFiducialResults().size());
        }

        if (result != null && result.isValid()) {
            // Lateral (camera-right) component of a field +X offset is sin(cameraFieldAngle).
            // Without a pose, assume we are viewing from the south (facing +Y), i.e. +X is to the right.
            double rightPerFieldX = hasPose ? Math.sin(Math.toRadians(cameraFieldDeg)) : 1.0;

            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
            for (LLResultTypes.FiducialResult f : fiducials) {
                int id = f.getFiducialId();
                double tagTx = f.getTargetXDegrees();
                double tagTy = f.getTargetYDegrees();
                raw.append(String.format(" | id%d tx%.1f ty%.1f", id, tagTx, tagTy));
                if (id < 30 || id > 45) { raw.append(" REJ:id-range"); continue; }

                double hiveX = hasPose ? targetHive[0] : getHiveCenterXForTag(id);
                if (hasPose && !isTagOnHive(id, targetHive)) { raw.append(" REJ:other-hive"); continue; }

                double dist = distanceFromTy(tagTy);
                if (dist <= 0.0) { raw.append(" REJ:dist"); continue; }
                raw.append(" OK");

                double lateralInches = (hiveX - getTagFieldX(id)) * rightPerFieldX;
                double centerTx = tagTx + Math.toDegrees(Math.atan2(lateralInches, dist));

                sumCenter += centerTx;
                sumDist += dist;
                count++;

                if (bestId < 0 || Math.abs(tagTx) < Math.abs(bestTx)) {
                    bestId = id;
                    bestTx = tagTx;
                    bestTy = tagTy;
                    bestDist = dist;
                }
            }
        }

        rawVisionStatus = raw.toString();
        visibleHiveTagCount = count;
        if (count > 0) {
            targetVisible = true;
            txCenter = sumCenter / count;
            distanceInches = sumDist / count;
            fiducialId = bestId;
            txRaw = bestTx;
            ty = bestTy;

            if (ENABLE_VISION_POSE_CORRECTION && hasPose) {
                correctRobotPose(follower, bestId, bestTx, bestDist, cameraFieldDeg);
            }
        } else {
            targetVisible = false;
            isAligned = false;
            fiducialId = -1;
            txRaw = 0.0;
            txCenter = 0.0;
        }
    }

    private double distanceFromTy(double tyDeg) {
        double tanVal = Math.tan(Math.toRadians(CAMERA_MOUNT_ANGLE_DEG + tyDeg));
        if (tanVal <= 0.01) return 0.0;
        return (TARGET_HEIGHT_INCHES - CAMERA_HEIGHT_INCHES) / tanVal;
    }

    /**
     * Updates goBILDA PWM RGB Indicator Light based on alignment error.
     * Position 0.50 = Solid Pure Green (Aligned / Near Zero Error).
     * Position 0.40 = Light Green / Lime (Close Error 1-5 deg).
     * Position 0.30 = Yellow (Moderate Error 5-10 deg).
     * Position 0.10 = Red (Off Target / Target Lost).
     */
    private void updateIndicatorLight(boolean aligned, double errorDeg, boolean visible) {
        if (goBildaRgbServo == null) return;

        // Ensure PWM signal is enabled for the RGB servo port
        if (goBildaRgbServo instanceof PwmControl && !((PwmControl) goBildaRgbServo).isPwmEnabled()) {
            try {
                ((PwmControl) goBildaRgbServo).setPwmEnable();
            } catch (Exception ignored) {}
        }

        double absError = Math.abs(errorDeg);

        if (!visible) {
            goBildaRgbServo.setPosition(0.10);
        } else if (aligned || absError <= DEADBAND_DEG) {
            goBildaRgbServo.setPosition(0.50);
        } else if (absError <= 5.0) {
            double pos = 0.50 - (absError / 5.0) * 0.10;
            goBildaRgbServo.setPosition(pos);
        } else if (absError <= 10.0) {
            double pos = 0.40 - ((absError - 5.0) / 5.0) * 0.10;
            goBildaRgbServo.setPosition(pos);
        } else {
            goBildaRgbServo.setPosition(0.10);
        }
    }

    /**
     * Soft limit protection: Prevents turret from rotating past -22118 ticks (Left -180 deg) or +22118 ticks (Right +180 deg)
     */
    private void setTurretPowerWithSoftLimits(double power) {
        int currentTicks = revEncoder.getCurrentPosition();
        double outputPower = power;

        if (currentTicks <= MIN_ALLOWED_TICKS + 100 && power < 0) {
            outputPower = 0.0; // Left -180 deg hard limit
        } else if (currentTicks >= MAX_ALLOWED_TICKS - 100 && power > 0) {
            outputPower = 0.0; // Right +180 deg hard limit
        }

        this.turretServo.setPower(outputPower);
    }

    /**
     * Turret angle relative to Straight-Forward Zero, positive = clockwise (right).
     */
    public double getTurretRelativeAngleDeg() {
        return revEncoder.getCurrentPosition() / TICKS_PER_DEGREE;
    }

    /**
     * Field direction (deg, CCW from +X) the turret is pointing. Turret angle is clockwise-positive, so subtract it.
     */
    public double getTurretFieldAngleDeg(double robotHeadingRad) {
        return normalizeAngleDeg(Math.toDegrees(robotHeadingRad) - getTurretRelativeAngleDeg());
    }

    /**
     * Nudges the Pedro pose toward the pose implied by one AprilTag observation.
     * Disabled by default (ENABLE_VISION_POSE_CORRECTION) until the camera distance (ty) is verified accurate.
     */
    private void correctRobotPose(Follower follower, int id, double tagTxDeg, double distInches, double cameraFieldDeg) {
        // Field bearing from camera to tag: camera direction rotated clockwise by tx
        double bearingRad = Math.toRadians(cameraFieldDeg - tagTxDeg);
        double camX = getTagFieldX(id) - distInches * Math.cos(bearingRad);
        double camY = getTagFieldY(id) - distInches * Math.sin(bearingRad);

        // Camera sits behind the turret axis along its viewing direction -> axis is in front of the camera
        double camDirRad = Math.toRadians(cameraFieldDeg);
        double estX = camX + LIMELIGHT_OFFSET_BEHIND_CENTER_INCHES * Math.cos(camDirRad);
        double estY = camY + LIMELIGHT_OFFSET_BEHIND_CENTER_INCHES * Math.sin(camDirRad);

        if (estX < 0.0 || estX > 144.0 || estY < 0.0 || estY > 144.0) return;

        Pose current = follower.pose();
        double ex = estX - current.x();
        double ey = estY - current.y();
        if (Math.hypot(ex, ey) > POSE_CORRECTION_MAX_JUMP_IN) return;

        follower.setPose(new Pose(
                current.x() + POSE_CORRECTION_GAIN * ex,
                current.y() + POSE_CORRECTION_GAIN * ey,
                current.heading()));
    }

    /**
     * Determines the target Hive center (X, Y) based on alliance and robot Y position
     */
    public static double[] getTargetHiveCenter(Pose robotPose, OpModeStorage.Alliance alliance) {
        double hiveX = (alliance == OpModeStorage.Alliance.RED) ? RED_HIVE_X : BLUE_HIVE_X;
        double hiveY = (robotPose.y() > 72.0) ? BACK_HIVE_Y : AUDIENCE_HIVE_Y;
        return new double[]{hiveX, hiveY};
    }

    public static boolean isTagOnHive(int id, double[] hive) {
        if (id < 30 || id > 45) return false;
        boolean isRedHive = (hive[0] < 72.0);
        // Red Hive target (X=60) matches IDs 30-37; Blue Hive target (X=84) matches IDs 38-45
        if (isRedHive && id > 37) return false;
        if (!isRedHive && id < 38) return false;
        return Math.abs(getTagFieldX(id) - hive[0]) <= HIVE_TAG_MATCH_TOLERANCE_IN;
    }

    public static double getHiveCenterXForTag(int id) {
        return (getTagFieldX(id) < 72.0) ? RED_HIVE_X : BLUE_HIVE_X;
    }

    public static double getTagFieldX(int id) {
        switch (id) {
            case 30: case 34: return 53.50;
            case 31: case 35: return 57.25;
            case 32: case 36: return 62.75;
            case 33: case 37: return 67.00;
            case 38: case 42: return 77.50;
            case 39: case 43: return 81.25;
            case 40: case 44: return 86.75;
            case 41: case 45: return 91.00;
            default: return 72.0;
        }
    }

    public static double getTagFieldY(int id) {
        if (id >= 30 && id <= 33) return AUDIENCE_HIVE_Y;  // Red Audience (verified on field)
        if (id >= 34 && id <= 37) return BACK_HIVE_Y;      // Red Back (assumed, not yet verified)
        if (id >= 38 && id <= 41) return AUDIENCE_HIVE_Y;  // Blue Audience (assumed, not yet verified)
        if (id >= 42 && id <= 45) return BACK_HIVE_Y;      // Blue Back (assumed, not yet verified)
        return 72.0;
    }

    private double normalizeAngleDeg(double angleDeg) {
        double angle = angleDeg;
        while (angle > 180.0) angle -= 360.0;
        while (angle < -180.0) angle += 360.0;
        return angle;
    }

    public boolean isTargetVisible() {
        return targetVisible;
    }

    public boolean isAligned() {
        return isAligned;
    }

    /**
     * Waits for turret alignment to Hive target with a race deadline timeout (ms).
     */
    public Command waitUntilAlignedCommand(long timeoutMs) {
        return Groups.race(
                Commands.waitUntil(this::isAligned),
                Commands.waitMs(timeoutMs)
        );
    }

    public boolean isHomed() {
        return isHomed;
    }

    public double getTx() {
        return txCenter;
    }

    public double getTy() {
        return ty;
    }

    /** Limelight (ty based) distance to the visible Hive tags. */
    public double getDistanceInches() {
        return distanceInches;
    }

    /** Pedro pose distance from robot center to the target Hive center. */
    public double getOdometryDistanceInches() {
        return odometryDistanceInches;
    }

    /** Distance the shooter should use (odometry by default, see USE_ODOMETRY_DISTANCE). */
    public double getShotDistanceInches() {
        if (USE_ODOMETRY_DISTANCE && hasOdometryDistance) return odometryDistanceInches;
        return distanceInches;
    }

    public boolean hasShotDistance() {
        if (USE_ODOMETRY_DISTANCE && hasOdometryDistance) return true;
        return targetVisible && distanceInches > 0.0;
    }

    public int getFiducialId() {
        return fiducialId;
    }

    public static boolean ENABLE_HIVE_TRIP_CHECK = false;      // Set false in FTC Dashboard to disable check during testing
    public static double HIVE_TRIPPED_TY_THRESHOLD_DEG = 2.0; // Configurable pitch threshold for tripped Hive

    public boolean isAutoAlignEnabled() {
        return autoAlignEnabled;
    }

    public void setAutoAlignEnabled(boolean enabled) {
        this.autoAlignEnabled = enabled;
    }

    /**
     * Returns true if Limelight detects that the Hive AprilTags have dropped downward (or if check is disabled).
     */
    public boolean isHiveTripped() {
        if (!ENABLE_HIVE_TRIP_CHECK) {
            return true; // Always return true if Hive trip check is disabled for testing!
        }
        return targetVisible && (ty <= HIVE_TRIPPED_TY_THRESHOLD_DEG);
    }

    /**
     * Releases turret servo when stopping the application (disables PWM signal so servo unpowers completely).
     */
    public void stop() {
        if (this.turretServo != null) {
            this.turretServo.setPower(0.0);
            this.turretServo.setPwmDisable();
        }
        if (this.goBildaRgbServo instanceof PwmControl) {
            ((PwmControl) this.goBildaRgbServo).setPwmDisable();
        }
    }
}
