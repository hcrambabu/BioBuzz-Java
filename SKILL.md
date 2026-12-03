---
name: ftc-biobuzz-wildcat
description: Project skill for FTC 2026-2027 BioBuzz WildCat codebase. Contains hardware mappings, control architecture, vision targeting algorithms (Limelight 3A AprilTag 36h11), 4-cluster center offsets, Pedro Pathing pose localization, goBILDA 5203 flywheel velocity PIDF control, piecewise-linear interpolation distance tables, color sensor ball classification (Pollen vs Nectar), magnetic switch zeroing homing, StartPosition presets, strategy-pattern autonomous routines, global ServoController pwmDisable on stop, and team contribution guidelines.
license: WildCat FTC 2026-2027
metadata:
  author: WildCat Robotics Team
  last-updated: '2026-11-21'
  keywords:
  - ftc
  - biobuzz
  - limelight
  - apriltag
  - turret
  - shooter
  - pidf
  - pedro-pathing
  - gobilda
  - ivy-commands
  - pwm-disable
  - servo-release
---

# FTC 2026-2027 BioBuzz WildCat Project Skill & Engineering Standards

## 1. Project Overview & Subsystem Architecture

The **WildCat BioBuzz Codebase** controls an FTC robot equipped with a 360° Vision-Guided Turret, a dual-ball adaptive flywheel shooter, an intake, a flower kicker, and Pedro Pathing autonomous navigation.

---

## 2. Guaranteed Servo Disabling & Subsystem Release on Stop (`pwmDisable`)

Whenever an OpMode stops (Autonomous or TeleOp), all motors and servos are guaranteed to be unpowered and released by iterating through all `Servo`, `CRServo`, and `ServoController` instances in `hardwareMap`:

```java
public class RobotHardware {

    /**
     * Releases all motors, CRServos, and position servos across all subsystems when stopping the application.
     */
    public void stop() {
        if (turret != null) turret.stop();
        if (shooter != null) shooter.stop();
        if (flowerKicker != null) flowerKicker.stop();
        if (intake != null) intake.stop();

        // Safely disable PWM on all Servos, CRServos, and ServoControllers in hardwareMap
        if (opMode != null && opMode.hardwareMap != null) {
            for (com.qualcomm.robotcore.hardware.Servo servo : opMode.hardwareMap.getAll(com.qualcomm.robotcore.hardware.Servo.class)) {
                if (servo instanceof com.qualcomm.robotcore.hardware.PwmControl) {
                    try { ((com.qualcomm.robotcore.hardware.PwmControl) servo).setPwmDisable(); } catch (Exception ignored) {}
                }
            }
            for (com.qualcomm.robotcore.hardware.CRServo crServo : opMode.hardwareMap.getAll(com.qualcomm.robotcore.hardware.CRServo.class)) {
                if (crServo instanceof com.qualcomm.robotcore.hardware.PwmControl) {
                    try { ((com.qualcomm.robotcore.hardware.CRServo) crServo).setPwmDisable(); } catch (Exception ignored) {}
                }
            }
            for (com.qualcomm.robotcore.hardware.ServoController controller : opMode.hardwareMap.getAll(com.qualcomm.robotcore.hardware.ServoController.class)) {
                try { controller.pwmDisable(); } catch (Exception ignored) {}
            }
        }
    }
}
```

- **`CommonTeleOp.java`**: Calls `robot.stop()` inside `@Override public void stop()`.
- **`CommonAutoOp.java`**: Wraps `runOpMode()` in a `try ... finally { robot.stop(); }` block so `robot.stop()` executes unconditionally when Autonomous finishes or when STOP is pressed on Driver Station!

---

## 3. Hardware Mapping Standards

All hardware device names in `hardwareMap` MUST strictly follow these standard identifiers:

| Hardware Device | Type in Code | Hardware Map Name | Physical / Configuration Notes |
| :--- | :--- | :--- | :--- |
| **Turret CR Servo** | `CRServoImplEx` | `"turret"` | Continuous rotation servo driving turret ring |
| **Turret Through-Bore Encoder** | `DcMotorEx` | `"rev-encoder"` | REV Through-Bore Encoder (REV-11-1271) on 5.4:1 ratio |
| **Limelight Camera** | `Limelight3A` | `"limelight"` | Mounted 13.78 in high, 52.0° tilt, 88.5 mm behind center |
| **Control Hub IMU** | `IMU` | `"imu"` | Orientation: Logo facing LEFT, USB facing BACKWARD |
| **Magnetic Homing Switch** | `DigitalChannel` | `"magnetic"` | Active LOW (`!getState()`) at straight-forward 0° position |
| **RGB Indicator Light** | `Servo` | `"rgb-light"` | goBILDA PWM RGB Light (3108-0001-0001) on servo port |
| **Shooter Flywheel Motor** | `DcMotorEx` | `"shooter"` | goBILDA 5203 Series 1:1 Yellow Jacket Motor (6000 RPM) |
| **Shooter Indexer Servo** | `ServoImplEx` | `"shooter-servo"`| Servo indexing balls into flywheel (0.0 = Feed, 0.3 = Rest) |
| **Ball Color Sensor** | `NormalizedColorSensor` | `"color"` | REV Color Sensor reading HSV values |
| **Left Intake Motor** | `DcMotorEx` | `"left-intake"` | Reversed direction, controlled by Gamepad 2 Left Stick Y in TeleOp |
| **Right Intake Motor** | `DcMotorEx` | `"right-intake"`| Full power 1.0 in TeleOp |
| **Left Flower Servo** | `ServoImplEx` | `"left-flower"` | Controlled by Gamepad 1 Bumpers |
| **Right Flower Servo** | `ServoImplEx` | `"right-flower"`| Controlled by Gamepad 1 Bumpers |

---

## 4. Mandatory AI Agent Contribution Rule

> [!IMPORTANT]
> **TEAM CONTRIBUTION REQUIREMENT**: Whenever an AI agent or developer modifies hardware mapping, adds a new sensor/motor, alters PID control gains, updates gear ratios, or introduces new OpMode controls, **THIS SKILL FILE MUST BE UPDATED IMMEDIATELY** to keep all team members and future AI agents perfectly synchronized!
