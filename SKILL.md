---
name: ftc-biobuzz-wildcat
description: Project skill for FTC 2026-2027 BioBuzz WildCat codebase. Contains hardware mappings, control architecture, vision targeting algorithms (Limelight 3A AprilTag 36h11), 4-cluster center offsets, Pedro Pathing pose localization, goBILDA 5203 flywheel velocity PIDF control, piecewise-linear interpolation distance tables, color sensor ball classification (Pollen vs Nectar), magnetic switch zeroing homing, StartPosition presets, strategy-pattern autonomous routines, dual TeleOp indexer modes (G2 A = Direct Open, G2 B = Speed-Gated Pulse Fire), and team contribution guidelines.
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
  - teleop-g2-controls
---

# FTC 2026-2027 BioBuzz WildCat Project Skill & Engineering Standards

## 1. Project Overview & Subsystem Architecture

The **WildCat BioBuzz Codebase** controls an FTC robot equipped with a 360° Vision-Guided Turret, a dual-ball adaptive flywheel shooter, an intake, a flower kicker, and Pedro Pathing autonomous navigation.

---

## 2. TeleOp Gamepad 2 Shooting Controls (`Shooter.java`)

In TeleOp, Gamepad 2 provides dual indexer control modes simultaneously without requiring pre-match configuration:

```java
// Shooter.java (loop)
if (!isAuto && this.opMode.gamepad2 != null) {
    if (this.opMode.gamepad2.a) {
        // Gamepad 2 A = Direct Manual Open
        indexerState = IndexerState.IDLE_CLOSED;
        open();
    } else if (this.opMode.gamepad2.b) {
        // Gamepad 2 B = Automated Speed-Gated Pulse Fire
        updateTeleOpGatedIndexer(true);
    } else {
        updateTeleOpGatedIndexer(false);
    }
}
this.shooterServo.setPosition(shooterServoPos);
```

### Gamepad 2 Firing Controls:
- **`Gamepad 2 A` (Hold)**: **Direct Manual Open** ($0.0$). Indexer gate stays open while held, closes ($0.4$) when released.
- **`Gamepad 2 B` (Hold)**: **Automated Speed-Gated Pulse Fire**. Automatically pulses indexer gate open ($220\text{ms}$) only when flywheel velocity is ready, closing ($250\text{ms}$) for speed recovery before releasing the next ball.
- **Autonomous Mode (`isAuto == true`)**: Autonomous commands (`fireShooter()`, `openCommand()`, `closeCommand()`) run 100% undisturbed!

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
| **Shooter Flywheel Motor** | `DcMotorEx` | `"shooter"` | goBILDA 5203 Series 1:1 Motor (6000 RPM) with 460g steel mass |
| **Shooter Indexer Servo** | `ServoImplEx` | `"shooter-servo"`| Servo indexing balls into flywheel (0.0 = Feed, 0.4 = Rest) |
| **Ball Color Sensor** | `NormalizedColorSensor` | `"color"` | REV Color Sensor reading HSV values |
| **Left Intake Motor** | `DcMotorEx` | `"left-intake"` | Reversed direction, controlled by Gamepad 2 Left Stick Y in TeleOp |
| **Right Intake Motor** | `DcMotorEx` | `"right-intake"`| goBILDA 5.2:1 (1150 RPM) motor, velocity-controlled to 460 RPM |
| **Left Flower Servo** | `ServoImplEx` | `"left-flower"` | Controlled by Gamepad 1 Bumpers |
| **Right Flower Servo** | `Right Flower Servo` | `"right-flower"`| Controlled by Gamepad 1 Bumpers |

---

## 4. Mandatory AI Agent Contribution Rule

> [!IMPORTANT]
> **TEAM CONTRIBUTION REQUIREMENT**: Whenever an AI agent or developer modifies hardware mapping, adds a new sensor/motor, alters PID control gains, updates gear ratios, or introduces new OpMode controls, **THIS SKILL FILE MUST BE UPDATED IMMEDIATELY** to keep all team members and future AI agents perfectly synchronized!
