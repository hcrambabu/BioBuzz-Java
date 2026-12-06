---
name: ftc-biobuzz-wildcat
description: Project skill for FTC 2026-2027 BioBuzz WildCat codebase. Contains hardware mappings, control architecture, vision targeting algorithms (Limelight 3A AprilTag 36h11), 4-cluster center offsets, Pedro Pathing pose localization, goBILDA 5203 flywheel velocity PIDF control, piecewise-linear interpolation distance tables, color sensor ball classification (Pollen vs Nectar), magnetic switch zeroing homing, StartPosition presets, strategy-pattern autonomous routines, Blue Alliance 7s AprilTag visibility wait & fallback strategy, and team contribution guidelines.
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
  - blue-flower-fallback
---

# FTC 2026-2027 BioBuzz WildCat Project Skill & Engineering Standards

## 1. Project Overview & Subsystem Architecture

The **WildCat BioBuzz Codebase** controls an FTC robot equipped with a 360° Vision-Guided Turret, a dual-ball adaptive flywheel shooter, an intake, a flower kicker, and Pedro Pathing autonomous navigation.

---

## 2. Blue Alliance 7-Second AprilTag Visibility Wait & Fallback (`BlueAutonFlowerRoutine` & `BlueAudienceFlowerRoutine`)

In `BlueAutonFlowerRoutine` and `BlueAudienceFlowerRoutine`:
- **7.0-Second Bounded Visibility Wait**: `waitUntilTurretAligned(7000)` waits up to $7.0\text{ seconds}$ for Blue Hive AprilTags to become visible. As soon as tags appear, it proceeds **INSTANTLY**.
- **Blue Alliance Fallback Pose**: **`otherSidePose` $(72.0, 120.0, 270^\circ)$**.
- **Blue Alliance Fallback Parking Control Point**: **`otherSideParkControl` $(48.0, 0.0, 0^\circ)$**.

```java
// BlueAutonFlowerRoutine.java & BlueAudienceFlowerRoutine.java
public Command autoRoutine() {
    return sequential(
            autoOp.intakeStart(),
            waitMs(500),
            autoOp.waitUntilTurretAligned(7000), // Max 7.0s wait for Blue Hive AprilTags

            conditional(
                    autoOp::isTargetVisible,
                    // Primary Sequence (Primary Tags Visible)
                    sequential( ... ),
                    // Fallback Sequence (Primary Tags NOT Visible after 7s -> Drive to (72, 120, 270))
                    sequential(
                            autoOp.follow(pathOtherSide()),      // Drive to (72, 120, 270)
                            autoOp.waitUntilTurretAligned(3000), // Lock turret alignment on other side Hive
                            autoOp.fireShooter(),                // Shoot pre-loaded balls
                            parallel(
                                    autoOp.follow(pathParkFromOtherSide()), // Curve via (48, 0) to park (128, 24)
                                    sequential(waitMs(800), autoOp.flowerKickerUp())
                            )
                    )
            )
    );
}
```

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
