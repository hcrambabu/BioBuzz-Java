---
name: ftc-biobuzz-wildcat
description: Project skill for FTC 2026-2027 BioBuzz WildCat codebase. Contains hardware mappings, control architecture, vision targeting algorithms (Limelight 3A AprilTag 36h11), 4-cluster center offsets, Pedro Pathing pose localization, goBILDA 5203 flywheel velocity PIDF control, piecewise-linear interpolation distance tables, color sensor ball classification (Pollen vs Nectar), magnetic switch zeroing homing, StartPosition presets, Pedro Pathing Ivy subsystem commands, field shadowing prevention, and team contribution guidelines.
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
---

# FTC 2026-2027 BioBuzz WildCat Project Skill & Engineering Standards

## 1. Project Overview & Subsystem Architecture

The **WildCat BioBuzz Codebase** controls an FTC robot equipped with a 360° Vision-Guided Turret, a dual-ball adaptive flywheel shooter, an intake, a flower kicker, and Pedro Pathing autonomous navigation.

---

## 2. Pedro Pathing Autonomous OpModes (`CommonAutoOp`)

> [!IMPORTANT]
> **FIELD SHADOWING RULE (DO NOT REDECLARE `follower`)**:
> `CommonAutoOp` already declares and initializes `protected Follower follower`.
> Subclasses extending `CommonAutoOp` **MUST NOT** declare `private Follower follower;` in their class body! Redeclaring `follower` in a subclass shadows the parent field, leaving it `null` and causing a `NullPointerException` inside `PedroCommands.follow(follower, path)`.

### Clean Autonomous OpMode Pattern:
```java
@Autonomous(name = "blue_auton_hive", group = "WildCat")
public class BlueAutonHive extends CommonAutoOp {

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(84, 136, -90);
    private final Pose point1 = poseFactory.of(134, 96, 0);

    public BlueAutonHive() {
        OpModeStorage.startPosition = OpModeStorage.StartPosition.BLUE_BACK;
    }

    @Override
    public Command autoRoutine() {
        return sequential(
                intakeStart(),
                follow(path1()), // Uses inherited follower instance safely!
                intakeStop()
        );
    }

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }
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
