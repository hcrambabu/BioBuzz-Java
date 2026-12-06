---
name: ftc-biobuzz-wildcat
description: Project skill for FTC 2026-2027 BioBuzz WildCat codebase. Contains hardware mappings, control architecture, vision targeting algorithms (Limelight 3A AprilTag 36h11), 4-cluster center offsets, Pedro Pathing pose localization, goBILDA 5203 flywheel velocity PIDF control, piecewise-linear interpolation distance tables, color sensor ball classification (Pollen vs Nectar), magnetic switch zeroing homing, StartPosition presets, strategy-pattern autonomous routines, configurable fallback flow toggle, and team contribution guidelines.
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
  - enable-fallback-flow
---

# FTC 2026-2027 BioBuzz WildCat Project Skill & Engineering Standards

## 1. Project Overview & Subsystem Architecture

The **WildCat BioBuzz Codebase** controls an FTC robot equipped with a 360° Vision-Guided Turret, a dual-ball adaptive flywheel shooter, an intake, a flower kicker, and Pedro Pathing autonomous navigation.

---

## 2. Configurable Alternative Fallback Flow Toggle (`ENABLE_FALLBACK_FLOW`)

In `CommonAutoOp.java`, the fallback/alternative routine flow can be enabled or disabled via FTC Dashboard or code using `ENABLE_FALLBACK_FLOW`:

```java
@Configurable
public abstract class CommonAutoOp extends LinearOpMode {
    public static boolean ENABLE_FALLBACK_FLOW = true; // Set false in FTC Dashboard to skip alternative flow

    /**
     * Returns true if Limelight camera currently detects target Hive AprilTags,
     * or if the alternative fallback flow is disabled (forcing primary branch execution).
     */
    public boolean isTargetVisibleOrSkipFallback() {
        if (!ENABLE_FALLBACK_FLOW) {
            return true; // Skip alternative fallback flow during matches/testing!
        }
        return isTargetVisible();
    }
}
```

### Flow Execution:
- **`ENABLE_FALLBACK_FLOW = true`**: Evaluates Limelight `isTargetVisible()`. If AprilTags are visible $\to$ executes primary branch. If AprilTags remain invisible after 7s $\to$ executes alternative fallback branch to `otherSidePose` $(72, 24, 90)$ / $(72, 120, 270)$.
- **`ENABLE_FALLBACK_FLOW = false`**: `isTargetVisibleOrSkipFallback()` immediately returns `true`, completely skipping the alternative fallback branch and forcing execution of the primary branch!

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
