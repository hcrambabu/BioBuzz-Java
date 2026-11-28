---
name: ftc-biobuzz-wildcat
description: Project skill for FTC 2026-2027 BioBuzz WildCat codebase. Contains hardware mappings, control architecture, vision targeting algorithms (Limelight 3A AprilTag 36h11), 4-cluster center offsets, Pedro Pathing pose localization, goBILDA 5203 flywheel velocity PIDF control, color sensor ball classification (Pollen vs Nectar), magnetic switch zeroing homing, and team contribution guidelines.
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
---

# FTC 2026-2027 BioBuzz WildCat Project Skill & Engineering Standards

## 1. Project Overview & Subsystem Architecture

The **WildCat BioBuzz Codebase** controls an FTC robot equipped with a 360° Vision-Guided Turret, a dual-ball adaptive flywheel shooter, an intake, a flower kicker, and Pedro Pathing autonomous navigation.

### Package Structure
- `org.firstinspires.ftc.teamcode.wildcat.robot`: Hardware subsystem classes (`Turret.java`, `Shooter.java`, `InTake.java`, `FlowerKicker.java`, `OpModeStorage.java`).
- `org.firstinspires.ftc.teamcode.wildcat.opmode`: TeleOp & Autonomous OpModes (`CommonTeleOp.java`, `TeleOpApp.java`, `TeleOpWithBreaks.java`).

---

## 2. Hardware Mapping Standards

All hardware device names in `hardwareMap` MUST strictly follow these standard identifiers:

| Hardware Device | Type in Code | Hardware Map Name | Physical / Configuration Notes |
| :--- | :--- | :--- | :--- |
| **Turret CR Servo** | `CRServoImplEx` | `"turret"` | Continuous rotation servo driving turret ring |
| **Turret Through-Bore Encoder** | `DcMotorEx` | `"rev-encoder"` | REV Through-Bore Encoder (REV-11-1271) on 5.4:1 ratio |
| **Limelight Camera** | `Limelight3A` | `"limelight"` | Mounted 13.78 in high, 72.088° tilt, 88.5 mm behind center |
| **Control Hub IMU** | `IMU` | `"imu"` | Orientation: Logo facing LEFT, USB facing BACKWARD |
| **Magnetic Homing Switch** | `DigitalChannel` | `"magnetic"` | Active LOW (`!getState()`) at straight-forward 0° position |
| **RGB Indicator Light** | `Servo` | `"rgb-light"` | goBILDA PWM RGB Light (3108-0001-0001) on servo port |
| **Shooter Flywheel Motor** | `DcMotorEx` | `"shooter"` | goBILDA 5203 Series 1:1 Yellow Jacket Motor (6000 RPM) |
| **Shooter Indexer Servo** | `ServoImplEx` | `"shooter-servo"`| Servo indexing balls into flywheel (0.0 = Rest, 1.0 = Feed) |
| **Ball Color Sensor** | `NormalizedColorSensor` | `"color"` | REV Color Sensor reading HSV values |
| **Left Intake Motor** | `DcMotorEx` | `"left-intake"` | Reversed direction |
| **Right Intake Motor** | `DcMotorEx` | `"right-intake"`| Standard direction |

---

## 3. Turret Kinematics & Vision Rules (`Turret.java`)

### A. Gear Ratio & Encoder Math
- **Gear Ratio**: **54:10** ($5.4 : 1$). $5.4$ encoder revolutions = $1.0$ turret revolution.
- **Encoder Resolution**: **8192 Counts / Rev** (REV Through-Bore).
- **Turret Ticks per Revolution ($360^\circ$)**: $8192 \times 5.4 = \mathbf{44,236.8\text{ Ticks}}$.
- **Ticks per Degree**: $\frac{44236.8}{360.0} = \mathbf{122.88\text{ Ticks / Degree}}$.
- **Allowable Range**: $[-22,118,\, +22,118]$ Ticks ($-180^\circ$ to $+180^\circ$ relative to robot front).

### B. Sign Conventions
- **Positive Power (`power > 0`)**: Rotates turret **RIGHT** $\rightarrow$ Encoder ticks **INCREASE** ($+$).
- **Negative Power (`power < 0`)**: Rotates turret **LEFT** $\rightarrow$ Encoder ticks **DECREASE** ($-$).

### C. Magnetic Switch Homing Sequence
- During `init_loop()` (INIT phase), `Turret` sweeps right up to $+180^\circ$ looking for `isMagSwitchPressed()`. If hard stop stall is detected ($\Delta\text{pos} < 5$ ticks / 0.15s), it automatically reverses left.
- When `isMagSwitchPressed()` triggers: Servo stops, encoder is zeroed (`STOP_AND_RESET_ENCODER`), and `isHomed = true`.
- **`0` Ticks = Straight Forward ($0^\circ$)**.

### D. AprilTag 4-Cluster Target Offsets
AprilTags are mounted in 4-tag cluster strips on each Cell face. Convert offset $x_{\text{offset}}$ into angle $\Delta \theta$:

$$\Delta \theta = \text{toDegrees}\left(\arctan\left(\frac{x_{\text{offset}}}{\text{Distance}}\right)\right), \quad tx_{\text{center}} = tx_{\text{raw}} + \Delta \theta$$

- **Tag Index 0** (Outer Left): $x_{\text{offset}} = \mathbf{+6.50\text{ in}}$ (Turn Right)
- **Tag Index 1** (Inner Left): $x_{\text{offset}} = \mathbf{+2.75\text{ in}}$ (Turn Right)
- **Tag Index 2** (Inner Right): $x_{\text{offset}} = \mathbf{-2.75\text{ in}}$ (Turn Left)
- **Tag Index 3** (Outer Right): $x_{\text{offset}} = \mathbf{-7.00\text{ in}}$ (Turn Left)

### E. Smart Field Search & Gyro Feedforward
When Limelight does not see a tag, compute desired chassis relative angle:

$$\text{desiredTurretRelativeAngle} = \text{normalizeAngleDeg}(\theta_{\text{robot\_heading}} - \theta_{\text{field\_angle}})$$

Add IMU chassis yaw-rate feedforward ($K_{\text{GYRO\_FF}} = 0.0025$) to maintain camera stabilization during high-speed robot chassis spins:

$$\text{turretPower} = \text{PID\_Power} - K_{\text{GYRO\_FF}} \cdot \omega_{\text{yaw\_rate}}$$

---

## 4. Shooter Velocity PIDF & Ball Weight Rules (`Shooter.java`)

### A. goBILDA 5203 (6000 RPM 1:1) Mechanics
- **Max Theoretical Velocity**: $(6000 / 60) \times 28 = \mathbf{2800.0\text{ ticks/sec}}$.
- Default state on startup: `manualSpeed = 0.0` (Flywheel **OFF / 0 RPM** at startup).

### B. Color Sensor Ball Classification
- **`POLLEN`** (Yellow, 2.8 in): Hue $35^\circ \le H \le 85^\circ$.
  - Speed Curve: $1000\text{ ticks/s}$ ($2140\text{ RPM}$) @ 20 in $\to 2200\text{ ticks/s}$ ($4714\text{ RPM}$) @ 120 in.
- **`NECTAR`** (Red/Blue, 3.6 in): Red ($0-25^\circ, 330-360^\circ$) or Blue ($180-260^\circ$).
  - Speed Curve: $1400\text{ ticks/s}$ ($3000\text{ RPM}$) @ 20 in $\to 2500\text{ ticks/s}$ ($5357\text{ RPM}$) @ 120 in.

### C. Flywheel Velocity PIDF Control
Operates in `RUN_WITHOUT_ENCODER` using software Feedforward + PID:

$$\text{Power} = kF \cdot V_{\text{target}} + kP \cdot e + kI \cdot \int e\,dt + kD \cdot \frac{de}{dt}$$

- `kF = 1.0 / 2800.0` ($\approx 0.0003571$)
- `kP = 0.0015`
- `kI = 0.0001`
- `kD = 0.00005`
- `MAX_INTEGRAL = 0.2`

---

## 5. OpMode & Alliance Integration Rules

### A. Heading Unit Rule
- **CRITICAL**: Always instantiate Pedro Pathing poses with heading in **RADIANS**:
  ```java
  public static Pose autonomousEndPose = new Pose(x, y, Math.toRadians(headingDegrees));
  ```
  *Never pass raw degrees directly into `Pose(x, y, heading)`!*

### B. Alliance Selection
- `OpModeStorage.alliance`: `Alliance.RED` vs `Alliance.BLUE`.
- Driver Toggle: Pressing **`Gamepad 1 B`** (or D-Pad Left/Right) toggles alliance live in both `init_loop()` and `loop()`.

---

## 6. Mandatory AI Agent Contribution Rule

> [!IMPORTANT]
> **TEAM CONTRIBUTION REQUIREMENT**: Whenever an AI agent or developer modifies hardware mapping, adds a new sensor/motor, alters PID control gains, updates gear ratios, or introduces new OpMode controls, **THIS SKILL FILE MUST BE UPDATED IMMEDIATELY** to keep all team members and future AI agents perfectly synchronized!
