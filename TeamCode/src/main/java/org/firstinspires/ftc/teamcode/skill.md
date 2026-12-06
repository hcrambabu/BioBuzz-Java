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
| **Limelight Camera** | `Limelight3A` | `"limelight"` | Mounted 13.78 in high, 52° upward mount angle (`CAMERA_MOUNT_ANGLE_DEG`), 88.5 mm behind center |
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

### E. Unified Aim Control (Odometry + Vision) & Velocity Feedforward
- Field angles are CCW-positive; turret angle is CW-positive, so turret field angle = $\theta_{\text{heading}} - \theta_{\text{turret}}$.
- **Odometry aim** (always computed from Pedro pose): $\text{poseAim} = \text{normalizeAngleDeg}(\theta_{\text{robot\_heading}} - \theta_{\text{field\_angle\_to\_hive}})$
- **Setpoint** = poseAim + visionCorrection. While *target Hive* tags are visible, visionCorrection is low-pass updated toward $(\theta_{\text{turret}} + tx_{\text{center}}) - \text{poseAim}$ (`VISION_OFFSET_FILTER`) and is KEPT when tags drop out (no setpoint jump). If the disagreement exceeds `MAX_VISION_OFFSET_DEG`, the camera is used directly. Tags of other Hives are ignored.
- Hysteresis: settle inside `DEADBAND_DEG` (1°), resume correcting past `SETTLE_EXIT_DEG` (2°). Aim-rate feedforward ignored below `FF_MIN_RATE_DEG_PER_SEC`.
- Verified tag map: **30–33 = Red Audience Hive** (Y=48). 34–37 Red Back, 38–41 Blue Audience, 42–45 Blue Back are assumed.
- Cluster-center offset is computed from tag field X: lateral = $(x_{\text{hive}} - x_{\text{tag}}) \cdot \sin(\theta_{\text{camera\_field}})$ (correct from either side of the Hive).
- One encoder position PID (`KP/KI/KD`) + **velocity feedforward** $K_{\text{VELOCITY\_FF}} \cdot \frac{d(\text{poseAim})}{dt}$ (covers robot spin AND translation; positive CCW chassis spin → positive/right turret power). Replaces old `K_GYRO_FF`, `KP_ENCODER`, `SWEEP_POWER`.
- Vision pose correction (`ENABLE_VISION_POSE_CORRECTION`) is **OFF by default** until `ty` distance is verified.

### F. Start Position
- TeleOp INIT: **Gamepad1 D-pad Up/Down** selects `OpModeStorage.StartPosition` (`AUTO_END_POSE`, `RED_AUDIENCE`, `BLUE_AUDIENCE`, `FIELD_CENTER`). Blue is Red mirrored across X = 72.
- Autonomous OpModes must write `OpModeStorage.autonomousEndPose` and set `hasAutonomousEndPose = true`.

---

## 4. Shooter Velocity PIDF & Ball Weight Rules (`Shooter.java`)

### A. goBILDA 5203 (6000 RPM 1:1) Mechanics
- **Max Theoretical Velocity**: $(6000 / 60) \times 28 = \mathbf{2800.0\text{ ticks/sec}}$.
- Default state on startup: `manualSpeed = 0.0` (Flywheel **OFF / 0 RPM** at startup).

### B. Color Sensor Ball Classification
- **`POLLEN`** (Yellow, 2.8 in): Hue $35^\circ \le H \le 85^\circ$.
- **`NECTAR`** (Red/Blue, 3.6 in): Red ($0-25^\circ, 330-360^\circ$) or Blue ($180-260^\circ$).
- Speed curve = measured lookup tables `POLLEN_DISTANCES/POLLEN_SPEEDS`, `NECTAR_DISTANCES/NECTAR_SPEEDS` (sorted by distance), piecewise-linear interpolation, clamped at the ends. Defaults are the old 2-point linear curve until calibrated.
- Shot distance = Pedro odometry distance robot→Hive center (`Turret.USE_ODOMETRY_DISTANCE = true`), else Limelight `ty` distance. Calibration data MUST be collected with the same distance source.

### C. Flywheel Velocity PIDF Control & Servo Lever Gating
Operates in `RUN_WITHOUT_ENCODER` using battery-voltage-compensated (`12.0 / V_batt`) software Feedforward + asymmetric PID with iZone anti-windup:

$$\text{Power} = \text{clamp}_{[0,1]}\!\left(\frac{12.0}{V_{\text{batt}}}\left(kS + kF \cdot V_{\text{target}} + kP_{\text{active}} \cdot e + kI \cdot \int_{\text{iZone}} e\,dt\right)\right)$$

- `KS = 0.03`, `KF = 1.0 / 2800.0` ($\approx 0.0003571$)
- `KP = 0.0014`, `KP_RECOVERY = 0.0024` (when $e > 0$)
- `KI = 0.0004`, `I_ZONE = 120.0`, `MAX_INTEGRAL = 0.10`
- `KD = 0.0` (eliminates 28 CPR / 20 ticks/s quantization spikes)
- Ready window: `LOWER_VELOCITY_TOLERANCE = 35.0`, `UPPER_VELOCITY_TOLERANCE = 40.0`, settled `50 ms` on filtered velocity (`VELOCITY_FILTER_ALPHA = 0.35`).
- Servo lever (`shooter-servo`): speed-gated pulse-and-recover (`INDEXER_PULSE_MS = 180 ms` open at `0.0`, `INDEXER_CLOSE_SETTLE_MS = 220 ms` closed at `0.4` + flywheel recovery). TeleOp G2 `A` = gated fire, G2 `B` = emergency manual force-open. Autonomous `fireCommand()` shoots `AUTO_SHOT_COUNT = 4` gated pulses (each bounded by `1500 ms` deadline).
- Right intake feed (`InTake.java`): `RIGHT_POWER = 0.45` (`517.5 RPM`, `~1251.5 ticks/s`) under `RUN_USING_ENCODER` for battery-independent feed speed.

---

## 5. OpMode & Alliance Integration Rules

### A. Heading Unit Rule
- **CRITICAL**: Always instantiate Pedro Pathing poses with heading in **RADIANS**:
  ```java
  public static Pose autonomousEndPose = new Pose(x, y, Math.toRadians(headingDegrees));
  ```
  *Never pass raw degrees directly into `Pose(x, y, heading)`!*

### B. Driver Controls
- **Gamepad1**: sticks = drive; **bumpers = flower kicker** (right → 0.25, left → 0.8); B / D-pad L/R = alliance toggle; D-pad Up/Down (INIT) = start position.
- **Gamepad2**: **bumpers = shooter speed ±50**, **D-pad right/left = shooter speed ±5** (MANUAL mode); X = AUTO/MANUAL shooter; A (hold) = fire; Y = turret auto-track toggle; triggers = manual turret; left stick Y = left intake.

### C. Alliance Selection
- `OpModeStorage.alliance`: `Alliance.RED` vs `Alliance.BLUE`.
- Driver Toggle: Pressing **`Gamepad 1 B`** (or D-Pad Left/Right) toggles alliance live in both `init_loop()` and `loop()`.

---

## 6. Mandatory AI Agent Contribution Rule

> [!IMPORTANT]
> **TEAM CONTRIBUTION REQUIREMENT**: Whenever an AI agent or developer modifies hardware mapping, adds a new sensor/motor, alters PID control gains, updates gear ratios, or introduces new OpMode controls, **THIS SKILL FILE MUST BE UPDATED IMMEDIATELY** to keep all team members and future AI agents perfectly synchronized!