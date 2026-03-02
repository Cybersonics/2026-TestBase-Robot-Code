# 2026 Robot Code — Program Structure & Process Flow

> **Auto-generated documentation for `src/main/java/frc/robot/`**
> Cybersonics — 2026 TestBase Robot Code

---

## Table of Contents

1. [High-Level Architecture](#high-level-architecture)
2. [Startup & Initialization Flow](#startup--initialization-flow)
3. [Class Inventory](#class-inventory)
4. [Subsystems](#subsystems)
5. [Commands](#commands)
6. [Utility / Non-Subsystem Classes](#utility--non-subsystem-classes)
7. [Periodic Methods](#periodic-methods)
8. [Shuffleboard / Dashboard Tabs](#shuffleboard--dashboard-tabs)
9. [Controller Mappings](#controller-mappings)
10. [Connection Map — Objects, Suppliers, Consumers & Callbacks](#connection-map)
11. [Data Flow Diagrams](#data-flow-diagrams)

---

## High-Level Architecture

```
┌──────────────────────────────────────────────────────────────────────────────────┐
│                              WPILib Framework                                    │
│   Main.java ──► Robot.java (TimedRobot) ──► RobotContainer (wiring hub)         │
│                       │                           │                              │
│                 CommandScheduler            Subsystems + Commands                 │
│                 (runs periodics,            (declared & linked here)              │
│                  polls buttons,                                                   │
│                  executes commands)                                               │
└──────────────────────────────────────────────────────────────────────────────────┘
```

The project follows the **WPILib Command-Based paradigm**:
- **Subsystems** own hardware and expose capabilities.
- **Commands** use subsystems to perform actions.
- **RobotContainer** wires subsystems, commands, and operator input together.
- **Robot.java** runs the `CommandScheduler` every 20 ms; mode-specific methods handle auto/teleop transitions.

---

## Startup & Initialization Flow

```
1.  Main.main()
        └── RobotBase.startRobot(Robot::new)

2.  Robot() constructor
        └── new RobotContainer(Constants.PIGEONGYROENUM)
                ├── Gyro selection (PigeonGyro or NavXGyro singleton)
                ├── Drive.getInstance(_gyro)                  ← swerve drivetrain
                │
                ├── Motor subsystem instantiation:
                │       ├── new Constants()                   ← registers as SubsystemBase so periodic() runs
                │       ├── new IntakeMotor()                 ← intake roller + pickup arm
                │       ├── new shooterMotors()               ← 4× flywheel + feeder motors
                │       └── new FlywheelSysId(mainMotor)      ← SysId wrapper (receives lead SparkFlex)
                │
                ├── Supplier wiring:
                │       • robotPoseSupplier     → Drive::getPose
                │       • robotVelocitySupplier → Drive::getSpeedsWorld
                │       • shooterMuzzleV0Supplier → shooterMotors::getMuzzleVelocity
                │       └── shooterAimingSubsystem.getInstance(poseSup, velSup, muzzleV0Sup)
                │
                ├── shooterMotors.setTargetDistanceSupplier(
                │       () → _aiming_subsystem.distanceToTarget())
                │
                ├── shooterAimingSubsystem → Drive link:
                │       • ShooterSolverYaw       → shooterAimingSubsystem::getRobotRequiredYawRad
                │       • SolutionFound           → shooterAimingSubsystem::isAimingAllowed
                │       └── Drive.setup_shooter_solver_link(yawSup, flagSup)
                │
                ├── Camera × 2  (CAMERA1, CAMERA2) — **currently commented out**
                │       └── constructor receives Drive::addVisionMeasurement & Drive::getPose
                │
                ├── Field2d + PathPlannerLogging callbacks
                ├── GeneticPP_PIDTuning(Drive)
                │       └── Drive.addPIDTUNING(…)
                ├── CommandXboxController (driver controller, port 0)
                ├── configureNamedCommands()   ← PathPlanner named commands
                ├── autonomousOptions()        ← auto chooser on Competition tab
                │
                ├── SYSID_MODE toggle:
                │       ├── true  → configureSysIdBindings()  (flywheel/arm characterization)
                │       └── false → configureBindings()       (normal teleop)
                │
                ├── DriveCommand (default command for Drive subsystem)
                │       └── CommandScheduler.setDefaultCommand(Drive, DriveCommand)
                │
                ├── _aiming_subsystem.change_target(Constants.HopperPose)  ← initial aim target
                └── _shooterMotors.setPitchSupplier(
                        () → _aiming_subsystem.getShooterRequiredPitchRad())

3.  Robot.robotPeriodic()            ← called every 20 ms in all modes
        ├── CommandScheduler.getInstance().run()
        │       ├── polls triggers/buttons
        │       ├── runs default & scheduled commands (.execute())
        │       └── runs subsystem .periodic() methods:
        │               • Constants.periodic()        (reads tunable Shuffleboard values)
        │               • Drive.periodic()
        │               • Camera.periodic()   (×2, currently commented out)
        │               • aimingCalculator.periodic()
        │               • shooterMotors.periodic()    (reads pitch supplier)
        │               • IntakeMotor.periodic()      (publishes encoder telemetry)
        │               • FlywheelSysId.periodic()    (no-op outside SysId tests)
        │               • SwerveModule.periodic() (×4, simulation only)
        └── RobotContainer.checkPoseOverride()   ← manual pose inject from Tuning tab

4.  Robot.autonomousInit()
        └── RobotContainer.getAutonomousCommand() → schedule chosen auto

5.  Robot.teleopInit()
        └── cancel autonomous command
```

---

## Class Inventory

| Class | Type | Package | Singleton? |
|---|---|---|---|
| `Main` | Entry point | `frc.robot` | — |
| `Robot` | `TimedRobot` | `frc.robot` | — |
| `RobotContainer` | Wiring hub (POJO) | `frc.robot` | — |
| `Constants` | **Subsystem** (`SubsystemBase`) — static constants + runtime-tunable Shuffleboard values | `frc.robot` | ✗ (instantiated in RobotContainer) |
| `Drive` | **Subsystem** (`SubsystemBase`) | `subsystems.Locomotion` | ✅ `getInstance()` |
| `SwerveModule` | **Subsystem** (`SubsystemBase`) | `subsystems.Locomotion` | ✗ (×4 instances) |
| `Gyro` | **Interface** | `subsystems.Gyros` | — |
| `PigeonGyro` | **Subsystem** (`SubsystemBase`, impl `Gyro`) | `subsystems.Gyros` | ✅ `getInstance()` |
| `NavXGyro` | **Subsystem** (`SubsystemBase`, impl `Gyro`) | `subsystems.Gyros` | ✅ `getInstance()` |
| `Camera` | **Subsystem** (`SubsystemBase`) | `subsystems` | ✗ (×2 instances) |
| `shooterAimingSubsystem` | Orchestrator (POJO) | `subsystems.Intake_Index_Shoot` | ✗ (factory method) |
| `aimingCalculator` | **Subsystem** (`SubsystemBase`) | `subsystems.Intake_Index_Shoot` | ✗ (factory method) |
| `IntakeMotor` | **Subsystem** (`SubsystemBase`) — intake roller + pickup arm motors | `subsystems.Intake_Index_Shoot` | ✗ |
| `shooterMotors` | **Subsystem** (`SubsystemBase`) — flywheel (4×) + feeder motors | `subsystems.Intake_Index_Shoot` | ✗ |
| `FlywheelSysId` | **Subsystem** (`SubsystemBase`) — SysId characterization for flywheel | `subsystems.Intake_Index_Shoot` | ✗ |
| `template_motor_group` | Template (POJO) | `subsystems.ultilities` | — |
| `DriveCommand` | **Command** | `commands` | — |
| `FollowPathCommand103` | **Command** | `commands` | — |
| `GeneticPP_PIDTuning` | **Command** | `commands` | — |
| `TunableHolonomicController` | Controller (impl `PathFollowingController`) | `commands` | — |
| `DoNothingCommand` | **Command** (auto) | `commands.autos` | — |
| `DriveForwardSlow` | **Command** (auto) | `commands.autos` | — |
| `ShooterSolverSimulation` | Test harness (not for comp) | `simulation_not_for_comp` | — |

---

## Subsystems

### `Drive` — Swerve Drivetrain *(Singleton)*
**Extends:** `SubsystemBase`
**Location:** `subsystems/Locomotion/Drive.java`

**Owns:**
- 4× `SwerveModule` (frontLeft, frontRight, backLeft, backRight)
- `SwerveDrivePoseEstimator` (Extended Kalman Filter for localization)
- `RobotConfig` (from PathPlanner)
- Reference to `Gyro` (injected via constructor)

**Key Methods:**
| Method | Purpose |
|---|---|
| `periodic()` | Updates pose estimator from odometry + gyro every 20 ms |
| `processInput(fwd, strafe, omega, …)` | Core swerve kinematics: converts velocity commands → module speeds/angles; includes current limiting |
| `driveFieldRelativeAuto(speeds, ff)` | Converts field-relative autonomous speeds to robot-relative and calls `processInput()` |
| `addVisionMeasurement(pose, ts, stddevs)` | Receives vision corrections from `Camera` subsystem |
| `setup_shooter_solver_link(yawSup, flagSup)` | Links `shooterAimingSubsystem` yaw/flag suppliers for auto-aim |
| `PathCommandBuilder103(path, ctrl)` | Factory: builds a `FollowPathCommand103` for a given path |
| `getPose()` | Returns current estimated `Pose2d` |
| `getSpeedsWorld()` | Returns field-relative `ChassisSpeeds` |
| `resetPose(pose)` / `resetPoseRotation()` | Reset localization |

**Has periodic:** ✅

---

### `SwerveModule` — Individual Swerve Module (×4)
**Extends:** `SubsystemBase`
**Location:** `subsystems/Locomotion/SwerveModule.java`

**Owns:**
- 1× `SparkFlex` drive motor + encoder + PID controller
- 1× `SparkFlex` steer motor + absolute encoder + PID controller
- Simulation state variables

**Key Methods:**
| Method | Purpose |
|---|---|
| `periodic()` | Simulation only: updates simulated speed/position with first-order lag |
| `setSwerve(angle, speed, driveCorrect)` | Sets target angle and speed for this module |
| `getPosition()` / `getState()` | Returns encoder-based module state for odometry |

**Has periodic:** ✅ (simulation motor model)

---

### `Gyro` — Gyroscope Interface
**Location:** `subsystems/Gyros/Gyro.java`

Defines a common API for heading sensors. Two implementations:

#### `PigeonGyro` *(Singleton, default)*
**Extends:** `SubsystemBase` **implements** `Gyro`
**Hardware:** CTRE Pigeon 2 (CAN ID 5)

#### `NavXGyro` *(Singleton)*
**Extends:** `SubsystemBase` **implements** `Gyro`
**Hardware:** Studica NavX (MXP SPI)

Both provide: `getGyroHeading()`, `getRotation2d()`, `getGyroRotation2D()`, `zeroGyroHeading()`, `getPitchAngle()`

**Has periodic:** ✗ (no override)

---

### `Camera` — PhotonVision AprilTag Localization (×2)
**Extends:** `SubsystemBase`
**Location:** `subsystems/Camera.java`

**Owns:**
- `PhotonCamera` (connection to coprocessor)
- `PhotonPoseEstimator` (multi-tag and single-tag strategies)
- Standard deviation matrices for confidence estimation

**Key Methods:**
| Method | Purpose |
|---|---|
| `periodic()` | Polls camera for AprilTag detections, estimates pose, validates against current odometry, sends to `Drive` via `EstimateConsumer` callback |
| `pause_periodic(paused)` | Disables vision updates (driver toggle) |
| `guessMyOwnLocation(robotPose, visionEst)` | Auto-calibrates camera mount transform using calibration tags |
| `updateEstimationStdDevs(est, targets)` | Adjusts confidence based on # tags, distance, and ambiguity |

**Has periodic:** ✅

**Functional Interface:**
```java
@FunctionalInterface
public interface EstimateConsumer {
    void accept(Pose2d pose, double timestamp, Matrix<N3,N1> stdDevs);
}
```
Implemented by `Drive::addVisionMeasurement` (passed as method reference in constructor).

---

### `shooterAimingSubsystem` — Shooter Aiming Orchestrator
**Location:** `subsystems/Intake_Index_Shoot/shooterAimingSubsystem.java`
**Note:** This is a **plain Java object** (not `SubsystemBase`), but it owns an `aimingCalculator` which *is* a subsystem.

**Owns:**
- `aimingCalculator` instance (the ballistic solver subsystem)
- `Supplier<Pose2d>` for robot pose (with fault-tolerant wrapper)
- `Supplier<Transform2d>` for robot velocity (with fault-tolerant wrapper)
- `Supplier<Double>` for shooter muzzle V0 (from `shooterMotors::getMuzzleVelocity`)
- Target `Pose3d` (dynamically changes based on field position & alliance)

**Key Methods:**
| Method | Purpose |
|---|---|
| `AllowAiming(allow)` | Selects target (Hopper vs. NearField) based on robot position, enables/disables solver |
| `change_target(targetPose)` | Applies alliance-aware coordinate transform to target |
| `getRobotRequiredYawRad()` | Supplier output: required robot heading for auto-aim |
| `isAimingAllowed()` | Supplier output: whether aiming is currently active |
| `getShooterRequiredPitchRad()` | Delegates to aimingCalculator; returns required launch pitch angle |
| `distanceToTarget()` | Returns distance from robot to current target (used by shooterMotors for flywheel speed) |
| `setCameraUpdatesPaused(paused)` | Switches to backup poses when cameras are disabled |

**Has periodic:** ✗ (delegates to `aimingCalculator`)

---

### `aimingCalculator` — Ballistic Trajectory Solver
**Extends:** `SubsystemBase`
**Location:** `subsystems/Intake_Index_Shoot/aimingCalculator.java`

Solves the inverse ballistic problem: given robot state and target, compute required yaw and pitch angles to hit the target with a projectile.

**Key Methods:**
| Method | Purpose |
|---|---|
| `periodic()` | Recalculates kinematics solution at refresh rate; updates simulation trajectory visualization |
| `solveKinematics()` | Full solve: transforms poses, computes shooter velocity, calls `objectiveFunction()` |
| `solve2DTrajectory(…)` | Golden section search for optimal launch angle |
| `getRobotRequiredYawRad()` | Returns rate-limited required robot heading |
| `isShootingAllowed()` | Returns current shooting permission state |
| `AllowShooting(allowed)` | Enables/disables with watchdog timer |

**Has periodic:** ✅

---

### `Constants` — Robot Constants & Runtime-Tunable Values
**Extends:** `SubsystemBase`
**Location:** `Constants.java`

Holds all robot-wide constants (CAN IDs, PID gains, frame dimensions, camera transforms, AprilTag field layout, target poses) **and** acts as a `SubsystemBase` so that `periodic()` runs every 20 ms to read runtime-tunable values from Shuffleboard.

**Tunable values** (non-final, read back from Shuffleboard in `periodic()`):
- `MAGNUS_EFFECT_ACCEL` — counteracts gravity on projectile
- `FEEDER_DUTY_CYCLE`, `FEEDER_BELT_DUTY_CYCLE`, `FEEDER_ROLLER_DUTY_CYCLE`
- `INTAKE_ROLLER_DUTY_CYCLE`, `INTAKE_ARM_LIFT_DUTY_CYCLE`, `INTAKE_ARM_LOWER_DUTY_CYCLE`

**Constant groups** (static final):
- Flywheel motor config (ramp rates, current limits, PID gains, SVA feedforward, interpolation map data)
- Feeder motor config (ramp rates, current limits, duty cycles)
- Intake motor config (ramp rates, current limits, encoder conversion factors, soft limits)
- Shooter mount offsets (`SHOOTER_OFFSET_X/Y/Z_METERS`, `SHOOTER_YAW_TO_ROBOT_DEG`)
- Drive constants, module constants, frame constants
- Camera transforms, AprilTag field layout, target poses

**Has periodic:** ✅ — reads 7 tunable values from Shuffleboard `GenericEntry` objects every cycle

---

### `IntakeMotor` — Intake Roller & Pickup Arm
**Extends:** `SubsystemBase`
**Location:** `subsystems/Intake_Index_Shoot/IntakeMotor.java`

**Owns:**
- 1× `SparkFlex` intake roller motor + relative encoder
- 1× `SparkFlex` intake pickup arm motor + absolute encoder (with soft limits)
- Shuffleboard "Intake" layout on Competition tab (encoder position, roller RPM)

All configuration constants (duty cycles, ramp rates, current limits, encoder conversion factors) are read from `Constants`.

**Key Methods:**
| Method | Purpose |
|---|---|
| `periodic()` | Publishes pickup arm encoder position to Shuffleboard |
| `setIntakeSpeed()` | Spins intake roller at `Constants.INTAKE_ROLLER_DUTY_CYCLE` |
| `stopIntake()` | Stops intake roller |
| `liftIntake()` | Lifts pickup arm at `Constants.INTAKE_ARM_LIFT_DUTY_CYCLE` |
| `lowerIntake()` | Lowers pickup arm at `Constants.INTAKE_ARM_LOWER_DUTY_CYCLE` |
| `getIntakePosition()` | Returns current arm encoder position |
| `getIntakePickupMotor()` | Exposes `SparkFlex` for SysId characterization |
| `getIntakePickupEncoder()` | Exposes `AbsoluteEncoder` for SysId characterization |

**Has periodic:** ✅

---

### `shooterMotors` — Flywheel & Feeder Motors
**Extends:** `SubsystemBase`
**Location:** `subsystems/Intake_Index_Shoot/shooterMotors.java`

**Owns:**
- 4× `SparkFlex` flywheel motors (1 leader + 3 followers) with PID + SVA feedforward
- 1× `SparkMax` feeder motor + 1× `SparkMax` feeder follower
- 1× `SparkFlex` feeder belt motor
- 1× `SparkFlex` feeder roller motor
- 2× `InterpolatingDoubleTreeMap` (flywheel ↔ ball velocity conversion)
- Shuffleboard "Shooter" layout on Competition tab (flywheel velocity, dashboard state)
- Shuffleboard "Flywheel Speed" layout on Tuning tab (Ball Launch m/s, Flywheel Setpoint m/s)

All motor configuration constants (ramp rates, current limits, PID gains, SVA feedforward, interpolation map data) are read from `Constants`.

**Key Methods:**
| Method | Purpose |
|---|---|
| `periodic()` | Reads pitch supplier (or dashboard fallback) for future finger positioning |
| `setFlywheelSpeed()` | Sets flywheel to optimal speed via PID + interpolation map |
| `stopFlywheel()` | Stops all flywheel motors |
| `setFeederSpeed()` | Runs feeder wheel, belt, and roller at `Constants` duty cycles |
| `stopFeeder()` | Stops all feeder motors |
| `getMuzzleVelocity()` | Returns current ball exit velocity (sim: optimal; real: from encoder + interp map) |
| `getOptimalMuzzleVelocity()` | Reads desired ball speed from Shuffleboard |
| `getOptimalFlywheelSpeed()` | Converts desired ball speed → flywheel setpoint via interp map |
| `getFlyWheelVelocity()` | Returns raw flywheel encoder velocity (m/s) |
| `getMainFlywheelMotor()` | Exposes lead `SparkFlex` for SysId characterization |
| `setTargetDistanceSupplier(sup)` | Receives distance-to-target supplier from aiming subsystem |
| `setPitchSupplier(sup)` | Receives pitch angle supplier for finger positioning |

**Has periodic:** ✅

---

### `FlywheelSysId` — Flywheel System Identification
**Extends:** `SubsystemBase`
**Location:** `subsystems/Intake_Index_Shoot/FlywheelSysId.java`

Runs WPILib `SysIdRoutine` tests on the flywheel motor group. Drives the main SparkFlex with raw voltage and logs voltage + encoder velocity for the SysId tool to fit kS, kV, kA feedforward gains.

**Key Methods:**
| Method | Purpose |
|---|---|
| `sysIdQuasistatic(direction)` | Returns command for slow voltage ramp (1 V/s) |
| `sysIdDynamic(direction)` | Returns command for step voltage test (7V) |
| `periodic()` | No-op — SysIdRoutine handles driving and logging during tests |

**Usage:** Bind the 4 commands (quasistatic forward/reverse, dynamic forward/reverse) via `configureSysIdBindings()`, run each in teleop on blocks, pull WPILOG from roboRIO, open in SysId tool.

**Has periodic:** ✅ (no-op)

---

## Commands

### `DriveCommand` — Default Teleoperated Drive *(never finishes)*
**Extends:** `Command`
**Location:** `commands/DriveCommand.java`
**Requires:** `Drive`

Reads Xbox controller joysticks, applies dead zones, speed multipliers, joystick curves, and field-centric rotation. Passes processed (forward, strafe, omega) to `Drive.processInput()`.

**Speed modes:**
| Button | Speed |
|---|---|
| Left Bumper | 60% (default — turbo `1.0` currently commented out) |
| Right Trigger (partial) | 40% (slow for shooting) |
| Right Bumper | 25% (precision) |
| Neither | 60% (default) |

---

### `FollowPathCommand103` — Custom Path Following
**Extends:** `Command`
**Location:** `commands/FollowPathCommand103.java`
**Requires:** `Drive` (+ any event-triggered subsystems)

Follows a PathPlanner trajectory using a `TunableHolonomicController`. Built by `Drive.PathCommandBuilder103()`. Accumulates a cost function for GA fitness evaluation.

**Key data flow:**
```
PathPlannerPath → trajectory.sample(t) → controller.calculateFieldSpeeds()
    → Drive.driveFieldRelativeAuto() → Drive.processInput() → SwerveModules
```

---

### `GeneticPP_PIDTuning` — Genetic Algorithm PID Optimizer
**Extends:** `Command`
**Location:** `commands/GeneticPP_PIDTuning.java`
**Does NOT require Drive** (schedules `FollowPathCommand103` sub-commands internally)

Runs a genetic algorithm to evolve PID gains for path following. Each "individual" is a set of 6 PID values tested across multiple paths. Best gains are saved to `Preferences`.

---

### `TunableHolonomicController` — Runtime-Adjustable Path Controller
**Implements:** `PathFollowingController`
**Location:** `commands/TunableHolonomicController.java`

Wraps X/Y `PIDController` + theta `ProfiledPIDController` with runtime-settable gains. Used by both `FollowPathCommand103` and `GeneticPP_PIDTuning`.

---

### `DoNothingCommand` — No-Op Auto
**Extends:** `Command`
**Location:** `commands/autos/DoNothingCommand.java`
Immediately finishes. Used as a safe default autonomous.

### `DriveForwardSlow` — Slow Forward Drive Auto
**Extends:** `Command` | **Requires:** `Drive`
**Location:** `commands/autos/DriveForwardSlow.java`
Calls `Drive.processInput(-0.2, 0, 0, …)` — drives slowly forward until interrupted.

---

## Utility / Non-Subsystem Classes

| Class | Role |
|---|---|
| `Constants` | **Subsystem** (`SubsystemBase`) — all CAN IDs, PID gains, frame dimensions, camera transforms, AprilTag field layout, target poses. Also reads 7 runtime-tunable values from Shuffleboard in `periodic()` |
| `Constants.OperatorConstants` | Controller port assignments |
| `Constants.DriveConstants` | Pigeon CAN ID, module CAN IDs, PID gains |
| `Constants.DriveConstants.ModuleConstants` | Wheel diameter, gear ratios, encoder factors, torque constants |
| `Constants.DriveConstants.FrameConstants` | Wheelbase/trackwidth, kinematics, speed/accel limits |
| `Constants.CameraConstants` | Camera names and robot-to-camera transforms (enum) |
| `template_motor_group` | Copy-paste template for new motor groups |
| `ShooterSolverSimulation` | Standalone test harness for `aimingCalculator` (not deployed) |

---

## Periodic Methods

The `CommandScheduler` calls `periodic()` on every registered `SubsystemBase` every 20 ms.

| Class | `periodic()` | What it does |
|---|---|---|
| `Constants` | ✅ | Reads 7 tunable values from Shuffleboard (magnus accel, feeder duty cycles, intake duty cycles) |
| `Drive` | ✅ | Updates `SwerveDrivePoseEstimator` from odometry + gyro; publishes telemetry |
| `SwerveModule` (×4) | ✅ | Simulation only: first-order lag model for motor speed/position |
| `Camera` (×2) | ✅ | Polls PhotonVision, estimates pose from AprilTags, sends corrections to `Drive` *(currently commented out)* |
| `aimingCalculator` | ✅ | Recomputes ballistic solution; updates simulation trajectory visualization |
| `shooterMotors` | ✅ | Reads pitch supplier (or dashboard fallback) for future finger positioning |
| `IntakeMotor` | ✅ | Publishes pickup arm encoder position to Shuffleboard |
| `FlywheelSysId` | ✅ | No-op — SysIdRoutine handles driving/logging during tests; idle otherwise |
| `PigeonGyro` | ✗ | No periodic override |
| `NavXGyro` | ✗ | No periodic override |

Additionally, `Robot.robotPeriodic()` calls `CommandScheduler.getInstance().run()` which drives all of the above, then calls `RobotContainer.checkPoseOverride()` for manual pose injection from the Tuning tab.

---

## Shuffleboard / Dashboard Tabs

The codebase uses the WPILib Shuffleboard API (also compatible with Elastic Dashboard). All widgets are organized into two tabs:

### Competition Tab
Operational telemetry displayed during matches.

| Layout / Widget | Source Class | Contents |
|---|---|---|
| **"Velocity"** (list) | `Drive` | Module drive velocities |
| **"Steer Angles"** (list) | `Drive` | Module steer angles |
| Pose X / Y / θ | `Drive` | Current estimated pose from `SwerveDrivePoseEstimator` |
| **"Shooter"** (list) | `shooterMotors` | Flywheel velocity, dashboard state |
| **"Intake"** (list) | `IntakeMotor` | Arm encoder position, roller RPM |
| **"Aiming"** (list) | `aimingCalculator` | Solver status, yaw/pitch/TOF, target info |
| **"Auto Mode"** | `RobotContainer` | `SendableChooser` for autonomous selection |

### Tuning Tab
Adjustable values for pit testing and characterization. Values are read back by `Constants.periodic()` and `shooterMotors`.

| Layout / Widget | Source Class | Contents |
|---|---|---|
| **"Feeder Motors"** (list) | `Constants` | Feeder Wheel, Belt, Roller duty cycle knobs |
| **"Intake Motors"** (list) | `Constants` | Roller, Arm Lift, Arm Lower duty cycle knobs |
| Magnus Effect Accel | `Constants` | Tunable gravity-counteracting acceleration |
| **"Flywheel Speed"** (list) | `shooterMotors` | Ball Launch (m/s), Flywheel Setpoint (m/s) |
| flywheelPitchSupplier | `shooterMotors` | Dashboard fallback for pitch when no supplier connected |
| Sim MuzzleV0 STD | `aimingCalculator` | Simulated muzzle velocity standard deviation |
| **"Pose Override"** (list) | `RobotContainer` | X (m), Y (m), Heading (deg), Apply toggle |

---

## Connection Map

### Object Ownership & References

```
RobotContainer
 ├── _gyro ──────────────────► Gyro (PigeonGyro or NavXGyro singleton)
 ├── _drive ─────────────────► Drive (singleton)
 │    ├── frontLeft/Right ───► SwerveModule (×4)
 │    ├── backLeft/Right ────► SwerveModule (×4)
 │    ├── _gyro ─────────────► Gyro (injected)
 │    ├── robotPoseEstimate ─► SwerveDrivePoseEstimator
 │    ├── PID_TUNING ────────► GeneticPP_PIDTuning (back-reference)
 │    ├── ShooterSolverYawSupplier ──► Supplier<Double>
 │    └── AutoAimRequestedFlag ──────► Supplier<Boolean>
 │
 ├── _constants ─────────────► Constants (SubsystemBase — reads Shuffleboard tuning values)
 │
 ├── _intake ────────────────► IntakeMotor (SubsystemBase)
 │    ├── Intake ────────────► SparkFlex (roller motor)
 │    └── IntakePickup ──────► SparkFlex (arm motor + absolute encoder)
 │
 ├── _shooterMotors ─────────► shooterMotors (SubsystemBase)
 │    ├── MainFlywheelMotor ─► SparkFlex (leader, 3 followers)
 │    ├── Feeder ────────────► SparkMax (leader + 1 follower)
 │    ├── FeederBelt ────────► SparkFlex
 │    ├── FeederRoller ──────► SparkFlex
 │    ├── distanceToTargetSupplier ──► Supplier<Double> (from aiming subsystem)
 │    └── pitchSupplier ─────► Supplier<Double> (from aiming subsystem)
 │
 ├── _flywheelSysId ─────────► FlywheelSysId (SubsystemBase)
 │    └── mainMotor ─────────► SparkFlex (same object as shooterMotors.MainFlywheelMotor)
 │
 ├── _cameras (×2) ─────────► Camera  **— currently commented out —**
 │    ├── camera ────────────► PhotonCamera
 │    ├── photonPoseEstimator► PhotonPoseEstimator
 │    ├── estConsumer ───────► Drive::addVisionMeasurement (callback)
 │    └── robotPoseGetter ──► Drive::getPose (supplier)
 │
 ├── _aiming_subsystem ─────► shooterAimingSubsystem
 │    ├── _Shooter_Solver ──► aimingCalculator (SubsystemBase)
 │    ├── robotPoseSupplier ► Drive::getPose (wrapped with fault handling)
 │    ├── robotVelocitySupplier ► Drive::getSpeedsWorld (wrapped)
 │    └── shooterMuzzleV0Supplier ► shooterMotors::getMuzzleVelocity
 │
 ├── Pose Override (Tuning tab):
 │    ├── poseOverrideX/Y/Heading ► GenericEntry (Shuffleboard)
 │    └── poseOverrideApply ──────► GenericEntry (toggle → Drive.addVisionMeasurement)
 │
 ├── PID_TUNING ────────────► GeneticPP_PIDTuning (Command)
 │    ├── drive ─────────────► Drive (reference)
 │    └── tunableController ► TunableHolonomicController
 │
 ├── _driveCommand ─────────► DriveCommand (default command for Drive)
 │    ├── _drive ────────────► Drive (reference)
 │    └── _driveController ─► CommandXboxController
 │
 ├── driverController ──────► CommandXboxController (port 0)
 └── autoChooser ───────────► SendableChooser<Command>
```

### Supplier / Consumer Wiring

These are the **functional interfaces** (lambdas, method references, `Supplier<T>`) that connect subsystems:

```
┌─────────────────────────────────────────────────────────────────────────────┐
│                     SUPPLIER / CONSUMER DATA FLOW                           │
├─────────────────────────────────────────────────────────────────────────────┤
│                                                                             │
│  Drive::getPose ─────────── Supplier<Pose2d> ──────► shooterAimingSubsystem │
│                                                       (robotPoseSupplier)   │
│                                                                             │
│  Drive::getSpeedsWorld ──── Supplier<Transform2d> ─► shooterAimingSubsystem │
│                                                       (robotVelocitySupp.)  │
│                                                                             │
│  shooterMotors                                                              │
│    ::getMuzzleVelocity ──── Supplier<Double> ──────► shooterAimingSubsystem │
│                                                       (shooterMuzzleV0Sup)  │
│                                                                             │
│  shooterAimingSubsystem                                                     │
│    ::getRobotRequiredYawRad Supplier<Double> ──────► Drive                   │
│                                                       (ShooterSolverYawSup) │
│                                                                             │
│  shooterAimingSubsystem                                                     │
│    ::isAimingAllowed ────── Supplier<Boolean> ─────► Drive                   │
│                                                       (AutoAimRequestFlag)  │
│                                                                             │
│  shooterAimingSubsystem                                                     │
│    ::distanceToTarget ───── Supplier<Double> ──────► shooterMotors           │
│                                                       (distanceToTargetSup) │
│                                                                             │
│  shooterAimingSubsystem                                                     │
│    ::getShooterRequiredPitchRad                                             │
│                          ── Supplier<Double> ──────► shooterMotors           │
│                                                       (pitchSupplier)       │
│                                                                             │
│  Drive::addVisionMeasurement                                                │
│    (method ref) ─────────── EstimateConsumer ──────► Camera (×2)             │
│                                                       (estConsumer)         │
│                                              (currently commented out)      │
│                                                                             │
│  Drive::getPose ─────────── Supplier<Pose2d> ──────► Camera (×2)            │
│                                                       (robotPoseGetter)     │
│                                              (currently commented out)      │
│                                                                             │
│  Drive::getPose ─────────── Supplier<Pose2d> ──────► FollowPathCommand103   │
│                                                       (poseSupplier)        │
│                                                                             │
│  Drive::getSpeedsWorld ──── Supplier<ChassisSpeeds>► FollowPathCommand103   │
│                                                       (speedsSupplier)      │
│                                                                             │
│  Drive::driveFieldRelativeAuto                                              │
│    (method ref) ─────────── BiConsumer ────────────► FollowPathCommand103   │
│                                                       (output)              │
│                                                                             │
│  Shuffleboard GenericEntry  Supplier<Double> ──────► aimingCalculator       │
│    ("Sim MuzzleV0 STD")                               (shooterMuzzleV0Sup) │
│                                                                             │
│  shooterAimingSubsystem                                                     │
│    ::targetPoseSup ──────── Supplier<Pose3d> ──────► aimingCalculator       │
│                                                       (targetPoseGetter)    │
│                                                                             │
│  Shuffleboard (Tuning tab)  GenericEntry ──────────► Constants.periodic()   │
│    "Feeder Motors" layout   (×3 duty cycle entries)   (reads every 20ms)    │
│    "Intake Motors" layout   (×3 duty cycle entries)                         │
│    "Magnus Effect Accel"    (×1 entry)                                      │
│                                                                             │
│  Shuffleboard (Tuning tab)  GenericEntry ──────────► RobotContainer         │
│    "Pose Override" layout   (X, Y, Heading, Apply)    .checkPoseOverride()  │
│                                                       → Drive.addVision…()  │
└─────────────────────────────────────────────────────────────────────────────┘
```

### Controller Bindings (RobotContainer.configureBindings)

All action bindings use `whileTrue()` + `StartEndCommand` or `RunCommand` to ensure motors stop cleanly when the button is released **or** the robot is disabled mid-press.

| Button | Binding Pattern | Action |
|---|---|---|
| **B** | `onTrue(InstantCommand)` | `Drive.resetPoseRotation()` — zero heading |
| **Start** | `onTrue(InstantCommand)` | `toggleCameraPoseUpdate()` — pause/resume cameras + aiming |
| **Right Trigger** | `whileTrue(StartEndCommand)` | Start: `shooterAimingSubsystem.AllowAiming(true)` · End: `AllowAiming(false)` |
| **X** | `whileTrue(RunCommand + finallyDo)` | Run: `shooterMotors.setFlywheelSpeed()` every 20 ms · Finally: `stopFlywheel()` |
| **Y** | `whileTrue(StartEndCommand)` | Start: `shooterMotors.setFeederSpeed()` · End: `stopFeeder()` |
| **Left Bumper** | `whileTrue(StartEndCommand)` | Start: `IntakeMotor.setIntakeSpeed()` · End: `stopIntake()` |
| **POV Down** | `onTrue(InstantCommand)` | `IntakeMotor.lowerIntake()` |
| **POV Up** | `onTrue(InstantCommand)` | `IntakeMotor.liftIntake()` |

**Note:** Left Bumper is also used by `DriveCommand` internally for speed mode selection (reads the raw HID button). When held, it activates intake **and** sets drive speed to 60% (same as default, effectively no change — the turbo behavior is currently commented out in `DriveCommand`).

### PathPlanner Named Commands (RobotContainer.configureNamedCommands)

| Name | Action |
|---|---|
| `"ShootAtTarget"` | `shooterAimingSubsystem.AllowAiming(true)` |
| `"StopShoot"` | `shooterAimingSubsystem.AllowAiming(false)` |
| `"ChangeTargetHopper"` | `shooterAimingSubsystem.change_target(HopperPose)` |
| `"ChangeTargetNearFieldLeft"` | `shooterAimingSubsystem.change_target(nearfieldLeftPose)` |
| `"ChangeTargetNearFieldRight"` | `shooterAimingSubsystem.change_target(nearfieldRightPose)` |

---

## Controller Mappings

Two Xbox controllers are used: **Driver** (port 0) and **Operator** (port 1).

> Configured in `RobotContainer.configureBindings()` and `DriveCommand`.
> Set `Constants.SYSID_MODE = true` to swap to SysId bindings instead.

### Driver Controller (Port 0)

```
          ┌─────────────────────────────────────────────────────────┐
          │                   XBOX CONTROLLER                       │
          │                                                         │
          │    [LB] Turbo (100%)          [RB] Precision (25%)      │
          │    [LT] Field-Centric Toggle  [RT] Slow for Aiming(40%)│
          │                                                         │
          │      ┌───┐                      ┌───┐                  │
          │      │ L │ Drive               │ R │ Rotation          │
          │      │Joy│ Forward/Strafe      │Joy│ Yaw               │
          │      └───┘                      └───┘                  │
          │                                                         │
          │    [B] Reset Pose Rotation                              │
          │    [Start] Toggle Camera Updates                        │
          └─────────────────────────────────────────────────────────┘
```

| Input | Action | Source |
|---|---|---|
| **Left Stick Y** | Drive forward / backward | `DriveCommand.execute()` |
| **Left Stick X** | Drive strafe left / right | `DriveCommand.execute()` |
| **Right Stick X** | Rotate (yaw), max 720°/s | `DriveCommand.execute()` |
| **Left Trigger** | Hold for field-centric driving (default is robot-centric) | `DriveCommand.execute()` |
| **Left Bumper** | Hold for turbo mode (100% speed) | `DriveCommand.execute()` |
| **Right Trigger** | Hold for aiming speed (40% speed) | `DriveCommand.execute()` |
| **Right Bumper** | Hold for precision mode (25% speed) | `DriveCommand.execute()` |
| **B** | Reset pose rotation (re-zero field-centric heading) | `RobotContainer.configureBindings()` |
| **Start** | Toggle camera pose updates on/off | `RobotContainer.configureBindings()` |
| **Right Trigger** (also) | Hold to enable shooter aiming | `RobotContainer.configureBindings()` |

#### Speed Modes (Priority Order)

| Condition | Speed Multiplier |
|---|---|
| Left Bumper held | **100%** (turbo) |
| Right Trigger held | **40%** (aiming) |
| Right Bumper held | **25%** (precision) |
| None | **60%** (default) |

#### Drive Mode

| Mode | Behavior |
|---|---|
| **Robot-Centric** (default) | Forward = direction robot faces |
| **Field-Centric** (Left Trigger held) | Forward = always toward far wall; auto-rotated for Red alliance |

### Operator Controller (Port 1)

```
          ┌─────────────────────────────────────────────────────────┐
          │                   XBOX CONTROLLER                       │
          │                                                         │
          │    [LB] Intake On             [RB]                      │
          │    [LT] Flywheel Spin-Up      [RT] Feeder Fire          │
          │                                                         │
          │      ┌───┐                      ┌───┐                  │
          │      │ L │ Intake Arm          │ R │ Aiming Offset     │
          │      │Joy│ Raise/Lower         │Joy│ X/Y Target Nudge  │
          │      └───┘                      └───┘                  │
          │                                                         │
          │         D-Pad Left: Hood ▲ Raise                       │
          │         D-Pad Right: Hood ▼ Lower                      │
          └─────────────────────────────────────────────────────────┘
```

| Input | Action | Source |
|---|---|---|
| **Left Trigger** | Hold to spin up flywheel (continuous speed updates) | `RobotContainer.configureBindings()` |
| **Right Trigger** | Hold to run feeder (fire note) | `RobotContainer.configureBindings()` |
| **Left Bumper** | Hold to run intake roller | `RobotContainer.configureBindings()` |
| **Left Stick X** (> 0.5) | Hold to lower intake arm | `RobotContainer.configureBindings()` |
| **Left Stick X** (< −0.5) | Hold to raise intake arm | `RobotContainer.configureBindings()` |
| **Right Stick Y** | Aiming target X offset (forward/back nudge, deadband ±0.1) | `RobotContainer.configureBindings()` |
| **Right Stick X** | Aiming target Y offset (left/right nudge, deadband ±0.1) | `RobotContainer.configureBindings()` |
| **D-Pad Left** | Hold to raise hood (servo +0.001/cycle) | `RobotContainer.configureBindings()` |
| **D-Pad Right** | Hold to lower hood (servo −0.001/cycle) | `RobotContainer.configureBindings()` |

### SysId Mode Bindings (Driver Controller — `SYSID_MODE = true`)

> ⚠️ **Never active during competition** — blocked when FMS is attached.

| Input | Action |
|---|---|
| **D-Pad Up** | Flywheel quasistatic forward |
| **D-Pad Down** | Flywheel quasistatic reverse |
| **D-Pad Right** | Flywheel dynamic forward |
| **D-Pad Left** | Flywheel dynamic reverse |

### PathPlanner Named Commands (Autonomous)

| Command Name | Action |
|---|---|
| `"ShootAtTarget"` | Enable shooter aiming |
| `"StopShoot"` | Disable shooter aiming |
| `"ChangeTargetHopper"` | Aim at hopper |
| `"ChangeTargetNearFieldLeft"` | Aim at near-field left |
| `"ChangeTargetNearFieldRight"` | Aim at near-field right |

---

## Data Flow Diagrams

### Teleop Drive Flow

```
Xbox Controller
    │
    ▼
DriveCommand.execute()
    ├── read joystick axes
    ├── apply deadzone, speed multiplier, exponent curve
    ├── field-centric rotation (if left trigger not held)
    │       └── rotate by Drive.getPose().getRotation()
    ├── detect dead stick (all zeros)
    │
    ▼
Drive.processInput(forward, strafe, omega, deadStick, false, false)
    ├── if AutoAimRequestedFlag == true:
    │       └── override omega with ShooterSolverYawSupplier.get()
    ├── calculate angleCommand (target heading)
    ├── P-control: omega_out = angleErr × 4
    ├── swerve kinematics → module speeds & angles
    ├── current limiting (scale if > 170A total)
    ├── normalize speeds to max physical speed
    │
    ▼
SwerveModule.setSwerve(angle, speed) × 4
    ├── optimize wheel direction (avoid >90° pivots)
    └── set drive PID setpoint + steer PID setpoint
```

### Vision Pose Correction Flow *(cameras currently commented out in RobotContainer)*

```
PhotonVision Coprocessor
    │
    ▼
Camera.periodic()  (×2 cameras, each independent)
    ├── poll camera.getAllUnreadResults()
    ├── for each frame with AprilTag targets:
    │       ├── multi-tag? → photonPoseEstimator.estimateCoprocMultiTagPose()
    │       └── single-tag → photonPoseEstimator.estimateLowestAmbiguityPose()
    ├── updateEstimationStdDevs() → confidence matrix
    ├── sanity check: |vision - odometry| < 20m
    │
    ▼
estConsumer.accept(pose, timestamp, stdDevs)
    ═══ Drive::addVisionMeasurement (method reference) ═══
    │
    ▼
Drive.addVisionMeasurement(pose, timestamp, stdDevs)
    └── SwerveDrivePoseEstimator.addVisionMeasurement()
            └── Extended Kalman Filter correction step
```

### Auto-Aim (Shooter Solver) Flow

```
On startup: _aiming_subsystem.change_target(Constants.HopperPose)
            _shooterMotors.setPitchSupplier(() → _aiming_subsystem.getShooterRequiredPitchRad())
            _shooterMotors.setTargetDistanceSupplier(() → _aiming_subsystem.distanceToTarget())

Driver pulls Right Trigger (whileTrue → StartEndCommand)
    │
    ▼
Start: shooterAimingSubsystem.AllowAiming(true)
    ├── selects target based on robot position on field:
    │       ├── in local zone → HopperPose
    │       └── outside zone  → nearfieldLeft or nearfieldRight
    └── aimingCalculator.AllowShooting(true)

    ┌──────── aimingCalculator.periodic() (every 20ms) ────────┐
    │  solveKinematics()                                        │
    │  ├── get robot pose (from Drive via supplier)             │
    │  ├── get robot velocity (from Drive via supplier)         │
    │  ├── get muzzle V0 (from shooterMotors via supplier)      │
    │  ├── transform to shooter world pose                      │
    │  │       (using Constants.SHOOTER_OFFSET_X/Y/Z_METERS)    │
    │  ├── compute shooter velocity (translation + rotation)    │
    │  ├── guard: skip if shooter_xy_vector magnitude < 1e-6    │
    │  ├── objectiveFunction():                                 │
    │  │   ├── Δx, Δy, Δz to target                            │
    │  │   ├── project to 2D                                    │
    │  │   ├── golden section search → optimal launch angle     │
    │  │   ├── compute required yaw (with rate limiting)        │
    │  │   └── store Solution (yaw, pitch, TOF, status)         │
    │  └── publish to Shuffleboard ("Aiming" on Competition)    │
    └───────────────────────────────────────────────────────────┘

Meanwhile, in Drive.processInput():
    ├── AutoAimRequestedFlag.get() == true?
    │       YES → useAngleCommandNotOmega = true
    │             angleCommand = ShooterSolverYawSupplier.get()
    │             (robot auto-rotates to aim at target)
    └── normal kinematics continues with new heading target

Meanwhile, in shooterMotors.periodic():
    └── pitchSupplier.get() → reads required pitch from aimingCalculator
        (future: drives finger positioning servo)

End (release trigger or disable): shooterAimingSubsystem.AllowAiming(false)
```

### Teleop Shooter & Intake Flow

```
Driver holds X (whileTrue → RunCommand + finallyDo):
    │  shooterMotors.setFlywheelSpeed() called every 20ms
    │  ├── reads optimal muzzle velocity from "Ball Launch (mps)" Shuffleboard entry
    │  ├── converts ball velocity → flywheel setpoint via InterpolatingDoubleTreeMap
    │  └── sets PID reference on lead SparkFlex (followers follow)
    │  On release / disable: shooterMotors.stopFlywheel()
    │
Driver holds Y (whileTrue → StartEndCommand):
    │  Start: shooterMotors.setFeederSpeed()
    │  ├── Feeder wheel at Constants.FEEDER_DUTY_CYCLE
    │  ├── Belt at Constants.FEEDER_BELT_DUTY_CYCLE
    │  └── Roller at Constants.FEEDER_ROLLER_DUTY_CYCLE
    │  End: shooterMotors.stopFeeder()
    │
Driver holds Left Bumper (whileTrue → StartEndCommand):
    │  Start: IntakeMotor.setIntakeSpeed()
    │  │      → roller at Constants.INTAKE_ROLLER_DUTY_CYCLE
    │  End: IntakeMotor.stopIntake()
    │
Driver presses POV Down / Up (onTrue → InstantCommand):
    └── IntakeMotor.lowerIntake() / liftIntake()
        → arm at Constants.INTAKE_ARM_LOWER/LIFT_DUTY_CYCLE (latched, no auto-stop)
```

### Manual Pose Override Flow

```
Tuning tab → "Pose Override" layout
    ├── Driver types X (m), Y (m), Heading (deg) into Shuffleboard
    └── Toggles "Apply" to true
            │
            ▼
RobotContainer.checkPoseOverride()  (called from Robot.robotPeriodic())
    ├── reads X, Y, Heading from GenericEntry
    ├── constructs Pose2d
    ├── calls Drive.addVisionMeasurement(pose, now, [0,0,0])
    │       └── zero std devs → pose estimator snaps to entered values
    └── resets "Apply" toggle to false (one-shot)
```

### Autonomous Path Following Flow

```
Robot.autonomousInit()
    └── autoChooser.getSelected()  (e.g. PathPlanner auto)
        │
        ▼
    PathPlanner AutoBuilder
        └── Drive.PathCommandBuilder103(path, controller)
                │
                ▼
            FollowPathCommand103
                │
                ├── initialize():
                │       ├── flip path for red alliance if needed
                │       ├── generate trajectory from current pose/speed
                │       └── start timer + event scheduler
                │
                ├── execute() (every 20ms):
                │       ├── sample trajectory at current time
                │       ├── controller.calculateFieldSpeeds(currentPose, targetState)
                │       ├── accumulate cost function (position + rotation + velocity errors)
                │       └── output.accept(targetSpeeds, feedforwards)
                │               └── Drive.driveFieldRelativeAuto()
                │                       └── Drive.processInput()
                │                               └── SwerveModules
                │
                └── isFinished(): timer elapsed trajectory total time
```

### Genetic Algorithm PID Tuning Flow

```
GeneticPP_PIDTuning (Command, selected via autoChooser)
    │
    ├── initialize():
    │       ├── load seed PID values from Preferences
    │       ├── create population of 6 individuals
    │       │       ├── 1× elite (best known)
    │       │       ├── 2× jittered variants
    │       │       └── 3× random
    │       └── begin evaluating individual[0] on path[0]
    │
    ├── execute() (every 20ms):
    │       ├── if activeCmd still running:
    │       │       └── check cost threshold → abort if > 2000
    │       ├── path finished:
    │       │       ├── accumulate cost
    │       │       ├── advance to next path (0..5)
    │       │       └── if all paths done for this individual:
    │       │               ├── record fitness
    │       │               └── advance to next individual
    │       └── all individuals evaluated:
    │               ├── saveBestToPreferences()
    │               ├── evolvePopulation():
    │               │       ├── sort by fitness
    │               │       ├── preserve 3 elites
    │               │       ├── tournament selection → parents
    │               │       ├── BLX-α crossover → offspring
    │               │       └── Gaussian mutation
    │               └── start next generation
    │
    └── after 15 generations: running = false, best saved
```

---

*End of documentation.*
