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
8. [Connection Map — Objects, Suppliers, Consumers & Callbacks](#connection-map)
9. [Data Flow Diagrams](#data-flow-diagrams)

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
                ├── shooterAimingSubsystem.getInstance(…)     ← aiming solver
                │       └── new aimingCalculator(…)           ← ballistic math engine
                ├── Supplier wiring:
                │       • robotPoseSupplier    → Drive::getPose
                │       • robotVelocitySupplier→ Drive::getSpeedsWorld
                │       • ShooterSolverYaw     → shooterAimingSubsystem::getRobotRequiredYawRad
                │       • SolutionFound        → shooterAimingSubsystem::isShootingAllowed
                │       └── Drive.setup_shooter_solver_link(yawSup, flagSup)
                ├── Camera × 2  (CAMERA1, CAMERA2)
                │       └── constructor receives Drive::addVisionMeasurement & Drive::getPose
                ├── GeneticPP_PIDTuning(Drive)
                │       └── Drive.addPIDTUNING(…)
                ├── CommandXboxController (driver controller, port 0)
                ├── configureNamedCommands()   ← PathPlanner named commands
                ├── autonomousOptions()        ← auto chooser on SmartDashboard
                ├── configureBindings()        ← button → InstantCommand mappings
                └── DriveCommand (default command for Drive subsystem)
                        └── CommandScheduler.setDefaultCommand(Drive, DriveCommand)

3.  Robot.robotPeriodic()            ← called every 20 ms in all modes
        └── CommandScheduler.getInstance().run()
                ├── polls triggers/buttons
                ├── runs default & scheduled commands (.execute())
                └── runs subsystem .periodic() methods:
                        • Drive.periodic()
                        • Camera.periodic()   (×2)
                        • aimingCalculator.periodic()
                        • SwerveModule.periodic() (×4, simulation only)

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
| `Constants` | Static constants | `frc.robot` | — |
| `Drive` | **Subsystem** (`SubsystemBase`) | `subsystems.Locomotion` | ✅ `getInstance()` |
| `SwerveModule` | **Subsystem** (`SubsystemBase`) | `subsystems.Locomotion` | ✗ (×4 instances) |
| `Gyro` | **Interface** | `subsystems.Gyros` | — |
| `PigeonGyro` | **Subsystem** (`SubsystemBase`, impl `Gyro`) | `subsystems.Gyros` | ✅ `getInstance()` |
| `NavXGyro` | **Subsystem** (`SubsystemBase`, impl `Gyro`) | `subsystems.Gyros` | ✅ `getInstance()` |
| `Camera` | **Subsystem** (`SubsystemBase`) | `subsystems` | ✗ (×2 instances) |
| `shooterAimingSubsystem` | Orchestrator (POJO) | `subsystems.Intake_Index_Shoot` | ✗ (factory method) |
| `aimingCalculator` | **Subsystem** (`SubsystemBase`) | `subsystems.Intake_Index_Shoot` | ✗ (factory method) |
| `IntakeMotor` | Motor wrapper (POJO) | `subsystems.Intake_Index_Shoot` | ✗ (currently commented out) |
| `shooterMotors` | Motor wrapper (POJO) | `subsystems.Intake_Index_Shoot` | ✗ (currently commented out) |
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
- Target `Pose3d` (dynamically changes based on field position & alliance)

**Key Methods:**
| Method | Purpose |
|---|---|
| `AllowAiming(allow)` | Selects target (Hopper vs. NearField) based on robot position, enables/disables solver |
| `change_target(targetPose)` | Applies alliance-aware coordinate transform to target |
| `getRobotRequiredYawRad()` | Supplier output: required robot heading for auto-aim |
| `isShootingAllowed()` | Supplier output: whether a valid ballistic solution exists |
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

### `IntakeMotor` — Intake Motor Controller *(currently commented out in RobotContainer)*
**Location:** `subsystems/Intake_Index_Shoot/IntakeMotor.java`
**Plain Java object** (not `SubsystemBase`). Wraps a SparkMax motor with velocity PID.

### `shooterMotors` — Flywheel & Feeder Motors *(currently commented out in RobotContainer)*
**Location:** `subsystems/Intake_Index_Shoot/shooterMotors.java`
**Plain Java object** (not `SubsystemBase`). Manages 4× flywheel + 2× feeder motors in leader/follower config.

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
| Left Bumper | 100% (turbo) |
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
| `Constants` | All CAN IDs, PID gains, frame dimensions, camera transforms, AprilTag field layout, target poses |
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
| `Drive` | ✅ | Updates `SwerveDrivePoseEstimator` from odometry + gyro; publishes telemetry |
| `SwerveModule` (×4) | ✅ | Simulation only: first-order lag model for motor speed/position |
| `Camera` (×2) | ✅ | Polls PhotonVision, estimates pose from AprilTags, sends corrections to `Drive` |
| `aimingCalculator` | ✅ | Recomputes ballistic solution; updates simulation trajectory visualization |
| `PigeonGyro` | ✗ | No periodic override |
| `NavXGyro` | ✗ | No periodic override |

Additionally, `Robot.robotPeriodic()` calls `CommandScheduler.getInstance().run()` which drives all of the above.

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
 ├── _cameras (×2) ─────────► Camera
 │    ├── camera ────────────► PhotonCamera
 │    ├── photonPoseEstimator► PhotonPoseEstimator
 │    ├── estConsumer ───────► Drive::addVisionMeasurement (callback)
 │    └── robotPoseGetter ──► Drive::getPose (supplier)
 │
 ├── _aiming_subsystem ─────► shooterAimingSubsystem
 │    ├── _Shooter_Solver ──► aimingCalculator (SubsystemBase)
 │    ├── robotPoseSupplier ► Drive::getPose (wrapped with fault handling)
 │    └── robotVelocitySupplier ► Drive::getSpeedsWorld (wrapped)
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
│  shooterAimingSubsystem                                                     │
│    ::getRobotRequiredYawRad Supplier<Double> ──────► Drive                   │
│                                                       (ShooterSolverYawSup) │
│                                                                             │
│  shooterAimingSubsystem                                                     │
│    ::isShootingAllowed ──── Supplier<Boolean> ─────► Drive                   │
│                                                       (AutoAimRequestFlag)  │
│                                                                             │
│  Drive::addVisionMeasurement                                                │
│    (method ref) ─────────── EstimateConsumer ──────► Camera (×2)             │
│                                                       (estConsumer)         │
│                                                                             │
│  Drive::getPose ─────────── Supplier<Pose2d> ──────► Camera (×2)            │
│                                                       (robotPoseGetter)     │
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
│    ("Shooter Solver…V0")                              (shooterMuzzleV0Sup)  │
│                                                                             │
│  shooterAimingSubsystem                                                     │
│    ::targetPoseSup ──────── Supplier<Pose3d> ──────► aimingCalculator       │
│                                                       (targetPoseGetter)    │
└─────────────────────────────────────────────────────────────────────────────┘
```

### Controller Bindings (RobotContainer.configureBindings)

| Button | Action | Target |
|---|---|---|
| **B** | `onTrue` | `Drive.resetPoseRotation()` (zero heading) |
| **Start** | `onTrue` | `toggleCameraPoseUpdate()` (pause/resume all cameras + aiming) |
| **Right Trigger** pressed | `onTrue` | `shooterAimingSubsystem.AllowAiming(true)` |
| **Right Trigger** released | `onFalse` | `shooterAimingSubsystem.AllowAiming(false)` |

### PathPlanner Named Commands (RobotContainer.configureNamedCommands)

| Name | Action |
|---|---|
| `"ShootAtTarget"` | `shooterAimingSubsystem.AllowAiming(true)` |
| `"StopShoot"` | `shooterAimingSubsystem.AllowAiming(false)` |
| `"ChangeTargetHopper"` | `shooterAimingSubsystem.change_target(HopperPose)` |
| `"ChangeTargetNearFieldLeft"` | `shooterAimingSubsystem.change_target(nearfieldLeftPose)` |
| `"ChangeTargetNearFieldRight"` | `shooterAimingSubsystem.change_target(nearfieldRightPose)` |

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

### Vision Pose Correction Flow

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
Driver pulls Right Trigger
    │
    ▼
RobotContainer: shooterAimingSubsystem.AllowAiming(true)
    ├── selects target based on robot position on field:
    │       ├── in local zone → HopperPose
    │       └── outside zone  → nearfieldLeft or nearfieldRight
    └── aimingCalculator.AllowShooting(true)

    ┌──────── aimingCalculator.periodic() (every 20ms) ────────┐
    │  solveKinematics()                                        │
    │  ├── get robot pose (from Drive via supplier)             │
    │  ├── get robot velocity (from Drive via supplier)         │
    │  ├── transform to shooter world pose                      │
    │  ├── compute shooter velocity (translation + rotation)    │
    │  ├── objectiveFunction():                                 │
    │  │   ├── Δx, Δy, Δz to target                            │
    │  │   ├── project to 2D                                    │
    │  │   ├── golden section search → optimal launch angle     │
    │  │   ├── compute required yaw (with rate limiting)        │
    │  │   └── store Solution (yaw, pitch, TOF, status)         │
    │  └── publish to Shuffleboard                              │
    └───────────────────────────────────────────────────────────┘

Meanwhile, in Drive.processInput():
    ├── AutoAimRequestedFlag.get() == true?
    │       YES → useAngleCommandNotOmega = true
    │             angleCommand = ShooterSolverYawSupplier.get()
    │             (robot auto-rotates to aim at target)
    └── normal kinematics continues with new heading target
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
