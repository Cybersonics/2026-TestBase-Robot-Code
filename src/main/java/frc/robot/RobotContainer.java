// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.Camera;
import frc.robot.subsystems.Gyros.Gyro;
import frc.robot.subsystems.Gyros.NavXGyro;
import frc.robot.subsystems.Gyros.PigeonGyro;
import frc.robot.subsystems.Intake_Index_Shoot.FlywheelSysId;
import frc.robot.subsystems.Intake_Index_Shoot.IntakeMotor;
import frc.robot.subsystems.Flipper;
import frc.robot.subsystems.Intake_Index_Shoot.shooterAimingSubsystem;
import frc.robot.subsystems.Intake_Index_Shoot.shooterMotors;
import frc.robot.subsystems.Locomotion.Drive;
import frc.robot.subsystems.Locomotion.SwerveModule;
import frc.robot.subsystems.utilities.CANHealthMonitor;
import frc.robot.commands.DriveCommand;
import frc.robot.commands.GeneticPP_PIDTuning;
import frc.robot.commands.LineAlignCommand;
import frc.robot.commands.named_commands.AutoAimCommand;
import frc.robot.commands.named_commands.LiftIntakeCommand;
import frc.robot.commands.named_commands.LowerIntakeCommand;
import frc.robot.commands.named_commands.RunIntakeCommand;
import frc.robot.commands.named_commands.ShootCommand;
import frc.robot.commands.named_commands.SpinUpCommand;

import java.util.List;
import java.util.function.Supplier;
import java.util.ArrayList;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.util.PathPlannerLogging;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardLayout;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInLayouts;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.Timer;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in
 * the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of
 * the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
    private ShuffleboardTab compTab = Shuffleboard.getTab("Competition");
    private final Field2d field;
    private IntakeMotor _intake;
    private Flipper _flipper;
    private shooterMotors _shooterMotors;
    private FlywheelSysId _flywheelSysId;
    private Constants _constants; // Instantiated so periodic() runs and Shuffleboard values update

    /****************************************************************
     * Manual Pose Override (Tuning tab)
     * Type X, Y, Heading into the dashboard and toggle "Apply" to
     * inject the pose via addVisionMeasurement with zero std devs.
     *****************************************************************/
    private ShuffleboardTab tuningTab = Shuffleboard.getTab("Tuning");
    private ShuffleboardLayout poseOverrideLayout = tuningTab.getLayout("Pose Override", BuiltInLayouts.kList);
    private GenericEntry poseOverrideX       = poseOverrideLayout.add("X (meters)", 0.0).getEntry();
    private GenericEntry poseOverrideY       = poseOverrideLayout.add("Y (meters)", 0.0).getEntry();
    private GenericEntry poseOverrideHeading = poseOverrideLayout.add("Heading (deg)", 0.0).getEntry();
    private GenericEntry poseOverrideApply   = poseOverrideLayout.add("Apply", false).getEntry();

    // Subsystem singletons (exposed as statics for convenience in this project)
    public static Gyro _gyro; // the chosen gyro implementation
    public static Drive _drive; // drivetrain subsystem

    // Camera helpers - the list length/config is driven by Constants
    public static List<Camera> _cameras = new ArrayList<>();
    private boolean cameras_paused = false;

    /****************************************************************
     * Camera Health Monitoring
     * If ALL cameras stop reporting targets for longer than
     * CAMERA_STALE_TIMEOUT_SECONDS, auto-pause camera pose updates
     * and vibrate both controllers to alert the drivers.
     *****************************************************************/
    private static final double CAMERA_STALE_TIMEOUT_SECONDS = 5.0;
    private boolean cameraHealthFaulted = false;

    // Camera Health dashboard widgets (Competition tab)
    private final ShuffleboardLayout cameraHealthLayout =
            compTab.getLayout("Camera Health", BuiltInLayouts.kList)
                   .withSize(2, 3)
                   .withPosition(6, 0);
    private final GenericEntry cameraStatusText =
            cameraHealthLayout.add("Camera Status", "Initializing...")
                              .withWidget(BuiltInWidgets.kTextView)
                              .getEntry();
    private final GenericEntry cameraAllOkEntry =
            cameraHealthLayout.add("All Cameras OK", true)
                              .withWidget(BuiltInWidgets.kBooleanBox)
                              .getEntry();

    /****************************************************************
     * CAN Bus Health Monitoring
     * Periodically polls every registered CAN device for faults.
     * If any faults are detected, vibrates controllers and displays
     * human-readable status on the Competition Shuffleboard tab.
     *****************************************************************/
    // private CANHealthMonitor _canHealthMonitor;
    private boolean shooterAimingLockedOut = false; // true when shooter CAN is dead
    private boolean canHealthFaulted = false;       // true when ANY CAN device is faulted

    // Rumble pulse tracking — rumble fires for RUMBLE_DURATION_SECONDS then stops
    private static final double RUMBLE_DURATION_SECONDS = 0.5;
    private double rumbleStartTimestamp = 0.0;       // FPGA timestamp when rumble was triggered
    private boolean rumbleActive = false;            // true while the pulse is in progress

    // Command/utility used for PID tuning in this project (flowerTest)
    public GeneticPP_PIDTuning PID_TUNING;

    // Operator input device(s)
    // Replace with CommandPS4Controller or CommandXboxController if you change controllers
    //private final CommandXboxController driverController;
    private final CommandXboxController operatorController;
    public final CommandJoystick leftStick;
    public final Joystick leftStick_HID;
    public final CommandJoystick rightStick;
    public final Joystick rightStick_HID;

    // Drive default command instance
    private static DriveCommand _driveCommand;
    // private final CommandXboxController operatorController = new
    // CommandXboxController(OperatorConstants.OpController);
// Robot pose supplier
    Supplier<Pose2d> robotPoseSupplier = () -> _drive.getPose();

    // Robot velocity supplier
    Supplier<Transform2d> robotVelocitySupplier = () -> _drive.getSpeedsWorld(true);

    private shooterAimingSubsystem _aiming_subsystem;

    // Setup Sendable chooser for picking autonomous program in SmartDashboard
    private SendableChooser<Command> autoChooser = new SendableChooser<>();

    /**
     * The container for the robot. Contains subsystems, OI devices, and commands.
     */
    public RobotContainer(int gyroType) {
       /****************************************************************
        * Initialize Gyro based on input parameter
        *****************************************************************/
        if (gyroType == Constants.NAVXGYROENUM) {
            _gyro = NavXGyro.getInstance();
        } else if (gyroType == Constants.PIGEONGYROENUM) {
            _gyro = PigeonGyro.getInstance();
        } else {
            _gyro = PigeonGyro.getInstance();
        }
        
        /****************************************************************
         * Initialize Drive subsystem
         *****************************************************************/
        _drive = Drive.getInstance(_gyro);
        /****************************************************************
         * Initialize Motor Subsystems
         *****************************************************************/
        _constants = new Constants(); // Register Constants as a subsystem so periodic() updates Shuffleboard values
        _intake = new IntakeMotor();
        _flipper = new Flipper();
        
        _shooterMotors = new shooterMotors();
        //_flywheelSysId = new FlywheelSysId(_shooterMotors.getMainFlywheelMotor());

        Supplier<Double> shooterMuzzleV0Supplier = () -> _shooterMotors.getMuzzleVelocity(); // Get the current flywheel velocity with expected loss factor
        _aiming_subsystem = shooterAimingSubsystem.getInstance(robotPoseSupplier, robotVelocitySupplier,shooterMuzzleV0Supplier);

        _shooterMotors.setTargetDistanceSupplier(() -> _aiming_subsystem.distanceToTarget()); // Provide distance to target for flywheel velocity calculations

        // Radial velocity supplier: dot(robotFieldVelocity, unit vector FROM robot TO target)
        // Positive = robot moving away from target → ball needs more speed
        // Negative = robot closing on target → ball needs less speed
        _shooterMotors.setRadialVelocitySupplier(() -> {
            Translation2d robotPos   = _drive.getPose().getTranslation();
            Translation2d targetPos  = _aiming_subsystem.getTargetTranslation2d();
            Translation2d toTarget   = targetPos.minus(robotPos);
            double dist = toTarget.getNorm();
            if (dist < 0.01) return 0.0; // avoid divide-by-zero when on top of target
            // Unit vector from robot toward target
            double ux = toTarget.getX() / dist;
            double uy = toTarget.getY() / dist;
            // Field-relative robot velocity
            Transform2d vel = robotVelocitySupplier.get();
            // Dot product gives radial component; negate so positive = moving AWAY
            return -(vel.getX() * ux + vel.getY() * uy);
        });

        Supplier<Double> ShooterSolverYawSupplier = () -> _aiming_subsystem.getRobotRequiredYawRad();
        Supplier<Boolean> ShooterSolverSolutionFoundSupplier = () -> _aiming_subsystem.isAimingAllowed();
        _drive.setup_shooter_solver_link(ShooterSolverYawSupplier, ShooterSolverSolutionFoundSupplier);
         /****************************************************************
         * Initialize Camera Subsystems
         *****************************************************************/
        _cameras.add(new Camera(Constants.CameraConstants.CAMERA1.getName(),
                Constants.CameraConstants.CAMERA1.getRobotToCamera(),
                _drive::addVisionMeasurement,_drive::getPose));
        _cameras.add(new Camera(Constants.CameraConstants.CAMERA2.getName(),
                Constants.CameraConstants.CAMERA2.getRobotToCamera(),
                _drive::addVisionMeasurement,_drive::getPose));
        
        
        /****************************************************************
         * Initialize CAN Health Monitor
         * Register every CAN motor with a human-readable description
         * so faults show the FUNCTION, not just a CAN ID number.
         *****************************************************************/
        // _canHealthMonitor = new CANHealthMonitor();

        // ── Swerve Drive (8 motors: 4 drive + 4 steer) ──────────
        SwerveModule fl = _drive.getSwerveFL();
        SwerveModule fr = _drive.getSwerveFR();
        SwerveModule bl = _drive.getSwerveBL();
        SwerveModule br = _drive.getSwerveBR();

        // _canHealthMonitor.register(fl.getDriveMotor(),  "Swerve FL", "Front-Left Drive (CAN "  + Constants.DriveConstants.FrontLeftDrive  + ")");
        // _canHealthMonitor.register(fl.getSteerMotor(),  "Swerve FL", "Front-Left Steer (CAN "  + Constants.DriveConstants.FrontLeftSteer  + ")");
        // _canHealthMonitor.register(fr.getDriveMotor(),  "Swerve FR", "Front-Right Drive (CAN " + Constants.DriveConstants.FrontRightDrive + ")");
        // _canHealthMonitor.register(fr.getSteerMotor(),  "Swerve FR", "Front-Right Steer (CAN " + Constants.DriveConstants.FrontRightSteer + ")");
        // _canHealthMonitor.register(bl.getDriveMotor(),  "Swerve BL", "Back-Left Drive (CAN "   + Constants.DriveConstants.BackLeftDrive   + ")");
        // _canHealthMonitor.register(bl.getSteerMotor(),  "Swerve BL", "Back-Left Steer (CAN "   + Constants.DriveConstants.BackLeftSteer   + ")");
        // _canHealthMonitor.register(br.getDriveMotor(),  "Swerve BR", "Back-Right Drive (CAN "  + Constants.DriveConstants.BackRightDrive  + ")");
        // _canHealthMonitor.register(br.getSteerMotor(),  "Swerve BR", "Back-Right Steer (CAN "  + Constants.DriveConstants.BackRightSteer  + ")");

        // // ── Shooter Flywheel (4 motors) ──────────────────────────
        // _canHealthMonitor.register(_shooterMotors.getMainFlywheelMotor(), "Shooter", "Flywheel Lead (CAN "       + Constants.SHOOTER_FLYWHEEL_CAN_ID1 + ")");
        // _canHealthMonitor.register(_shooterMotors.getFlywheelMotor2(),    "Shooter", "Flywheel Follower 2 (CAN " + Constants.SHOOTER_FLYWHEEL_CAN_ID2 + ")");
        // _canHealthMonitor.register(_shooterMotors.getFlywheelMotor3(),    "Shooter", "Flywheel Follower 3 (CAN " + Constants.SHOOTER_FLYWHEEL_CAN_ID3 + ")");
        // _canHealthMonitor.register(_shooterMotors.getFlywheelMotor4(),    "Shooter", "Flywheel Follower 4 (CAN " + Constants.SHOOTER_FLYWHEEL_CAN_ID4 + ")");

        // // ── Shooter Feeder / Belt / Roller ───────────────────────
        // _canHealthMonitor.register(_shooterMotors.getFeederMotor(),  "Shooter", "Feeder Motor (CAN "  + Constants.SHOOTER_FEEDER_CAN_ID1   + ")");
        // _canHealthMonitor.register(_shooterMotors.getFeederBelt(),   "Shooter", "Feeder Belt (CAN "   + Constants.SHOOTER_FEEDER_BELT_ID    + ")");
        // _canHealthMonitor.register(_shooterMotors.getFeederRoller(), "Shooter", "Feeder Roller (CAN " + Constants.SHOOTER_FEEDER_ROLLER_ID  + ")");

        // // ── Intake (3 motors) ────────────────────────────────────
        // _canHealthMonitor.register(_intake.getIntakeLeadMotor(),     "Intake", "Roller Lead (CAN "     + Constants.IntakeCANID         + ")");
        // _canHealthMonitor.register(_intake.getIntakeFollowerMotor(), "Intake", "Roller Follower (CAN " + Constants.IntakeFollowerCANID + ")");
        // _canHealthMonitor.register(_intake.getIntakePickupMotor(),   "Intake", "Pickup Arm (CAN "      + Constants.IntakePickupCANID   + ")");

        // // -- Gyro (CTRE Pigeon2) ----------------------------------------
        // _canHealthMonitor.register(PigeonGyro.getPigeon(), "Gyro", "Pigeon2 IMU (CAN " + Constants.DriveConstants.PigeonCANId + ")");

         /****************************************************************
         * Initialize Field Visualization
         *****************************************************************/
        field = new Field2d();
        
        // Configure PathPlanner logging callbacks for pose and path visualization
        // Logs current robot pose to the field display
        // PathPlannerLogging.setLogCurrentPoseCallback((pose) -> {
        //     field.setRobotPose(_drive.getPose());
        // });

        // // Logs target pose for path planning to the field display
        // PathPlannerLogging.setLogTargetPoseCallback((pose) -> {
        //     field.getObject("target pose").setPose(pose);
        // });

        // // Logs active path trajectory to the field display
        // PathPlannerLogging.setLogActivePathCallback((poses) -> {
        //     field.getObject("path").setPoses(poses);
        // });
        
        //  /****************************************************************
        //  * Initialize PID tuning utility for drive system
        //  *****************************************************************/
        PID_TUNING = new GeneticPP_PIDTuning(_drive);
        // PID_TUNING.setRunning(true);

        _drive.addPIDTUNING(PID_TUNING);
        
        /****************************************************************
         * Initialize driver controller for manual input
         *****************************************************************/
        //driverController = new CommandJoystick(OperatorConstants.DriveController);
        leftStick = new CommandJoystick(OperatorConstants.LeftStick);
        leftStick_HID = leftStick.getHID();
        rightStick = new CommandJoystick(OperatorConstants.RightStick);
        rightStick_HID = rightStick.getHID();
        operatorController = new CommandXboxController(OperatorConstants.OpController);

        /****************************************************************
         * Register named commands for PathPlanner auto routines
         *****************************************************************/
        configureNamedCommands();

        /****************************************************************
         * Load and configure autonomous options from chooser
         *****************************************************************/
        autonomousOptions();

        /****************************************************************
         * Configure input device bindings
         * Toggle SYSID_MODE to switch between normal driving and SysId
         *****************************************************************/
        final boolean SYSID_MODE = Constants.SYSID_MODE; // Set to true when characterizing flywheel
        
        if (SYSID_MODE) {
            configureSysIdBindings();
        } else {
            configureBindings();
        }
        
        /****************************************************************
         * Configure default drive command and bindings for driver control
         *****************************************************************/
        //_driveCommand = new DriveCommand(_drive, driverController);
        _driveCommand = new DriveCommand(_drive, leftStick, rightStick);
        CommandScheduler.getInstance()
                .setDefaultCommand(_drive, _driveCommand);
        _drive.angleCommandNotSet = true;  
        
        _aiming_subsystem.change_to_close_hopper();// Set initial aiming target to hopper for teleop. Auto routines will change this as needed.
        _shooterMotors.setPitchSupplier(() -> _aiming_subsystem.getShooterRequiredPitchRad());
        
    }

    /****************************************************************
     * Configure input device bindings
    *****************************************************************/
    private void configureBindings() {
        // Zero Gyro on Drive B press
        //this._leftBumper = new JoystickButton(this.leftStick.getHID(), 4);
        //this.driverController.b().onTrue(new InstantCommand(() -> _drive.resetPoseRotation())); // changed this to reset pose rotation, so that field centric can tie to pose info
        this.leftStick.button(7).onTrue(new InstantCommand(() -> _drive.resetPoseRotation()));
        //this.driverController.start().onTrue(new InstantCommand(() -> toggleCameraPoseUpdate())); // added this to give   driver a means of disabling camera updates IE bad camera
        this.leftStick.button(8).onTrue(new InstantCommand(() -> toggleCameraPoseUpdate()));

        // this.driverController.a().onTrue(new InstantCommand(()-> _intake.setIntakeSpeed()));
        // this.driverController.a().onFalse(new InstantCommand(()-> _intake.stopIntake()));

        // Line-Align: hold X to lock the robot to the nearest waypoint line
        //this.driverController.x().whileTrue(new LineAlignCommand(_drive, driverController));
        this.rightStick.button(8).whileTrue(new LineAlignCommand(_drive, leftStick, rightStick));

        // this.driverController.rightTrigger().whileTrue(new StartEndCommand( // startEndCommands protects against sticky functions over disable cycles.
        //     () -> {
        //         if(!cameras_paused || RobotBase.isSimulation()) { // Allow aiming even if cameras are paused in simulation for testing purposes
        //             _aiming_subsystem.AllowAiming(true);
        //         }
        //     },
        //     () -> _aiming_subsystem.AllowAiming(false)
        // ));
            
        this.rightStick.button(1).whileTrue(new StartEndCommand( // startEndCommands protects against sticky functions over disable cycles.
            () -> {
                if(!cameras_paused || RobotBase.isSimulation()) { // Allow aiming even if cameras are paused in simulation for testing purposes
                    _aiming_subsystem.AllowAiming(true);
                }
            },
            () -> _aiming_subsystem.AllowAiming(false)
        ));




        this.operatorController.leftTrigger().whileTrue(new RunCommand(
            () -> _shooterMotors.setFlywheelSpeed()  // runs every cycle (~20ms) to continuously update speed
        ).finallyDo(() -> _shooterMotors.stopFlywheel()));


        //Button for lobbing across field.
       this.operatorController.rightBumper().whileTrue(
    new RunCommand(
        () -> _shooterMotors.setFlywheelSpeedLobbing()
    ).finallyDo(() -> {
        _shooterMotors.setDefaultFlywheelSpeedValue();
        _shooterMotors.stopFlywheel();
    })
);

        this.operatorController.a().whileTrue(new RunCommand(
            () -> _intake.flutterIntake()  // runs every cycle (~20ms) to continuously update speed
        ).finallyDo(() -> _intake.stopRaiseMotor()));



        this.operatorController.rightTrigger().and(this.operatorController.x().negate()).whileTrue(new StartEndCommand(
            () ->{ _shooterMotors.setFeederSpeed(); //_intake.setIntakeSpeed();
                },
            () -> {_shooterMotors.stopFeeder(); //_intake.stopIntake();
                }
        ));

        this.operatorController.leftBumper().and(this.operatorController.x().negate()).whileTrue(new StartEndCommand(
            () -> _intake.setIntakeSpeed(),
            () -> _intake.stopIntake()
        ));
        this.operatorController.rightTrigger().and(this.operatorController.x()).whileTrue(new StartEndCommand(
            () ->{ _shooterMotors.setFeederSpeed_reverse(); _intake.setIntakeSpeed_reverse();},
            () -> {_shooterMotors.stopFeeder(); _intake.stopIntake();}
        ));

        this.operatorController.leftBumper().and(this.operatorController.x()).whileTrue(new StartEndCommand(
            () -> _intake.setIntakeSpeed_reverse(),
            () -> _intake.stopIntake()
        ));



        this.operatorController.axisGreaterThan(0, 0.5).whileTrue(new RunCommand(
                    () -> _intake.lowerIntake()  // runs every cycle (~20ms) to continuously update speed
                ).finallyDo(() -> _intake.stopRaiseMotor()));
        this.operatorController.axisLessThan(0, -0.5).whileTrue(new RunCommand(
                    () -> _intake.liftIntake()  // runs every cycle (~20ms) to continuously update speed
                ).finallyDo(() -> _intake.stopRaiseMotor()));



        //Flipper Motor Controls
        this.operatorController.axisGreaterThan(4, 0.5).whileTrue(new RunCommand(
                    () -> _flipper.lowerFlipper()  // runs every cycle (~20ms) to continuously update speed
                ).finallyDo(() -> _flipper.stopFlipperMotor()));
        this.operatorController.axisLessThan(4, -0.5).whileTrue(new RunCommand(
                    () -> _flipper.liftFlipper()  // runs every cycle (~20ms) to continuously update speed
                ).finallyDo(() -> _flipper.stopFlipperMotor()));


        this.operatorController.povLeft().whileTrue(new RunCommand(
                () -> _shooterMotors.raiseHood()  // runs every cycle (~20ms) to continuously update speed
            ));
        this.operatorController.povRight().whileTrue(new RunCommand(
                () -> _shooterMotors.lowerHood()  // runs every cycle (~20ms) to continuously update speed
            ));

        // Right stick → aiming target pose offset (X = left stick axis 4, Y = left stick axis 5)
        this.operatorController.axisGreaterThan(4, 0.1).or(this.operatorController.axisLessThan(4, -0.1))
            .or(this.operatorController.axisGreaterThan(5, 0.1)).or(this.operatorController.axisLessThan(5, -0.1))
            .whileTrue(new RunCommand(
                () -> _aiming_subsystem.setTargetPoseOffset(
                    -operatorController.getRightY(),  // forward/back on stick → X offset
                    -operatorController.getRightX()   // left/right on stick → Y offset
                )
            ).finallyDo(() -> _aiming_subsystem.setTargetPoseOffset(0, 0)));
        this.operatorController.povUp().onTrue(new InstantCommand(() -> _aiming_subsystem.incrementBackupPoseIndex(false)));
        this.operatorController.povDown().onTrue(new InstantCommand(() -> _aiming_subsystem.incrementBackupPoseIndex(true)));
    }
    /****************************************************************
     * Configure SysId input device bindings.
     * 
     * Call this INSTEAD of configureBindings() when you want to run
     * mechanism characterization. Two mechanisms are available:
     * 
     * FLYWHEEL (D-pad only — requires uncommenting _flywheelSysId):
     *   D-pad Up    → Quasistatic Forward (slow ramp up)
     *   D-pad Down  → Quasistatic Reverse (slow ramp down) 
     *   D-pad Right → Dynamic Forward     (voltage step up)
     *   D-pad Left  → Dynamic Reverse     (voltage step down)
     * 
     * INTAKE ARM (Left Bumper + D-pad):
     *   LB + D-pad Up    → Quasistatic Forward (arm rises slowly)
     *   LB + D-pad Down  → Quasistatic Reverse (arm lowers slowly)
     *   LB + D-pad Right → Dynamic Forward     (voltage step, arm rises)
     *   LB + D-pad Left  → Dynamic Reverse     (voltage step, arm lowers)
     *   *** Arm auto-stops if it hits a position limit ***
     * 
     * PROCEDURE:
     *   1. Deploy code with SYSID_MODE = true
     *   2. Enable teleop
     *   3. Press one button combo, let it run until it stops or ~5-8 seconds
     *   4. Disable robot between each test
     *   5. Repeat for all 4 directions of the mechanism you're testing
     *   6. Pull /home/lvuser/logs/*.wpilog from roboRIO
     *   7. Open in SysId tool → select mechanism name
     *      - "flywheel" for flywheel
     *      - "intake-pickup-arm" for arm (select "Arm" mechanism type)
     *****************************************************************/
    @SuppressWarnings("unused")
    private void configureSysIdBindings(){
        boolean isCompetition = DriverStation.isFMSAttached();
        if (isCompetition) {
            // Never allow SysId during competition
            return;
        }
        System.out.println("SYSID SYSID SYSID SYSID SYSID SYSID SYSID SYSID SYSID SYSID SYSID SYSID SYSID SYSID SYSID SYSID SYSID SYSID SYSID SYSID SYSID ");

        /****************************************************************
         * Flywheel SysId — D-pad only (uncomment _flywheelSysId in constructor)
         *****************************************************************/
        // this.driverController.povUp()
        //     .whileTrue(_flywheelSysId.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
        // this.driverController.povDown()
        //     .whileTrue(_flywheelSysId.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
        // this.driverController.povRight()
        //     .whileTrue(_flywheelSysId.sysIdDynamic(SysIdRoutine.Direction.kForward));
        // this.driverController.povLeft()
        //     .whileTrue(_flywheelSysId.sysIdDynamic(SysIdRoutine.Direction.kReverse));

        /****************************************************************
         * Intake Pickup Arm SysId — Left Bumper + D-pad
         * The arm auto-stops if it reaches a position limit.
         * Start with the arm near mid-travel for best data coverage.
         *****************************************************************/
    }
    /****************************************************************
     * Configure Named Commands
    *****************************************************************/
    public void configureNamedCommands() {
        /****************************************************************
         * Shooter Commands
        *****************************************************************/
        
        NamedCommands.registerCommand("lowerIntake", new LowerIntakeCommand(_intake));
        NamedCommands.registerCommand("liftIntake", new LiftIntakeCommand(_intake));

        NamedCommands.registerCommand("RunIntake", new RunIntakeCommand(_intake));

        NamedCommands.registerCommand("AutoAim", new AutoAimCommand(_aiming_subsystem, _drive));

        NamedCommands.registerCommand("Shoot", new ShootCommand(_shooterMotors, _intake));

        NamedCommands.registerCommand("SpinUp", new SpinUpCommand(_shooterMotors));

        
    }

    /****************************************************************
     * getAutonomousCommand from chooser
    *****************************************************************/
    public Command getAutonomousCommand() {
        // An example command will be run in autonomous
        
        return autoChooser.getSelected();
    }

    /****************************************************************
     * Use this to set Autonomous options for selection in Smart Dashboard
    *****************************************************************/
    private void autonomousOptions() {
        // Example adding Autonomous option to chooser
        autoChooser = AutoBuilder.buildAutoChooser(); // Default auto will be `Commands.none()`
        autoChooser.addOption("PID TUNING", PID_TUNING);
        compTab.add("Auto Mode", autoChooser);

    }
    /****************************************************************
     *  toggle camera pose updater
    *****************************************************************/
    @SuppressWarnings("unused")
    private void toggleCameraPoseUpdate() {
        this.cameras_paused = !this.cameras_paused;
        setCameraPoseUpdate(this.cameras_paused);
    }
    @SuppressWarnings("unused")
    private void setCameraPoseUpdate(boolean paused) {
        if (RobotBase.isSimulation()) {
            return;
        }
        this.cameras_paused = paused;
        // System.out.printf("Cameras paused = %b", this.cameras_paused);
        for (var camera : _cameras) {
            camera.pause_periodic(this.cameras_paused);
        }
        _aiming_subsystem.setCameraUpdatesPaused(this.cameras_paused);
        _shooterMotors.setCameraUpdatesPaused(this.cameras_paused);
        if(_aiming_subsystem.isAimingAllowed()){
            _aiming_subsystem.AllowAiming(false);
        }
    }

    /****************************************************************
     * Camera Health Check — call from Robot.robotPeriodic()
     *
     * Monitors all cameras for staleness.  If EVERY camera has gone
     * longer than CAMERA_STALE_TIMEOUT_SECONDS without seeing an
     * AprilTag target, we:
     *   1. Auto-pause camera pose updates (same as driver toggle)
     *   2. Vibrate both controllers so drivers know vision is down
     *
     * Once any camera starts producing targets again the fault
     * clears, rumble stops, and camera updates resume automatically.
     *****************************************************************/
    public void checkCameraHealth() {
        // Nothing to monitor if no cameras are configured
        if (_cameras.isEmpty()) {
            cameraStatusText.setString("No cameras configured");
            cameraAllOkEntry.setBoolean(true);
            return;
        }

        double now = Timer.getFPGATimestamp();
        boolean allStale = true;
        int staleCount = 0;
        StringBuilder sb = new StringBuilder();

        for (var camera : _cameras) {
            double lastSeen = camera.getLastFrameTimestamp();
            double age = (lastSeen > 0) ? (now - lastSeen) : Double.MAX_VALUE;
            boolean stale = age >= CAMERA_STALE_TIMEOUT_SECONDS;

            if (!stale) {
                allStale = false;
                sb.append("OK     ")
                  .append(camera.name)
                  .append(String.format("  (%.1fs ago)%n", age));
            } else {
                staleCount++;
                if (lastSeen > 0) {
                    sb.append("STALE  ")
                      .append(camera.name)
                      .append(String.format("  (%.1fs ago)%n", age));
                } else {
                    sb.append("STALE  ")
                      .append(camera.name)
                      .append("  (never seen)\n");
                }
                // camera.reset_camera()
            }
        }

        // -- Update dashboard widgets --
        if (staleCount == 0) {
            sb.insert(0, "All cameras OK (" + _cameras.size() + " monitored)\n");
        } else {
            sb.insert(0, staleCount + " of " + _cameras.size() + " camera(s) STALE:\n");
        }
        cameraStatusText.setString(sb.toString());
        cameraAllOkEntry.setBoolean(staleCount == 0);

        if (allStale && !cameraHealthFaulted) {
            // --- Entering fault state ---
            cameraHealthFaulted = true;
            setCameraPoseUpdate(true);  // pause camera updates
            triggerRumblePulse();
            System.out.println("[CameraHealth] ALL cameras stale — pausing vision & rumbling controllers");
        } else if (!allStale && cameraHealthFaulted) {
            // --- Clearing fault state ---
            cameraHealthFaulted = false;
            setCameraPoseUpdate(false); // resume camera updates
            System.out.println("[CameraHealth] Camera(s) recovered — resuming vision updates");
        }

        // Rumble is set centrally in updateControllerRumble() so that
        // camera and CAN faults can both contribute without overwriting
        // each other.
    }

    /****************************************************************
     * CAN Health Check — call from Robot.robotPeriodic()
     *
     * Polls the CANHealthMonitor for any faulted devices.
     *   • If ANY CAN device is faulted → rumble both controllers
     *   • If the "Shooter" group is unhealthy → disable the aiming
     *     solver so we never try to shoot with dead motors.
     *   • Both conditions auto-clear when the bus recovers.
     *****************************************************************/
    // public void checkCANHealth() {
    //     if (_canHealthMonitor == null) return;

    //     boolean anyFault     = _canHealthMonitor.hasAnyFault();
    //     boolean shooterDead  = !_canHealthMonitor.isGroupHealthy("Shooter");

    //     // --- Aiming lockout when shooter CAN is lost ---
    //     // if (shooterDead && !shooterAimingLockedOut) {
    //     //     shooterAimingLockedOut = true;
    //     //     _aiming_subsystem.AllowAiming(false);
    //     //     System.out.println("[CANHealth] Shooter CAN fault — aiming DISABLED");
    //     // } else if (!shooterDead && shooterAimingLockedOut) {
    //     //     shooterAimingLockedOut = false;
    //     //     // Don't auto-re-enable aiming; let the operator decide
    //     //     System.out.println("[CANHealth] Shooter CAN recovered — aiming lockout cleared (operator must re-enable)");
    //     // }

    //     // Trigger rumble pulse on new fault edge
    //     if (anyFault && !canHealthFaulted) {
    //         triggerRumblePulse();
    //     }
    //     canHealthFaulted = anyFault;
    // }

    /****************************************************************
     * Central Controller Rumble — call from Robot.robotPeriodic()
     *
     * Rumble fires as a short pulse (RUMBLE_DURATION_SECONDS) when a
     * fault is first detected, then stops automatically.  This avoids
     * continuous vibration while still alerting the drivers.
     *****************************************************************/
    public void updateControllerRumble() {
        if (rumbleActive) {
            double elapsed = Timer.getFPGATimestamp() - rumbleStartTimestamp;
            if (elapsed >= RUMBLE_DURATION_SECONDS) {
                // Pulse finished — turn off
                rumbleActive = false;
                //driverController.getHID().setRumble(RumbleType.kBothRumble, 0.0);
                operatorController.getHID().setRumble(RumbleType.kBothRumble, 0.0);
            }
            // else: rumble is already on, let it continue until the duration expires
        }
    }

    /**
     * Start a rumble pulse on both controllers.  If a pulse is already
     * in progress it restarts the timer so the new fault is still felt.
     */
    private void triggerRumblePulse() {
        double intensity = 0.7;
        rumbleStartTimestamp = Timer.getFPGATimestamp();
        rumbleActive = true;
        //driverController.getHID().setRumble(RumbleType.kBothRumble, intensity);
        operatorController.getHID().setRumble(RumbleType.kBothRumble, intensity);
        
    }

    /****************************************************************
     * Manual Pose Override — call from Robot.robotPeriodic()
     * 
     * When the dashboard "Apply" toggle is flipped to true, reads
     * X, Y, Heading from the Tuning tab and injects the pose into
     * the pose estimator via addVisionMeasurement with zero std devs
     * (effectively snapping the estimate to the entered values).
     * Automatically resets the toggle after applying.
     *****************************************************************/
    public void checkPoseOverride() {
        if (poseOverrideApply.getBoolean(false)) {
            double x       = poseOverrideX.getDouble(0.0);
            double y       = poseOverrideY.getDouble(0.0);
            double heading  = poseOverrideHeading.getDouble(0.0);

            Pose2d overridePose = new Pose2d(x, y, Rotation2d.fromDegrees(heading));

            // Zero std devs → estimator treats this as perfect truth
            _drive.addVisionMeasurement(
                overridePose,
                Timer.getFPGATimestamp(),
                VecBuilder.fill(0.0, 0.0, 0.0)
            );

            System.out.printf("Pose Override Applied: X=%.2f  Y=%.2f  Heading=%.1f°%n", x, y, heading);

            // Reset toggle so it doesn't keep firing
            poseOverrideApply.setBoolean(false);
        }
    }

}
