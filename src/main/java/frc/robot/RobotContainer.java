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
import frc.robot.subsystems.Intake_Index_Shoot.IntakePickupSysId;
import frc.robot.subsystems.Intake_Index_Shoot.shooterAimingSubsystem;
import frc.robot.subsystems.Intake_Index_Shoot.shooterMotors;
import frc.robot.subsystems.Locomotion.Drive;
import frc.robot.commands.DriveCommand;
import frc.robot.commands.GeneticPP_PIDTuning;

import java.util.List;
import java.util.function.Supplier;
import java.util.ArrayList;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.util.PathPlannerLogging;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

// import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;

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
    // Field used for visualizing robot pose / path planner data on Shuffleboard
    private ShuffleboardTab tab = Shuffleboard.getTab("Main");
    private final Field2d field;
    private IntakeMotor _intake;
    private shooterMotors _shooterMotors;
    private FlywheelSysId _flywheelSysId;
    private IntakePickupSysId _intakePickupSysId;

    // Subsystem singletons (exposed as statics for convenience in this project)
    public static Gyro _gyro; // the chosen gyro implementation
    public static Drive _drive; // drivetrain subsystem

    // Camera helpers - the list length/config is driven by Constants
    public static List<Camera> _cameras = new ArrayList<>();
    private boolean cameras_paused = false;

    // Command/utility used for PID tuning in this project (flowerTest)
    public GeneticPP_PIDTuning PID_TUNING;

    // Operator input device(s)
    // Replace with CommandPS4Controller or CommandXboxController if you change controllers
    private final CommandXboxController driverController;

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
        _intake = new IntakeMotor();
        
        _shooterMotors = new shooterMotors();
        _flywheelSysId = new FlywheelSysId(_shooterMotors.getMainFlywheelMotor());
        _intakePickupSysId = new IntakePickupSysId(
            _intake.getIntakePickupMotor(),
            _intake.getIntakePickupEncoder(),
            Constants.INTAKE_ARM_MIN_DEG,
            Constants.INTAKE_ARM_MAX_DEG,
            3.0  // Max voltage for arm SysId — arm will never exceed ±3V
        );

        Supplier<Double> shooterMuzzleV0Supplier = () -> _shooterMotors.getMuzzleVelocity(); // Get the current flywheel velocity with expected loss factor
        _aiming_subsystem = shooterAimingSubsystem.getInstance(robotPoseSupplier, robotVelocitySupplier,shooterMuzzleV0Supplier);

        _shooterMotors.setTargetDistanceSupplier(() -> _aiming_subsystem.distanceToTarget()); // Provide distance to target for flywheel velocity calculations

        Supplier<Double> ShooterSolverYawSupplier = () -> _aiming_subsystem.getRobotRequiredYawRad();
        Supplier<Boolean> ShooterSolverSolutionFoundSupplier = () -> _aiming_subsystem.isAimingAllowed();
        _drive.setup_shooter_solver_link(ShooterSolverYawSupplier, ShooterSolverSolutionFoundSupplier);
         /****************************************************************
         * Initialize Camera Subsystems
         *****************************************************************/
        // _cameras.add(new Camera(Constants.CameraConstants.CAMERA1.getName(),
        //         Constants.CameraConstants.CAMERA1.getRobotToCamera(),
        //         _drive::addVisionMeasurement,_drive::getPose));
        // _cameras.add(new Camera(Constants.CameraConstants.CAMERA2.getName(),
        //         Constants.CameraConstants.CAMERA2.getRobotToCamera(),
        //         _drive::addVisionMeasurement,_drive::getPose));
        
        
         /****************************************************************
         * Initialize Field Visualization
         *****************************************************************/
        field = new Field2d();
        SmartDashboard.putData("Field", field);
        
        // Configure PathPlanner logging callbacks for pose and path visualization
        // Logs current robot pose to the field display
        PathPlannerLogging.setLogCurrentPoseCallback((pose) -> {
            field.setRobotPose(_drive.getPose());
        });

        // Logs target pose for path planning to the field display
        PathPlannerLogging.setLogTargetPoseCallback((pose) -> {
            field.getObject("target pose").setPose(pose);
        });

        // Logs active path trajectory to the field display
        PathPlannerLogging.setLogActivePathCallback((poses) -> {
            field.getObject("path").setPoses(poses);
        });
        
         /****************************************************************
         * Initialize PID tuning utility for drive system
         *****************************************************************/
        PID_TUNING = new GeneticPP_PIDTuning(_drive);
        PID_TUNING.setRunning(true);

        _drive.addPIDTUNING(PID_TUNING);
        
        /****************************************************************
         * Initialize driver controller for manual input
         *****************************************************************/
        driverController = new CommandXboxController(OperatorConstants.DriveController);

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
        _driveCommand = new DriveCommand(_drive, driverController);
        CommandScheduler.getInstance()
                .setDefaultCommand(_drive, _driveCommand);
        _drive.angleCommandNotSet = true;  
        
        

        
    }

    /****************************************************************
     * Configure input device bindings
    *****************************************************************/
    private void configureBindings() {
        // Zero Gyro on Drive B press
        
        this.driverController.b().onTrue(new InstantCommand(() -> _drive.resetPoseRotation())); // changed this to reset pose rotation, so that field centric can tie to pose info
        this.driverController.start().onTrue(new InstantCommand(() -> toggleCameraPoseUpdate())); // added this to give   driver a means of disabling camera updates IE bad camera
        
        // this.driverController.a().onTrue(new InstantCommand(()-> _intake.setIntakeSpeed()));
        // this.driverController.a().onFalse(new InstantCommand(()-> _intake.stopIntake()));

        this.driverController.rightTrigger().onTrue(new InstantCommand(() -> {
                                                                            // _shooterMotors.setFeederSpeed();
                                                                                _aiming_subsystem.AllowAiming(true);

        }));
        this.driverController.rightTrigger().onFalse(new InstantCommand(() -> {
                                                                            // _shooterMotors.stopFeeder();
                                                                                _aiming_subsystem.AllowAiming(false);

        }));

        this.driverController.x().onTrue(new InstantCommand(() -> _shooterMotors.setFlywheelSpeed()));
        this.driverController.x().onFalse(new InstantCommand(() -> _shooterMotors.stopFlywheel()));

        this.driverController.y().onTrue(new InstantCommand(() -> _shooterMotors.setFeederSpeed()));
        this.driverController.y().onFalse(new InstantCommand(() -> _shooterMotors.stopFeeder()));
        this.driverController.leftBumper().onTrue(new InstantCommand(() -> _intake.setIntakeSpeed()));
        this.driverController.leftBumper().onFalse(new InstantCommand(() -> _intake.stopIntake()));

        this.driverController.povDown().onTrue(new InstantCommand(() -> _intake.lowerIntake()));
        this.driverController.povUp().onTrue(new InstantCommand(() -> _intake.liftIntake()));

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
        this.driverController.leftBumper().and(this.driverController.povUp())
            .whileTrue(_intakePickupSysId.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
        this.driverController.leftBumper().and(this.driverController.povDown())
            .whileTrue(_intakePickupSysId.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
        this.driverController.leftBumper().and(this.driverController.povRight())
            .whileTrue(_intakePickupSysId.sysIdDynamic(SysIdRoutine.Direction.kForward));
        this.driverController.leftBumper().and(this.driverController.povLeft())
            .whileTrue(_intakePickupSysId.sysIdDynamic(SysIdRoutine.Direction.kReverse));
    }
    /****************************************************************
     * Configure Named Commands
    *****************************************************************/
    public void configureNamedCommands() {
        /****************************************************************
         * Shooter Commands
        *****************************************************************/
        NamedCommands.registerCommand("ShootAtTarget", new InstantCommand(() -> this._aiming_subsystem.AllowAiming(true)));
        NamedCommands.registerCommand("StopShoot",     new InstantCommand(() -> this._aiming_subsystem.AllowAiming(false)));
        
        NamedCommands.registerCommand("ChangeTargetHopper", new InstantCommand(() -> this._aiming_subsystem.change_target(Constants.HopperPose)));
        
        NamedCommands.registerCommand("ChangeTargetNearFieldLeft", new InstantCommand(() ->  this._aiming_subsystem.change_target(Constants.nearfieldLeftPose)));
        NamedCommands.registerCommand("ChangeTargetNearFieldRight", new InstantCommand(() -> this._aiming_subsystem.change_target(Constants.nearfieldRightPose)));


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
        SmartDashboard.putData("Auto Mode", autoChooser);

    }
    /****************************************************************
     *  toggle camera pose updater
    *****************************************************************/
    @SuppressWarnings("unused")
    private void toggleCameraPoseUpdate() {
        this.cameras_paused = !this.cameras_paused;
        // System.out.printf("Cameras paused = %b", this.cameras_paused);
        for (var camera : _cameras) {
            camera.pause_periodic(this.cameras_paused);
        }
        _aiming_subsystem.setCameraUpdatesPaused(this.cameras_paused);
    }


}
