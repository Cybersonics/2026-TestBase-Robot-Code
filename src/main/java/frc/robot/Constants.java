package frc.robot;


import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

import java.io.IOException;
import java.io.UncheckedIOException;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardLayout;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInLayouts;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.apriltag.AprilTag;

// import edu.wpi.first.units.measure.LinearVelocity;
// import frc.robot.Constants.DriveConstants.FrameConstants;
//import frc.robot.utility.AprilTag;

// import static edu.wpi.first.units.Units.*;


public class Constants extends SubsystemBase{
    private static ShuffleboardTab tab = Shuffleboard.getTab("Tuning");

    /****************************************************************
     * Global Mode Flags
     *****************************************************************/
    public static final boolean SYSID_MODE = false; // Set to true when characterizing flywheel or intake arm

    /****************************************************************
     * Gyro Type Enums
     *****************************************************************/
    public static final int NAVXGYROENUM = 0;
    public static final int PIGEONGYROENUM = 1;

    /****************************************************************
     * PathPlanner
     *****************************************************************/
    public static final double PP103DistErrorLim = 2;

    /****************************************************************
     * Operator / Controller Ports
     *****************************************************************/
    public static class OperatorConstants {
        //public static final int DriveController = 0;
        //public static final int OpController = 1;
        public static final int LeftStick = 0;
        public static final int RightStick = 1;
        public static final int OpController = 2;
        //public static final int xboxDriveController = 1;
    }

    /****************************************************************
     * Shooter / Flywheel Constants
     *****************************************************************/
    public static final double FLYWHEEL_RPM_TO_MPS_CF = 0.3292 * 0.7 / 60;       // RPM → m/s (circumference * gear ratio / 60)
    public static final double FLYWHEEL_SPEED_RANGE_MPS = 5;                      // m/s subtracted at close range to prevent overshooting
    public static final double DEFAULT_FLYWHEEL_SPEED_MPS = 15.0;                 //Default flywheel target (Shuffleboard initial value) was 14.5
    public static final double LOBBING_FLYWHEEL_SPEED_MPS = 23.0;                 //Flywheel speed for lobbing balls across field

    // Shooter mount position relative to robot center (meters)
    public static final double SHOOTER_OFFSET_X_METERS   = -Units.inchesToMeters(9.5);   // behind center
    public static final double SHOOTER_OFFSET_Y_METERS   = 0.0;                          // centered
    public static final double SHOOTER_OFFSET_Z_METERS   = Units.inchesToMeters(16.75);  // above ground
    public static final double SHOOTER_YAW_TO_ROBOT_DEG  = 0.0;                          // yaw offset from robot heading

    // Magnus effect – tunable from Shuffleboard at runtime
    public static double MAGNUS_EFFECT_ACCEL = 0.9;                               // Counteracts gravity on projectile. Set to 0.9 for normal operation
    //private static final GenericEntry MAGNUS_EFFECT_ACCEL_ENTRY = tab.add("Magnus Effect Accel", 0.0).getEntry();
        private static final GenericEntry MAGNUS_EFFECT_ACCEL_ENTRY = tab.addPersistent("Magnus Effect Accel", 0.9).getEntry();
    public static double MAGNUS_EFFECT_ACCEL_SIM = 0.0;                               // Counteracts gravity on projectile
    private static final GenericEntry MAGNUS_EFFECT_ACCEL_SIM_ENTRY = tab.add("Magnus Effect Accel Sim", 0.0).getEntry();
    public static  double MAGNUS_EFFECT_ACCEL_SIM_STDDEV = 0.0;                // Standard deviation for simulation randomness
    private static final GenericEntry MAGNUS_EFFECT_ACCEL_SIM_STDDEV_ENTRY = tab.add("Magnus Effect Accel Sim StdDev", 0.0).getEntry();

    // Radial velocity compensation – scales the robot's radial speed (m/s toward/away from target)
    // and adds it to the ball launch speed.  Positive = moving away → more power.
    public static double RADIAL_VELOCITY_SCALE = 1.0;                             // dimensionless multiplier
    private static final GenericEntry RADIAL_VELOCITY_SCALE_ENTRY = tab.add("Radial Vel Scale", 1.0).getEntry();


    /****************************************************************
     * Shooter Motor Configuration
     *****************************************************************/
    // Flywheel motor config
    public static final double FLYWHEEL_RAMP_RATE          = 0.00;        // seconds, open-loop ramp
    public static final int    FLYWHEEL_CURRENT_LIMIT      = 75;         // amps, smart current limit
    public static final double FLYWHEEL_SVA_S              = 0.037212;   // SVA feedforward – static
    public static final double FLYWHEEL_SVA_V              = 0.47969;    // SVA feedforward – velocity
    public static final double FLYWHEEL_SVA_A              = 0.070057;   // SVA feedforward – acceleration
    public static final double FLYWHEEL_PID_P              = 0.00014492;
    public static final double FLYWHEEL_PID_I              = 0.0;
    public static final double FLYWHEEL_PID_D              = 0.0;

    // Flywheel max velocity and acceleration (m/s and m/s²)
    public static final double FLYWHEEL_MAX_VELOCITY = 25.0;      // m/s – tune based on mechanism capabilities
    public static final double FLYWHEEL_MAX_ACCELERATION = 50.0; // m/s² – tune based on mechanism capabilities
    public static final double FLYWHEEL_ALLOWED_ERROR = 0.5;     // m/s – how close to target is "close enough" for PID

    // Feeder motor config
    public static final double FEEDER_RAMP_RATE            = .6;        // 1seconds, open-loop ramp
    public static final int    FEEDER_CURRENT_LIMIT        = 55;         // amps, smart current limit
    // Flipper motor config
    public static final double FLIPPER_RAMP_RATE            = .6;        // 1seconds, open-loop ramp
    public static final int    FLIPPER_CURRENT_LIMIT        = 35;         // amps, smart current limit

    // Feeder / belt / roller duty-cycle setpoints (tunable via Shuffleboard)
    public static double FEEDER_DUTY_CYCLE           = -0.95;
    public static double FEEDER_BELT_DUTY_CYCLE      = 0.9;
    public static double FEEDER_ROLLER_DUTY_CYCLE    = 0.95;

    private static final ShuffleboardLayout feederLayout = tab.getLayout("Feeder Motors", BuiltInLayouts.kList);
    private static final GenericEntry FEEDER_DUTY_ENTRY        = feederLayout.add("Feeder Wheel (%)", FEEDER_DUTY_CYCLE).getEntry();
    private static final GenericEntry FEEDER_BELT_DUTY_ENTRY   = feederLayout.add("Feeder Belt (%)", FEEDER_BELT_DUTY_CYCLE).getEntry();
    private static final GenericEntry FEEDER_ROLLER_DUTY_ENTRY = feederLayout.add("Feeder Roller (%)", FEEDER_ROLLER_DUTY_CYCLE).getEntry();

    // Ball-velocity ↔ flywheel-speed interpolation data (m/s)
    public static final double[][] BALL_VEL_TO_FLYWHEEL_MAP = {
        // { ballVelocity, flywheelSpeed }
        {  4.0,  10.0 },
        {  7.42, 15.0 },
        {  8.1,  20.0 },
        {  8.6,  23.0 },
    };
    public static final double[][] FLYWHEEL_TO_BALL_VEL_MAP = {
        // { flywheelSpeed, ballVelocity }
        { 10.0,  4.0  },
        { 15.0,  7.42 },
        { 20.0,  8.1  },
        { 23.0,  8.6  },
    };

    /****************************************************************
     * Intake Arm Limits (degrees, from absolute encoder)
     * Set INSIDE the physical hardstops to prevent damage.
     * 0° = fully down, positive = arm rising.
     *****************************************************************/
    public static final double INTAKE_ARM_MIN_DEG = -13;   // was at -95
    public static final double INTAKE_ARM_MAX_DEG = 90; //was 10 

    /****************************************************************
     * Intake Motor Configuration
     *****************************************************************/
    // Intake roller motor config
    public static final double INTAKE_ROLLER_RAMP_RATE       = .1;      // seconds, open-loop ramp
    public static final int    INTAKE_ROLLER_CURRENT_LIMIT   = 55;       // amps, smart current limit
    public static final double INTAKE_ROLLER_PID_P           = 5.0 / VortexMotorConstants.kFreeSpeedRpm;
    public static final double INTAKE_ROLLER_PID_I           = 0.0;
    public static final double INTAKE_ROLLER_PID_D           = 0.0;
    public static double INTAKE_ROLLER_DUTY_CYCLE      = 0.9;      // duty cycle when running (tunable)

    // Intake pickup arm motor config
    public static final double INTAKE_ARM_RAMP_RATE          = .5;      // seconds, open-loop ramp
    public static final int    INTAKE_ARM_CURRENT_LIMIT      = 55;       // amps (lower — safety for arm)
    public static double INTAKE_ARM_LIFT_DUTY_CYCLE    = 0.3;      // duty cycle to raise arm (tunable)
    public static double INTAKE_ARM_LOWER_DUTY_CYCLE   = -0.5;     // was -0.3 //duty cycle to lower arm (tunable)
    public static double INTAKE_ARM_LIFT_FLUTTER_DUTY_CYCLE    = 0.3;      // duty cycle to raise arm (tunable)
    public static double INTAKE_ARM_LOWER_FLUTTER_DUTY_CYCLE   = -0.15;   // was -0.3 //duty cycle to lower arm (tunable)

    // Intake arm gear ratio (motor turns : output turns)
    public static final double INTAKE_ARM_GEAR_RATIO         = 1.6;
    public static final double INTAKE_ARM_GEARBOX_RATIO      = 45.0; // 81:1 gearbox inside the Vortex TODO: Verify


    // Absolute encoder conversion (output shaft, 0-1 rotations → degrees)
    public static final double INTAKE_ARM_ENCODER_POS_FACTOR = 360.0 / INTAKE_ARM_GEAR_RATIO;          // rotations → degrees
    public static final double INTAKE_ARM_ENCODER_VEL_FACTOR = 360.0 / INTAKE_ARM_GEAR_RATIO / 60.0;   // rot/min → deg/s

    // Relative (internal NEO Vortex) encoder conversion (motor rotations → output degrees)
    public static final double INTAKE_ARM_REL_POS_FACTOR     = 360.0 / (INTAKE_ARM_GEARBOX_RATIO * INTAKE_ARM_GEAR_RATIO);          // motor rot → degrees
    public static final double INTAKE_ARM_REL_VEL_FACTOR     = 360.0 / (INTAKE_ARM_GEARBOX_RATIO * INTAKE_ARM_GEAR_RATIO) / 60.0;   // motor RPM → deg/s

    private static final ShuffleboardLayout intakeLayout = tab.getLayout("Intake Motors", BuiltInLayouts.kList);
    private static final GenericEntry INTAKE_ROLLER_DUTY_ENTRY   = intakeLayout.add("Intake Roller (%)", INTAKE_ROLLER_DUTY_CYCLE).getEntry();
    private static final GenericEntry INTAKE_ARM_LIFT_DUTY_ENTRY = intakeLayout.add("Arm Lift (%)", INTAKE_ARM_LIFT_DUTY_CYCLE).getEntry();
    private static final GenericEntry INTAKE_ARM_LOWER_DUTY_ENTRY = intakeLayout.add("Arm Lower (%)", INTAKE_ARM_LOWER_DUTY_CYCLE).getEntry();



    //Flipper Speeds
    public static double FLIPPER_LIFT_DUTY_CYCLE    = -0.08;      // duty cycle to raise arm (tunable) (In)
    public static double FLIPPER_LOWER_DUTY_CYCLE   = 0.1;     // was -0.3 //duty cycle to lower arm (tunable)  (This is for putting the flipper out)

    /****************************************************************
     * CAN IDs – Shooter
     *****************************************************************/
    public static final int SHOOTER_FLYWHEEL_CAN_ID1  = 40;
    public static final int SHOOTER_FLYWHEEL_CAN_ID2  = 41;
    public static final int SHOOTER_FLYWHEEL_CAN_ID3  = 43;
    public static final int SHOOTER_FLYWHEEL_CAN_ID4  = 44;
    
    public static final int SHOOTER_FEEDER_CAN_ID1    = 45;
    public static final int SHOOTER_FEEDER_ROLLER_ID  = 50;
    public static final int SHOOTER_FEEDER_BELT_ID    = 33;

    /****************************************************************
     * CAN IDs – Intake
     *****************************************************************/
    public static final int IntakeCANID         = 31;
    public static final int IntakeFollowerCANID = 32;
    public static final int IntakePickupCANID   = 30;

    /****************************************************************
     * CAN IDs – Flipper
     *****************************************************************/
    public static final int FlipperCANID         = 60;


    /****************************************************************
     * Motor Specs
     *****************************************************************/
    public static final class VortexMotorConstants {
        public static final double kFreeSpeedRpm = 6784;
    }

    /****************************************************************
     * Drive Constants
     *****************************************************************/
    public static class DriveConstants {

        // Gyro CAN ID
        public static final int PigeonCANId = 5;

        /*---------- Swerve Module CAN IDs & Encoder Offsets ----------*/
        public static final int FrontLeftSteer          = 22;
        public static final int FrontLeftDrive          = 12;
        public static final int FrontLeftEncoderOffset  = 0;

        public static final int FrontRightSteer         = 21;
        public static final int FrontRightDrive         = 11;
        public static final int FrontRightEncoderOffset = 0;

        public static final int BackLeftSteer           = 23;
        public static final int BackLeftDrive           = 13;
        public static final int BackLeftEncoderOffset   = 0;

        public static final int BackRightSteer          = 20;
        public static final int BackRightDrive          = 10;
        public static final int BackRightEncoderOffset  = 0;

        /*---------- Swerve Module Mechanical / PID ----------*/
        public static final class ModuleConstants {

            // Wheel geometry
            public static final double kWheelDiameterMeters      = Units.inchesToMeters(4);
            public static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
            public static final double kDriveMotorGearRatio      = 1 / 6.92;

            // Turning encoder
            public static final boolean kTurningEncoderInverted         = false;
            public static final double  kTurningEncoderPositionFactor   = (2 * Math.PI);           // radians  
            public static final double  kTurningEncoderVelocityFactor   = (2 * Math.PI) / 60.0;    // rad/s    
            public static final double  kTurningEncoderPositionPIDMinInput = 0;                     // radians
            public static final double  kTurningEncoderPositionPIDMaxInput = kTurningEncoderPositionFactor;

            // Driving encoder conversion factors
            public static final double kDrivingMotorFreeSpeedRps    = VortexMotorConstants.kFreeSpeedRpm / 60;
            public static final double kDriveWheelFreeSpeedRps      = (kDrivingMotorFreeSpeedRps * kDriveMotorGearRatio) * kWheelCircumferenceMeters;
            public static final double kDrivingEncoderPositionFactor = (kWheelDiameterMeters * Math.PI) * kDriveMotorGearRatio;          // meters
            public static final double kDrivingEncoderVelocityFactor = ((kWheelDiameterMeters * Math.PI) * kDriveMotorGearRatio) / 60.0; // m/s

            // Driving PID
            public static final double kDrivingP         = 0.3;
            public static final double kDrivingI         = 0.0;
            public static final double kDrivingD         = 0.0;
            public static final double kDrivingFF        = 1 / kDriveWheelFreeSpeedRps;
            public static final double kDrivingMinOutput = -1;
            public static final double kDrivingMaxOutput =  1;

            // Turning PID
            public static final double kTurningP         = 0.8;
            public static final double kTurningI         = 0;
            public static final double kTurningD         = 0.005;
            public static final double kTurningFF        = 0;
            public static final double kTurningMinOutput = -1;
            public static final double kTurningMaxOutput =  1;

            // NEO motor datasheet values (REV NEO)
            public static final double kNeoStallTorqueNm = 2.6;    // N·m
            public static final double kNeoStallCurrentA  = 105.0;  // A

            // Derived torque constants
            public static final double kMotorTorqueConstantNmPerA = kNeoStallTorqueNm / kNeoStallCurrentA;
            public static final double kMotorToWheelReduction     = 1.0 / kDriveMotorGearRatio;               // ≈ 6.92
            public static final double kWheelTorqueConstantNmPerA = kMotorTorqueConstantNmPerA * kMotorToWheelReduction;
        }

        /*---------- Frame / Kinematics ----------*/
        public static class FrameConstants {
            private static final double WHEEL_BASE_WIDTH  = 20.3125; // inches (Comp Bot is 22)
            private static final double WHEEL_BASE_LENGTH = 20.3125; // inches (Comp Bot is 22)
            public static final double kTrackWidth = Units.inchesToMeters(WHEEL_BASE_WIDTH);
            public static final double kWheelBase  = Units.inchesToMeters(WHEEL_BASE_LENGTH);

            // Module offsets (FL, FR, BL, BR)
            public static final Translation2d flModuleOffset = new Translation2d( kWheelBase / 2,  kTrackWidth / 2);
            public static final Translation2d frModuleOffset = new Translation2d( kWheelBase / 2, -kTrackWidth / 2);
            public static final Translation2d blModuleOffset = new Translation2d(-kWheelBase / 2,  kTrackWidth / 2);
            public static final Translation2d brModuleOffset = new Translation2d(-kWheelBase / 2, -kTrackWidth / 2);

            public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
                flModuleOffset, frModuleOffset, blModuleOffset, brModuleOffset
            );

            // Heading PID
            public static final double AngleP = 0.05;
            public static final double AngleD = 0.01;

            // Physical limits
            public static double kPhysicalMaxAcceleration                        = 3;
            public static double kphysicalMaxAngularAccelerationRadiansPerSecond = 1 * Math.PI;
            public static double kPhysicalMaxSpeedMetersPerSecond                = 4.69;
            public static double kPhysicalMaxAngularSpeedRadiansPerSecond        = 1.5 * Math.PI;

            public void setSpeedAndAccelConstants(double kMaxAcc, double kMaxAngAcc, double kMaxSpeed, double kMaxAngSpeed) {
                kPhysicalMaxAcceleration                        = kMaxAcc;
                kphysicalMaxAngularAccelerationRadiansPerSecond = kMaxAngAcc;
                kPhysicalMaxSpeedMetersPerSecond                = kMaxSpeed;
                kPhysicalMaxAngularSpeedRadiansPerSecond        = kMaxAngSpeed;
            }
        }

        /*---------- PathPlanner Path-Following PID ----------*/
        public static PPHolonomicDriveController pathFollowerConfig = new PPHolonomicDriveController(
            new PIDConstants(10, 0.01, 0.1), // Translation PID
            new PIDConstants(7.5, 0, 0));    // Rotation PID
    }
    

    private static final AprilTagFieldLayout realFieldAprilTagLayout = loadAprilTagFieldLayout("april_tag_fields/2026-rebuilt-welded.json");
    private static final AprilTagFieldLayout calibrationFieldAprilTagLayout = loadAprilTagFieldLayout("april_tag_fields/calibration_tags.json");
    private static final AprilTag[] AllAprilTags = concatenateAprilTags(realFieldAprilTagLayout, calibrationFieldAprilTagLayout);
    
    private static AprilTag[] concatenateAprilTags(AprilTagFieldLayout realLayout, AprilTagFieldLayout calibLayout) {
        var realTags = realLayout.getTags();
        var calibTags = calibLayout.getTags();
        
        AprilTag[] combined = new AprilTag[realTags.size() + calibTags.size()];
        int index = 0;
        
        // Add real field tags
        for (AprilTag tag : realTags) {
            combined[index++] = tag;
        }
        
        // Add calibration tags
        for (AprilTag tag : calibTags) {
            combined[index++] = tag;
        }
        
        return combined;
    }
    
    public static final AprilTagFieldLayout aprilTagFieldLayout = new AprilTagFieldLayout(java.util.List.of(AllAprilTags), realFieldAprilTagLayout.getFieldLength(), realFieldAprilTagLayout.getFieldWidth());
    
    private static AprilTagFieldLayout loadAprilTagFieldLayout(String relativePath) {
        try {
            String fullPath = Filesystem.getDeployDirectory().toPath().resolve(relativePath).toString();
            System.out.printf("Loading AprilTag field layout from %s\n", fullPath);
            return new AprilTagFieldLayout(fullPath);
        } catch (IOException e) {
            throw new UncheckedIOException("Failed to load AprilTag field layout from " + relativePath, e);
        }
    }
    public static final double FIELD_LENGTH = realFieldAprilTagLayout.getFieldLength();
    public static final double FIELD_WIDTH = realFieldAprilTagLayout.getFieldWidth();
    
    
    // Target information 2026
    
    public static final Transform3d RED_ALLIANCE_COORDINATE_TRANSFORM = new Transform3d(
        new Translation3d(16.54175, 8.0137, 0.0),
        new Rotation3d(0.0, 0.0, Math.toRadians(180.0))
        );
    public static final Pose3d HopperPose = new Pose3d(new Translation3d(Units.inchesToMeters(185.56),
                                                                    Constants.FIELD_WIDTH/2, 
                                                                    Units.inchesToMeters(70)),new Rotation3d(0,0,0));
    public static final Pose3d nearfieldLeftPose = new Pose3d(new Translation3d(Units.inchesToMeters(110),
                                                                    Units.inchesToMeters(210.32), 
                                                                    Units.inchesToMeters(0)),new Rotation3d(0,0,0));
    public static final Pose3d nearfieldRightPose = new Pose3d(new Translation3d(Units.inchesToMeters(110),
                                                                    Units.inchesToMeters(90.32), 
                                                                    Units.inchesToMeters(0)),new Rotation3d(0,0,0));
    public static final double LOCAL_ZONE_X_LIMIT = Units.inchesToMeters(156);
    public static final Pose3d HopperPoseBlue = HopperPose;
    // public static final Transform3d HopperPoseRedTransform3d = Constants.RED_ALLIANCE_COORDINATE_TRANSFORM.plus(new Transform3d(HopperPose.getTranslation(),HopperPose.getRotation()));
    public static final Pose3d HopperPoseRed = new Pose3d(new Translation3d(Constants.FIELD_LENGTH-HopperPose.getX(),HopperPose.getY(),HopperPose.getZ()),HopperPose.getRotation());
    /****************************************************************
     * Line-Align Waypoints
     *
     * Each Pose2d defines a "rail" the driver can slide along:
     *   • Translation = anchor point of the line on the field
     *   • Rotation    = direction of the line (robot slides along
     *                   the X-axis of this pose)
     *
     * Waypoints are authored for the BLUE alliance.  Call
     * getLineAlignWaypoints() at runtime to get the correct list
     * for the current alliance (Red poses are mirrored across
     * the field center-line).
     *****************************************************************/
    public static final class LineAlignConstants {
        // PID gains for cross-track (perpendicular-to-line) correction
        public static final double kCrossTrackP = 3.0;   // m/s per meter of error
        public static final double kCrossTrackI = 0.0;
        public static final double kCrossTrackD = 0.1;
        public static final double kMaxCrossTrackCorrection = 2.0; // m/s clamp

        // Maximum distance (meters) from the closest waypoint before
        // the feature refuses to engage (prevents locking to a far-away line)
        public static final double kMaxSnapDistance = 3.0; // meters

        // Blue-alliance waypoints — add / remove entries as needed
        // Example: a line along the X-axis at field coordinates (3, 2) heading 0°
        //          means the robot slides left/right along the +X direction at Y=2
        private static final Pose2d[] BLUE_WAYPOINTS = {
            // ---- EXAMPLE waypoints — replace with real field positions ----
            new Pose2d(4.57,.655, Rotation2d.fromDegrees(0)),
            new Pose2d(4.57,7.477, Rotation2d.fromDegrees(0)),
            new Pose2d(8.57,.655, Rotation2d.fromDegrees(0)),
            new Pose2d(8.57,7.477, Rotation2d.fromDegrees(0)),
            // new Pose2d(4.0, 2.0, Rotation2d.fromDegrees(90)),
        };
        private static final Pose2d[] BLUE_WAYPOINTS_MID_FIELD = {
            new Pose2d(4.57,.655, Rotation2d.fromDegrees(0)),
            new Pose2d(4.57,7.477, Rotation2d.fromDegrees(0)),
            new Pose2d(8.57,.655, Rotation2d.fromDegrees(0)),
            new Pose2d(8.57,7.477, Rotation2d.fromDegrees(0)),
            new Pose2d(5.73,3.64, Rotation2d.fromDegrees(90)),
            new Pose2d(10.85,3.64, Rotation2d.fromDegrees(90)),
        };

        /** Return the waypoint list for the current alliance colour. */
        public static Pose2d[] getWaypoints() {
            var alliance = edu.wpi.first.wpilibj.DriverStation.getAlliance();
            boolean isRed = alliance.isPresent()
                         && alliance.get() == edu.wpi.first.wpilibj.DriverStation.Alliance.Red;
            if (!isRed) {
                return BLUE_WAYPOINTS;
            }
            // Mirror each pose for Red: X → FIELD_LENGTH - X, heading → heading + 180°
            Pose2d[] red = new Pose2d[BLUE_WAYPOINTS.length];
            for (int i = 0; i < BLUE_WAYPOINTS.length; i++) {
                Pose2d bp = BLUE_WAYPOINTS[i];
                red[i] = new Pose2d(
                    FIELD_LENGTH - bp.getX(),
                    bp.getY(),
                    bp.getRotation().rotateBy(Rotation2d.fromDegrees(180)));
            }
            return red;
        }
        public static Pose2d[] getMidFieldWaypoints() {
            var alliance = edu.wpi.first.wpilibj.DriverStation.getAlliance();
            boolean isRed = alliance.isPresent()
                         && alliance.get() == edu.wpi.first.wpilibj.DriverStation.Alliance.Red;
            if (!isRed) {
                return BLUE_WAYPOINTS_MID_FIELD;
            }
            // Mirror each pose for Red: X → FIELD_LENGTH - X, heading → heading + 180°
            Pose2d[] red = new Pose2d[BLUE_WAYPOINTS.length];
            for (int i = 0; i < BLUE_WAYPOINTS.length; i++) {
                Pose2d bp = BLUE_WAYPOINTS[i];
                red[i] = new Pose2d(
                    FIELD_LENGTH - bp.getX(),
                    bp.getY(),
                    bp.getRotation().rotateBy(Rotation2d.fromDegrees(180)));
            }
            return red;
        }
    }

    // Camera Constants



    // At the risk of complicating this camera related part of the constants, 
    // I have made it so that multiple camera parameters can be added here,
    //  and there should not be any other changes elsewhere in the code. CMR
    // Hard rejection radius for Camera → Drive vision measurements.
    // This is a safety net against tag misidentification; it does NOT need
    // to be large enough for initial relocalization (Drive handles that
    // internally via the poseInitialized state machine).  The innovation
    // gate in Drive.addVisionMeasurement provides soft rejection for
    // measurements within this radius.
    public static final double ACCEPTABLE_CAMERA_POSE_UPDATE_DISTANCE = 2.0; // meters
    public static final Pose2d ROBOT_POSE_FOR_CALIBRATION = new Pose2d(
        new Translation2d(0.0, 0.0),
        new Rotation2d(0.0)
        );
    public enum CameraConstants{
        // initialize values for first camera, copy for second camera and so on
        CAMERA1("Left-Camera", 
            new Transform3d( new Translation3d( 
                -Units.inchesToMeters(12),                                    // x rbt to cam in meters
                Units.inchesToMeters(6.625+1.125),                                      // y rbt to cam in meters
                Units.inchesToMeters(16.45))                                    // z rbt to cam in meters
            , new Rotation3d(
                Units.degreesToRadians(0)+0.02,        // roll
                Units.degreesToRadians(0)+0.01,        // pitch
                Units.degreesToRadians(132)         // yaw
            ))),
        CAMERA2("Right-Camera", 
            new Transform3d( new Translation3d( 
                -Units.inchesToMeters(12),                                    // x rbt to cam in meters
                -Units.inchesToMeters(6.625+1.125),                                      // y rbt to cam in meters
                Units.inchesToMeters(16.45))                                    // z rbt to cam in meters
            , new Rotation3d(
                0.034,                              // roll
                0.057,                                  // pitch
                Units.degreesToRadians(-135)                               // yaw
            ))),
            
            ;
        // cameraConstants underlying constructor and getters
        private String Name;
        private Transform3d RobotToCamera;
        // individual item constructor
        CameraConstants(String Name, Transform3d RobotToCamera){
            this.Name = Name;
            this.RobotToCamera = RobotToCamera;
        }
        // name getter
        public String getName(){
            return this.Name;
        }
        // R2C transform getter
        public Transform3d getRobotToCamera(){
            return RobotToCamera;
        }
    }
    
    @Override
    public void periodic(){
    //     // Magnus effect
    //     MAGNUS_EFFECT_ACCEL = MAGNUS_EFFECT_ACCEL_ENTRY.getDouble(MAGNUS_EFFECT_ACCEL);
    //     MAGNUS_EFFECT_ACCEL_SIM = MAGNUS_EFFECT_ACCEL_SIM_ENTRY.getDouble(MAGNUS_EFFECT_ACCEL_SIM);
    //     MAGNUS_EFFECT_ACCEL_SIM_STDDEV = MAGNUS_EFFECT_ACCEL_SIM_STDDEV_ENTRY.getDouble(MAGNUS_EFFECT_ACCEL_SIM_STDDEV);
    //     // Radial velocity compensation scale
    //     RADIAL_VELOCITY_SCALE = RADIAL_VELOCITY_SCALE_ENTRY.getDouble(RADIAL_VELOCITY_SCALE);
    //     // Feeder motor duty cycles
    //     FEEDER_DUTY_CYCLE        = FEEDER_DUTY_ENTRY.getDouble(FEEDER_DUTY_CYCLE);
    //     FEEDER_BELT_DUTY_CYCLE   = FEEDER_BELT_DUTY_ENTRY.getDouble(FEEDER_BELT_DUTY_CYCLE);
    //     FEEDER_ROLLER_DUTY_CYCLE = FEEDER_ROLLER_DUTY_ENTRY.getDouble(FEEDER_ROLLER_DUTY_CYCLE);

    //     // Intake motor duty cycles
    //     INTAKE_ROLLER_DUTY_CYCLE   = INTAKE_ROLLER_DUTY_ENTRY.getDouble(INTAKE_ROLLER_DUTY_CYCLE);
    //     INTAKE_ARM_LIFT_DUTY_CYCLE = INTAKE_ARM_LIFT_DUTY_ENTRY.getDouble(INTAKE_ARM_LIFT_DUTY_CYCLE);
    //     INTAKE_ARM_LOWER_DUTY_CYCLE = INTAKE_ARM_LOWER_DUTY_ENTRY.getDouble(INTAKE_ARM_LOWER_DUTY_CYCLE);
    }
    
}