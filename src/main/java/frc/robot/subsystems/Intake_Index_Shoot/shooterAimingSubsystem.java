package frc.robot.subsystems.Intake_Index_Shoot;

import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import frc.robot.Constants;

/****************************************************************
 * Shooter Subsystem Definition
*****************************************************************/
public class shooterAimingSubsystem {
    /****************************************************************
     * Shooter Solver Instance
    *****************************************************************/
    private aimingCalculator _aiming_calculator;
    private Pose3d targetPose = Constants.HopperPose;   
    private Transform3d targetPoseOffset = new Transform3d(new Translation3d(0,0,0), new Rotation3d(0,0,0)); // can be used to adjust target pose based on distance to target or other factors. Currently set to 0 for no adjustment.
    /****************************************************************
     * Supplier definitions
    *****************************************************************/
    private Supplier<Pose2d> robotPoseSupplier;
    private boolean PosePredictionFaulted = false; // if true, will cause the shooter solver to pause pose prediction and use last known pose. Used to prevent pose prediction from going crazy when camera updates are paused.
    @SuppressWarnings("unused")
    private Supplier<Transform2d> robotVelocitySupplier;
    private Supplier<Double> shooterMuzzleV0Supplier;
    /****************************************************************
     *  Backup Pose Definitions 
    ****************************************************************/
   
    private Pose2d BackupPoses[] = {new Pose2d(4,0.718, new Rotation2d()), new Pose2d(4,7.4, new Rotation2d()), new Pose2d(1.8,4, new Rotation2d())}; // backup poses to use if pose prediction is faulted. currently set to 3 random poses on the field, but should be set to specific poses that are useful for shooting based on where the robot is on the field.
    public int backupPoseIndex = 0;

    /****************************************************************
     *  Initialization Functions
    *****************************************************************/
    public shooterAimingSubsystem(Supplier<Pose2d> robotPoseSupplier, Supplier<Transform2d> robotVelocitySupplier, Supplier<Double> shooterMuzzleV0Supplier){
        setupShooterSolver(robotPoseSupplier, robotVelocitySupplier,shooterMuzzleV0Supplier);
        this.shooterMuzzleV0Supplier = shooterMuzzleV0Supplier;
        setup_BackupPoses();
    }
    public static shooterAimingSubsystem getInstance(Supplier<Pose2d> robotPoseSupplier, Supplier<Transform2d> robotVelocitySupplier, Supplier<Double> shooterMuzzleV0Supplier){
        return new shooterAimingSubsystem(robotPoseSupplier, robotVelocitySupplier, shooterMuzzleV0Supplier);
    }
    public void setup_BackupPoses(){

        var alliance = DriverStation.getAlliance();
        
        // Initialize with identity transform (no change for Blue alliance)
        Transform3d allianceTransform = new Transform3d(new Translation3d(0,0,0), new Rotation3d(0,0,0));
        
        // Apply Red alliance coordinate transform if applicable
        if (alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red) {
            allianceTransform = Constants.RED_ALLIANCE_COORDINATE_TRANSFORM;
        }

        for(int i = 0; i < BackupPoses.length; i++){
            Transform3d fieldPoseTransform3d = new Transform3d(new Translation3d(BackupPoses[i].getTranslation()), new Rotation3d(0,0,0));
            fieldPoseTransform3d = allianceTransform.plus(fieldPoseTransform3d);
            BackupPoses[i] = new Pose2d(fieldPoseTransform3d.getTranslation().toTranslation2d(), fieldPoseTransform3d.getRotation().toRotation2d());
        }
    }
    /****************************************************************
     * Used to change the target pose, with transform based on alliance
    *****************************************************************/
    public void change_target(Pose3d targetPose){
        // Determine the current alliance
        var alliance = DriverStation.getAlliance();
        
        // Initialize with identity transform (no change for Blue alliance)
        Transform3d allianceTransform = new Transform3d(new Translation3d(0,0,0), new Rotation3d(0,0,0));
        
        // Apply Red alliance coordinate transform if applicable
        if (alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red) {
            allianceTransform = Constants.RED_ALLIANCE_COORDINATE_TRANSFORM;
        }
        
        // Create transform from the input target pose (assuming flat target with no rotation)
        Transform3d fieldTargetTransform3d = new Transform3d(targetPose.getTranslation(), new Rotation3d(0,0,0));
        
        // Combine alliance transform with target pose transform
        fieldTargetTransform3d = allianceTransform.plus(fieldTargetTransform3d);
        
        // Update the internal target pose with the transformed coordinates
        this.targetPose = new Pose3d(fieldTargetTransform3d.getTranslation(),fieldTargetTransform3d.getRotation());
    }
    /****************************************************************
     * Supplier for target pose
    *****************************************************************/
    private Pose3d targetPoseSup(){
        return this.targetPose.plus(targetPoseOffset);
    }
    public double distanceToTarget(){
        Pose2d currentPose = robotPoseSupplier.get();
        double dx = targetPose.getX() - currentPose.getX();
        double dy = targetPose.getY() - currentPose.getY();
        return Math.hypot(dx, dy);
    }
    /** Returns the current target position projected to the XY plane. */
    public Translation2d getTargetTranslation2d(){
        return targetPose.toPose2d().getTranslation();
    }
    /****************************************************************
     * Function to allow or disallow shooting based on robot position. Function also takes position into account 
     * to set target pose based on where the robot is on the field.
    *****************************************************************/
    public void AllowAiming(boolean allow){
        // Determine the current alliance
        var alliance = DriverStation.getAlliance();
        boolean isRed = false;
        if (alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red) {
            isRed = true;
        }
        Pose2d currentPose = robotPoseSupplier.get();
        
        // if within the local zone, target hopper, else target nearfield left or right based on which side of the field the robot is on
        if((!isRed &&  currentPose.getX() < Constants.LOCAL_ZONE_X_LIMIT) || (isRed && (currentPose.getX() > (Constants.FIELD_LENGTH - Constants.LOCAL_ZONE_X_LIMIT)))){
            this.change_target(Constants.HopperPose);
        }else{ // if outside local zone, shoot home nearfield based on which side of the field the robot is on
            if((!isRed && currentPose.getY() > Constants.FIELD_WIDTH/2 ) || (isRed && (currentPose.getY() < (Constants.FIELD_WIDTH/2)))){
                this.change_target(Constants.nearfieldLeftPose);
            }else{
                this.change_target(Constants.nearfieldRightPose);
            }
        }
        System.out.println("allow aiming: " + allow);

        _aiming_calculator.AllowShooting(allow);

    }
    /****************************************************************
     * Shooter Solver Setup
    *****************************************************************/
    @SuppressWarnings("unused")
    private void setupShooterSolver(Supplier<Pose2d> robotPoseSupplier, Supplier<Transform2d> robotVelocitySupplier, Supplier<Double> shooterMuzzleV0Supplier){
         /****************************************************************
         * Setup Suppliers for Shooter Solver
        *****************************************************************/
        Supplier<Pose3d> targetPoseSupplier = () -> targetPoseSup();
        // further protect the suppliers in case the camera updates are paused or broken / we instead work with set backup poses
        this.robotPoseSupplier = () -> {
                                        if(PosePredictionFaulted){
                                            return BackupPoses[backupPoseIndex];
                                        }else{ 
                                            return robotPoseSupplier.get();
                                        }
                                        };
        this.robotVelocitySupplier = () -> {
                                        if(PosePredictionFaulted){
                                            return new Transform2d();
                                        }else{ 
                                            return robotVelocitySupplier.get();
                                        }
                                        };
        
        // Shooter-to-robot transform supplier
        Translation3d shooterRelativePosition = new Translation3d(Constants.SHOOTER_OFFSET_X_METERS, Constants.SHOOTER_OFFSET_Y_METERS, Constants.SHOOTER_OFFSET_Z_METERS);
        
        double shooterYawtoRobot = Constants.SHOOTER_YAW_TO_ROBOT_DEG;
        
        Supplier<Transform3d> shooterTransformSupplier = () -> new Transform3d(shooterRelativePosition, new Rotation3d(0,0,Math.toRadians(shooterYawtoRobot)));
        
        
        
        /****************************************************************
         * Get Supplier for muzzle velocity from SmartDashboard
        *****************************************************************/
        ShuffleboardTab tab = Shuffleboard.getTab("Competition");
        
        
        // Create the Shooter_Solver instance
        _aiming_calculator = aimingCalculator.getInstance(1,
        this.robotPoseSupplier,
        this.robotVelocitySupplier,
        shooterTransformSupplier,
        targetPoseSupplier,
        shooterMuzzleV0Supplier
        );
        _aiming_calculator.getBestSolutionStatus(); // warmup and get rid of java warnings
        
    
    }
    /****************************************************************
     * Getters for required shooter yaw and shooting allowed status
    *****************************************************************/
    public double getRobotRequiredYawRad(){
        return _aiming_calculator.getRobotRequiredYawRad();
    }
    public boolean isAimingAllowed(){
        return _aiming_calculator.isAimingAllowed();
    }
    public void setCameraUpdatesPaused(boolean paused){
        this.PosePredictionFaulted = paused;
    }
    public double getShooterRequiredPitchRad(){
        return _aiming_calculator.getShooterRequiredPitchRad();
    }
    public void setTargetPoseOffset(double xOffset, double yOffset){
        this.targetPoseOffset = new Transform3d(new Translation3d(xOffset, yOffset, 0), new Rotation3d(0,0,0));
    }
    public void incrementBackupPoseIndex(boolean down){
        if(down){
            backupPoseIndex = (backupPoseIndex - 1 + BackupPoses.length) % BackupPoses.length;
        }else{
            backupPoseIndex = (backupPoseIndex + 1) % BackupPoses.length;
        }
    }
    
}

