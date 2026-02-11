package frc.robot.subsystems.Intake_Index_Shoot;

import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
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
    private aimingCalculator _Shooter_Solver;
    private Pose3d targetPose = Constants.HopperPose;   
    /****************************************************************
     * Supplier definitions
    *****************************************************************/
    private Supplier<Pose2d> robotPoseSupplier;
    private boolean PosePredictionFaulted = false; // if true, will cause the shooter solver to pause pose prediction and use last known pose. Used to prevent pose prediction from going crazy when camera updates are paused.
    @SuppressWarnings("unused")
    private Supplier<Transform2d> robotVelocitySupplier;
    
    /****************************************************************
     *  Backup Pose Definitions 
    ****************************************************************/
   // TODO: get backup poses working
    private Pose2d BackupPoses[] = {new Pose2d(), new Pose2d(), new Pose2d()};
    public int backupPoseIndex = 0;

    /****************************************************************
     *  Initialization Functions
    *****************************************************************/
    public shooterAimingSubsystem(Supplier<Pose2d> robotPoseSupplier, Supplier<Transform2d> robotVelocitySupplier){
        setupShooterSolver(robotPoseSupplier, robotVelocitySupplier);
        setup_BackupPoses();
    }
    public static shooterAimingSubsystem getInstance(Supplier<Pose2d> robotPoseSupplier, Supplier<Transform2d> robotVelocitySupplier){
        return new shooterAimingSubsystem(robotPoseSupplier, robotVelocitySupplier);
    }
    public void setup_BackupPoses(){

        var alliance = DriverStation.getAlliance();
        
        // Initialize with identity transform (no change for Blue alliance)
        Transform3d allianceTransform = new Transform3d(new Translation3d(0,0,0), new Rotation3d(0,0,0));
        
        // Apply Red alliance coordinate transform if applicable
        if (alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red) {
            System.out.println("Red Alliance Target Transform Applied");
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
            System.out.println("Red Alliance Target Transform Applied");
            allianceTransform = Constants.RED_ALLIANCE_COORDINATE_TRANSFORM;
        }
        
        // Create transform from the input target pose (assuming flat target with no rotation)
        Transform3d fieldTargetTransform3d = new Transform3d(targetPose.getTranslation(), new Rotation3d(0,0,0));
        
        // Combine alliance transform with target pose transform
        fieldTargetTransform3d = allianceTransform.plus(fieldTargetTransform3d);
        
        // Update the internal target pose with the transformed coordinates
        this.targetPose = new Pose3d(fieldTargetTransform3d.getTranslation(),fieldTargetTransform3d.getRotation());
        System.out.println(this.targetPose.getX()+", "+this.targetPose.getY()+", "+this.targetPose.getZ());
    }
    /****************************************************************
     * Supplier for target pose
    *****************************************************************/
    private Pose3d targetPoseSup(){
        return this.targetPose;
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
           

        _Shooter_Solver.AllowShooting(allow);

    }
    /****************************************************************
     * Shooter Solver Setup
    *****************************************************************/
    @SuppressWarnings("unused")
    private void setupShooterSolver(Supplier<Pose2d> robotPoseSupplier, Supplier<Transform2d> robotVelocitySupplier){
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
        Translation3d shooterRelativePosition = new Translation3d(-0.3, 0.0, 0.5);
        
        double shooterYawtoRobot = 0.0;
        
        Supplier<Transform3d> shooterTransformSupplier = () -> new Transform3d(shooterRelativePosition, new Rotation3d(0,0,Math.toRadians(shooterYawtoRobot)));
        
        double shooterMuzzleV0 = 9.5; // Muzzle velocity (m/s)
        
        /****************************************************************
         * Get Supplier for muzzle velocity from SmartDashboard
        *****************************************************************/
        ShuffleboardTab tab = Shuffleboard.getTab("shooterSolver");
        GenericEntry shooterV0 = tab.add("Shooter Solver Muzzle V0", shooterMuzzleV0).getEntry();
        Supplier<Double> shooterMuzzleV0Supplier = () ->shooterV0.getDouble(shooterMuzzleV0);
        
        // Create the Shooter_Solver instance
        _Shooter_Solver = aimingCalculator.getInstance(1,
        this.robotPoseSupplier,
        this.robotVelocitySupplier,
        shooterTransformSupplier,
        targetPoseSupplier,
        shooterMuzzleV0Supplier
        );
        _Shooter_Solver.getBestSolutionStatus(); // warmup and get rid of java warnings
        
    
    }
    /****************************************************************
     * Getters for required shooter yaw and shooting allowed status
    *****************************************************************/
    public double getRobotRequiredYawRad(){
        return _Shooter_Solver.getRobotRequiredYawRad();
    }
    public boolean isShootingAllowed(){
        return _Shooter_Solver.isShootingAllowed();
    }
    public void setCameraUpdatesPaused(boolean paused){
        this.PosePredictionFaulted = paused;
    }
    
}

