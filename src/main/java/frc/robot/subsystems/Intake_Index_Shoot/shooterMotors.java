package frc.robot.subsystems.Intake_Index_Shoot;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import frc.robot.Constants;

import java.util.function.Supplier;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.networktables.GenericEntry;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import frc.robot.Constants.VortexMotorConstants;

public class shooterMotors {
    // Flywheel Motor Gruup
    
    private SparkFlexConfig MainFlywheelConfig;
    private SparkFlexConfig FlywheelFollowerConfig;
    private SparkFlexConfig FlywheelFollowerConfigInverted;
    
    private SparkFlex MainFlywheelMotor;
    private SparkFlex Flywheel2;
    private SparkFlex Flywheel3;
    private SparkFlex Flywheel4;
    
    
    private SparkMaxConfig FeederConfig;
    private SparkMaxConfig FeederFollowerConfig;
    private SparkMax Feeder;
    private SparkMax FeederFollower;

    private SparkFlexConfig FeederBeltConfig;
    private SparkFlex FeederBelt;

    private SparkFlexConfig FeederRollerConfig;
    private SparkFlex FeederRoller;

    private boolean FlywheelSparkInitialized = true;
    private RelativeEncoder FlywheelEncoder;
    private final SparkClosedLoopController FlywheelPIClosedLoopController;
    private boolean FeederSparkInitialized = true;
    private RelativeEncoder FeederEncoder;
    private final SparkClosedLoopController FeederPIClosedLoopController;

    private ShuffleboardTab tab = Shuffleboard.getTab("Test Motors");
    private GenericEntry ShooterMotorRPM = tab.add("ShooterMetersPerSecond" , 10).getEntry();
    private Supplier<Double> distanceToTargetSupplier;
    public shooterMotors(){
        // Flywheel setup
        MainFlywheelConfig = new SparkFlexConfig();
        MainFlywheelConfig.openLoopRampRate(0.5);
        MainFlywheelConfig.idleMode(IdleMode.kCoast);
        MainFlywheelConfig.smartCurrentLimit(55);
        MainFlywheelConfig.encoder.velocityConversionFactor(Constants.FLYWHEEL_RPM_TO_MPS_CF); // Converting from RPM to MPS, 0.3292 is the circumference of the flywheel, .7 is the gear ratio, and 60 converts from minutes to seconds
        MainFlywheelConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        // TODO: Tune this 
        MainFlywheelConfig.closedLoop.pid(3/(Constants.FLYWHEEL_RPM_TO_MPS_CF * VortexMotorConstants.kFreeSpeedRpm),0,0);
        MainFlywheelConfig.closedLoop.feedForward.sv(.5,60/(Constants.FLYWHEEL_RPM_TO_MPS_CF * VortexMotorConstants.kFreeSpeedRpm));
        MainFlywheelConfig.closedLoop.outputRange(-1, 1);
        try{    
            MainFlywheelMotor = new SparkFlex(Constants.SHOOTER_FLYWHEEL_CAN_ID1, MotorType.kBrushless);
            MainFlywheelMotor.configure(MainFlywheelConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        } catch (Exception e){
            System.out.println("Shooter Flywheel Motor Failed to Initialize");
            e.printStackTrace();
            FlywheelSparkInitialized = false;
        }
        FlywheelEncoder = MainFlywheelMotor.getEncoder();
        FlywheelPIClosedLoopController = MainFlywheelMotor.getClosedLoopController();

        FlywheelFollowerConfig = new SparkFlexConfig();
        FlywheelFollowerConfig.idleMode(IdleMode.kCoast);
        FlywheelFollowerConfig.follow(MainFlywheelMotor.getDeviceId(), false);
        FlywheelFollowerConfigInverted = new SparkFlexConfig();

        FlywheelFollowerConfigInverted.follow(MainFlywheelMotor.getDeviceId(), true);

        FlywheelFollowerConfigInverted.idleMode(IdleMode.kCoast);

        try{
            Flywheel2 = new SparkFlex(Constants.SHOOTER_FLYWHEEL_CAN_ID2, MotorType.kBrushless);
            Flywheel2.configure(FlywheelFollowerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        }catch (Exception e){
            System.out.println("Shooter Flywheel Follower Motor 2 Failed to Initialize");
            e.printStackTrace();
        }
        try{
            Flywheel3 = new SparkFlex(Constants.SHOOTER_FLYWHEEL_CAN_ID3, MotorType.kBrushless);
            Flywheel3.configure(FlywheelFollowerConfigInverted, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        }catch (Exception e){
            System.out.println("Shooter Flywheel Follower Motor 3 Failed to Initialize");
            e.printStackTrace();
        }
        try{
            Flywheel4 = new SparkFlex(Constants.SHOOTER_FLYWHEEL_CAN_ID4, MotorType.kBrushless);
            Flywheel4.configure(FlywheelFollowerConfigInverted, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        }catch (Exception e){
            System.out.println("Shooter Flywheel Follower Motor 4 Failed to Initialize");
            e.printStackTrace();
        }
        
        
        
        // Feeder setup
        FeederConfig = new SparkMaxConfig();
        FeederConfig.openLoopRampRate(0.5);
        FeederConfig.idleMode(IdleMode.kCoast);
        FeederConfig.smartCurrentLimit(55);
        FeederConfig.encoder.velocityConversionFactor(1);
        FeederConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        FeederConfig.closedLoop.pid(.5/VortexMotorConstants.kFreeSpeedRpm,0,0);
        FeederConfig.closedLoop.outputRange(-1, 1);
        
        FeederBeltConfig = new SparkFlexConfig();
        FeederBeltConfig.idleMode(IdleMode.kCoast);
        FeederBeltConfig.openLoopRampRate(.5);
        FeederBeltConfig.smartCurrentLimit(55);

        FeederRollerConfig = new SparkFlexConfig();
        FeederRollerConfig.idleMode(IdleMode.kCoast);
        FeederRollerConfig.openLoopRampRate(.5);
        FeederRollerConfig.smartCurrentLimit(55);

        FeederBelt = new SparkFlex(Constants.SHOOTER_FEEDER_BELT_ID, MotorType.kBrushless);
        FeederBelt.configure(FeederBeltConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        
        FeederRoller = new SparkFlex(Constants.SHOOTER_FEEDER_ROLLER_ID, MotorType.kBrushless);
        FeederRoller.configure(FeederRollerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        
        try{
            Feeder = new SparkMax(Constants.SHOOTER_FEEDER_CAN_ID1, MotorType.kBrushless);
            Feeder.configure(FeederConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        } catch (Exception e){
            System.out.println("Shooter Feeder Motor Failed to Initialize");
            e.printStackTrace();
            FeederSparkInitialized = false;
        }

        FeederEncoder = Feeder.getEncoder();
        FeederPIClosedLoopController = Feeder.getClosedLoopController();
        FeederFollowerConfig = new SparkMaxConfig();
        FeederFollowerConfig.idleMode(IdleMode.kCoast);
        FeederFollowerConfig.follow(Feeder.getDeviceId(), true);
        // try{
        //     FeederFollower = new SparkMax(Constants.SHOOTER_FEEDER_CAN_ID2, MotorType.kBrushless);
        //     FeederFollower.configure(FeederFollowerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        // }catch (Exception e){
        //     System.out.println("Shooter Feeder Follower Motor Failed to Initialize");
        //     e.printStackTrace();
        // }

        tab.addDouble("Flywheel MPS Actual", ()-> FlywheelEncoder.getVelocity());
        tab.addDouble("Feeder RPM Actual", ()-> FeederEncoder.getVelocity());
    }    
    public void setTargetDistanceSupplier(Supplier<Double> distanceToTargetSupplier){
        this.distanceToTargetSupplier = distanceToTargetSupplier;
    }   
    public void setFlywheelSpeed(){
        if (!FlywheelSparkInitialized){
            return;
        }
        double MPS = ShooterMotorRPM.getDouble(10.0);
        // TODO: Tune this distance speed adjustment func.
        if (distanceToTargetSupplier != null) {
            double distance = distanceToTargetSupplier.get();
            // Example: Adjust MPS based on distance (this is a simple linear adjustment, you may want to use a more complex function based on testing)
            MPS -= Constants.FLYWHEEL_SPEED_RANGE_MPS/((distance + 1)); // this function gives 5 MPS of variance between the closest and infinite range. The Smart dashboard value is the theoretial cap at infinite range, and the function decreases MPS as the target gets closer, with a steep decrease at close range and a gradual increase at long range. Adjust the constants as needed based on testing.
        }
        FlywheelPIClosedLoopController.setSetpoint(MPS,ControlType.kVelocity);
        
    }
    public void stopFlywheel(){
        if (!FlywheelSparkInitialized){
            return;
        }
        MainFlywheelMotor.set(0);
        // FlywheelPIClosedLoopController.setSetpoint(0, ControlType.kVelocity);
    }

    public void setFeederSpeed(){
        if (!FeederSparkInitialized){
            return;
        }
        Feeder.set(-.85);
        FeederBelt.set(0.25);
        FeederRoller.set(.5);
        // double RPM = FeederMotorRPM.getDouble(1000.0);
        // FeederPIClosedLoopController.setSetpoint(RPM,ControlType.kVelocity);
        
    }
    public void stopFeeder(){
        if (!FeederSparkInitialized){
            return;
        }
        FeederBelt.set(0);
        Feeder.set(0);
        FeederRoller.set(0);
        // FeederPIClosedLoopController.setSetpoint(0, ControlType.kVelocity);
    }
    public double getFlyWheelVelocity(){
        if (!FlywheelSparkInitialized){
            return 0;
        }
        return FlywheelEncoder.getVelocity();
    }
   
    public double getMuzzleVelocity(){
        if (!FlywheelSparkInitialized){
            return 0;
        }
        return FlywheelEncoder.getVelocity() * Constants.MUZZLE_VELOCITY_LOSS_FACTOR;
    }

    /**
     * Returns the lead SparkFlex motor for use by SysId characterization.
     * The SysId subsystem drives this motor with raw voltage; followers follow automatically.
     */
    public SparkFlex getMainFlywheelMotor() {
        return MainFlywheelMotor;
    }

}
