package frc.robot.subsystems.Intake_Index_Shoot;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import frc.robot.Constants;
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
    private GenericEntry ShooterMotorRPM = tab.add("ShooterRPM" , 4000).getEntry();
    private GenericEntry FeederMotorRPM = tab.add("FeederRPM" , 1000).getEntry();

    public shooterMotors(){
        
        // Flywheel setup
        MainFlywheelConfig = new SparkFlexConfig();
        MainFlywheelConfig.openLoopRampRate(0.5);
        MainFlywheelConfig.idleMode(IdleMode.kCoast);
        MainFlywheelConfig.smartCurrentLimit(55);
        MainFlywheelConfig.encoder.velocityConversionFactor(1);
        MainFlywheelConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        MainFlywheelConfig.closedLoop.pid(3/VortexMotorConstants.kFreeSpeedRpm,0,0);
        MainFlywheelConfig.closedLoop.feedForward.sv(.5,60/5000);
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

        tab.addDouble("Flywheel RPM Actual", ()-> FlywheelEncoder.getVelocity());
        tab.addDouble("Feeder RPM Actual", ()-> FeederEncoder.getVelocity());
    }    
    
    public void setFlywheelSpeed(){
        if (!FlywheelSparkInitialized){
            return;
        }
        double RPM = ShooterMotorRPM.getDouble(4000.0);
        FlywheelPIClosedLoopController.setSetpoint(RPM,ControlType.kVelocity);
        
    }
    public void stopFlywheel(){
        if (!FlywheelSparkInitialized){
            return;
        }
        MainFlywheelMotor.set(0);
        // FlywheelPIClosedLoopController.setSetpoint(0, ControlType.kVelocity);
    }
    public void toggleFlywheel(){
        if (!FlywheelSparkInitialized){
            return;
        }
        MainFlywheelMotor.set(.85);
        // if(Math.abs(MainFlywheelMotor.get()) > 0.1){
        //     FlywheelPIClosedLoopController.setSetpoint(0, ControlType.kVelocity);
        // }else{
        //     double RPM = ShooterMotorRPM.getDouble(1000.0);
        //     FlywheelPIClosedLoopController.setSetpoint(RPM, ControlType.kVelocity);
        // }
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
}
