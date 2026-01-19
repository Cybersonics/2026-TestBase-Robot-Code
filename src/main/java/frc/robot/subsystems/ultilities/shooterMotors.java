package frc.robot.subsystems.ultilities;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import frc.robot.Constants;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.networktables.GenericEntry;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import frc.robot.Constants.VortexMotorConstants;

public class shooterMotors {
    private final int FlywheelCANID = Constants.SHOOTER_FLYWHEEL_CAN_ID;
    private SparkMax Flywheel;
    private SparkMaxConfig FlywheelConfig;
    private RelativeEncoder FlywheelEncoder;
    private final SparkClosedLoopController FlywheelPIClosedLoopController;
    private final int FeederCANID = Constants.SHOOTER_FEEDER_CAN_ID;
    private SparkMax Feeder;
    private SparkMaxConfig FeederConfig;
    private RelativeEncoder FeederEncoder;
    private final SparkClosedLoopController FeederPIClosedLoopController;

    private ShuffleboardTab tab = Shuffleboard.getTab("Test Motors");
    private GenericEntry ShooterMotorRPM = tab.add("ShooterRPM" , 1000).getEntry();
    private GenericEntry FeederMotorRPM = tab.add("FeederRPM" , 1000).getEntry();

    public shooterMotors(){
        // Flywheel setup
        Flywheel = new SparkMax(FlywheelCANID, MotorType.kBrushless);
        FlywheelConfig = new SparkMaxConfig();
        FlywheelConfig.openLoopRampRate(0.5);
        FlywheelConfig.idleMode(IdleMode.kCoast);
        FlywheelConfig.smartCurrentLimit(55);
        FlywheelConfig.encoder.velocityConversionFactor(1);
        FlywheelConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        FlywheelConfig.closedLoop.pid(5/VortexMotorConstants.kFreeSpeedRpm,0,0);
        FlywheelConfig.closedLoop.outputRange(-1, 1);

        Flywheel.configure(FlywheelConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        FlywheelEncoder = Flywheel.getEncoder();
        FlywheelPIClosedLoopController = Flywheel.getClosedLoopController();
        // Feeder setup
        Feeder = new SparkMax(FeederCANID, MotorType.kBrushless);
        FeederConfig = new SparkMaxConfig();
        FeederConfig.openLoopRampRate(0.5);
        FeederConfig.idleMode(IdleMode.kCoast);
        FeederConfig.smartCurrentLimit(55);
        FeederConfig.encoder.velocityConversionFactor(1);
        FeederConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        FeederConfig.closedLoop.pid(5/VortexMotorConstants.kFreeSpeedRpm,0,0);
        FeederConfig.closedLoop.outputRange(-1, 1);

        Feeder.configure(FeederConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        FeederEncoder = Feeder.getEncoder();
        FeederPIClosedLoopController = Feeder.getClosedLoopController();
    }    
    
    public void setFlywheelSpeed(){
        double RPM = ShooterMotorRPM.getDouble(1000.0);
        FlywheelPIClosedLoopController.setSetpoint(RPM,ControlType.kVelocity);
        tab.add("Flywheel RPM Actual", FlywheelEncoder.getVelocity());
    }
    public void stopFlywheel(){
        FlywheelPIClosedLoopController.setSetpoint(0, ControlType.kVelocity);
    }
    public void toggleFlywheel(){
        if(Flywheel.get() > 0){
            FlywheelPIClosedLoopController.setSetpoint(0, ControlType.kVelocity);
        }else{
            double RPM = ShooterMotorRPM.getDouble(1000.0);
            FlywheelPIClosedLoopController.setSetpoint(RPM, ControlType.kVelocity);
            tab.add("Flywheel RPM Actual", FlywheelEncoder.getVelocity());
        }
    }

    public void setFeederSpeed(){
        double RPM = FeederMotorRPM.getDouble(1000.0);
        FeederPIClosedLoopController.setSetpoint(RPM,ControlType.kVelocity);
        
        tab.add("Feeder RPM Actual", FeederEncoder.getVelocity());
    }
    public void stopFeeder(){
        FeederPIClosedLoopController.setSetpoint(0, ControlType.kVelocity);
    }
}
