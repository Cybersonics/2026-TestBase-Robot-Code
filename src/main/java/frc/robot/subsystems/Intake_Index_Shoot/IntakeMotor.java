package frc.robot.subsystems.Intake_Index_Shoot;

import com.revrobotics.spark.SparkLowLevel.MotorType;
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

import frc.robot.Constants;
import frc.robot.Constants.VortexMotorConstants;

public class IntakeMotor {
    private final int IntakeCANID = Constants.INTAKE_CAN_ID;
    private SparkMax Intake;
    private SparkMaxConfig intakeConfig;
    private RelativeEncoder intakeEncoder;
    private final SparkClosedLoopController intakePIClosedLoopController;
    private boolean IntakeSparkInitialized = true;

    private ShuffleboardTab tab = Shuffleboard.getTab("Test Motors");
    private GenericEntry IntakeMotorRPM = tab.add("IntakeRPM" , 1000).getEntry();
    public IntakeMotor(){
        
        try{
            Intake = new SparkMax(IntakeCANID, MotorType.kBrushless);
        } catch (Exception e){
            System.out.println("Intake Motor Failed to Initialize");
            e.printStackTrace();
            IntakeSparkInitialized = false;
        }
        intakeConfig = new SparkMaxConfig();
        intakeConfig.openLoopRampRate(0.5);
        intakeConfig.idleMode(IdleMode.kCoast);
        intakeConfig.smartCurrentLimit(55);
        intakeConfig.encoder.velocityConversionFactor(1);
        intakeConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        intakeConfig.closedLoop.pid(5/VortexMotorConstants.kFreeSpeedRpm,0,0);
        intakeConfig.closedLoop.outputRange(-1, 1);

        Intake.configure(intakeConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        intakeEncoder = Intake.getEncoder();
        intakePIClosedLoopController = Intake.getClosedLoopController();
        tab.addDouble("Intake RPM Actual",()-> intakeEncoder.getVelocity());

    }    
    
    public void setIntakeSpeed(){
        if (!IntakeSparkInitialized){
            return;
        }
        double RPM = IntakeMotorRPM.getDouble(1000.0);
        intakePIClosedLoopController.setSetpoint(RPM,ControlType.kVelocity);
        
    }
    public void stopIntake(){
        if (!IntakeSparkInitialized){
            return;
        }
        intakePIClosedLoopController.setSetpoint(0, ControlType.kVelocity);
    }
}
