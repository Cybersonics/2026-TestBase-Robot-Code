package frc.robot.subsystems.Intake_Index_Shoot;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.config.SparkFlexConfig;

import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.networktables.GenericEntry;


import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import frc.robot.Constants;
import frc.robot.Constants.VortexMotorConstants;

public class IntakeMotor extends SubsystemBase {
    private SparkFlex Intake;
    private SparkFlexConfig intakeConfig;
    private RelativeEncoder intakeEncoder;
    private final SparkClosedLoopController intakePIClosedLoopController;
    
    private SparkFlex IntakeFollower;
    private SparkFlexConfig intakeFollowerConfig;

    private SparkFlex IntakePickup;
    private SparkFlexConfig intakePickupConfig;
    private AbsoluteEncoder intakePickupEncoder;
    private final SparkClosedLoopController intakePickupPIClosedLoopController;
    private boolean IntakeSparkInitialized = true;

    private ShuffleboardTab tab = Shuffleboard.getTab("Test Motors");
    private GenericEntry IntakeMotorRPM = tab.add("IntakeRPM" , 1000).getEntry();
    private GenericEntry IntakeEncoderPosition = tab.add("Intake Encoder Position", 0).getEntry();
    public IntakeMotor(){
        
        try{
            Intake = new SparkFlex(Constants.IntakeCANID, MotorType.kBrushless);
            IntakeFollower = new SparkFlex(Constants.IntakeFollowerCANID, MotorType.kBrushless);
        } catch (Exception e){
            System.out.println("Intake Motor Failed to Initialize");
            e.printStackTrace();
            IntakeSparkInitialized = false;
        }
        try{
            IntakePickup = new SparkFlex(Constants.IntakePickupCANID, MotorType.kBrushless);
        } catch (Exception e){
            System.out.println("Intake Pickup Motor Failed to Initialize");
            e.printStackTrace();
        }
        intakeConfig = new SparkFlexConfig();
        intakeConfig.openLoopRampRate(0.5);
        intakeConfig.idleMode(IdleMode.kCoast);
        intakeConfig.smartCurrentLimit(55);
        intakeConfig.inverted(true);
        intakeConfig.encoder.velocityConversionFactor(1);
        intakeConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        intakeConfig.closedLoop.pid(5/VortexMotorConstants.kFreeSpeedRpm,0,0);
        intakeConfig.closedLoop.outputRange(-1, 1);

        Intake.configure(intakeConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        intakeFollowerConfig = new SparkFlexConfig();
        intakeFollowerConfig.idleMode(IdleMode.kCoast);
        intakeFollowerConfig.follow(Constants.IntakeCANID,true);
        IntakeFollower.configure(intakeFollowerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);


        intakeEncoder = Intake.getEncoder();
        intakePIClosedLoopController = Intake.getClosedLoopController();
        tab.addDouble("Intake RPM Actual",()-> intakeEncoder.getVelocity());


        intakePickupConfig = new SparkFlexConfig();
        // intakePickupConfig.openLoopRampRate(.5);
        intakePickupConfig.idleMode(IdleMode.kBrake);
        intakePickupConfig.smartCurrentLimit(45); // TODO: Adjust this to find a safety factor
        // Absolute encoder is on the output shaft — it reads arm position directly.
        // No gear ratio needed. Convert from rotations (0-1) to degrees (0-360).
        intakePickupConfig.absoluteEncoder.positionConversionFactor(360.0/1.6);
        intakePickupConfig.absoluteEncoder.velocityConversionFactor(360.0/1.6/60.0); // rot/m → deg/s
        intakePickupConfig.absoluteEncoder.inverted(true);        
        intakePickupConfig.absoluteEncoder.zeroCentered(true);       
        
        
        intakePickupConfig.closedLoop.pid(.5,0,.8);
        intakePickupConfig.closedLoop.feedForward.sva(.677,1.2,1.53);
        intakePickupConfig.closedLoop.outputRange(-1,1);
        intakePickupConfig.inverted(true);
        // Hardware-enforced soft limits — the SparkFlex will cut motor output
        // if the encoder position goes beyond these values, regardless of what
        // your code commands. Runs on the controller's 1kHz loop.
        intakePickupConfig.softLimit
            .forwardSoftLimitEnabled(true)
            .forwardSoftLimit(Constants.INTAKE_ARM_MAX_DEG)
            .reverseSoftLimitEnabled(true)
            .reverseSoftLimit(Constants.INTAKE_ARM_MIN_DEG);
        IntakePickup.configure(intakePickupConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);


        intakePickupEncoder = IntakePickup.getAbsoluteEncoder();
        intakePickupPIClosedLoopController = IntakePickup.getClosedLoopController();
    }    
    
    public void setIntakeSpeed(){
        if (!IntakeSparkInitialized){
            return;
        }
        Intake.set(0.5);
        
    }
    public void stopIntake(){
        if (!IntakeSparkInitialized){
            return;
        }
        Intake.set(0.0);
    }
    // TODO: DANGER DANGER We need to tune these and set the zero on the absolute encoder before use. make sure direction is correct
    public void liftIntake(){
        if (!IntakeSparkInitialized){
            return;
        }
        intakePickupPIClosedLoopController.setSetpoint(60, ControlType.kPosition); // theoretically move the arm in terms of degrees
    }
    public void lowerIntake(){
        if (!IntakeSparkInitialized){
            return;
        }
        intakePickupPIClosedLoopController.setSetpoint(30, ControlType.kPosition);
    }

    public double getIntakePosition() {
        return intakeEncoder.getPosition();
    }

    /**
     * Returns the IntakePickup SparkFlex motor for use by SysId characterization.
     * SysId drives this motor with raw voltage to measure plant dynamics.
     */
    public SparkFlex getIntakePickupMotor() {
        return IntakePickup;
    }

    /**
     * Returns the IntakePickup absolute encoder for use by SysId characterization.
     * SysId reads position and velocity to fit the arm model.
     */
    public AbsoluteEncoder getIntakePickupEncoder() {
        return intakePickupEncoder;
    }

    
    @Override
    public void periodic() {
        // This method will be called once per scheduler run
        IntakeEncoderPosition.setDouble(intakePickupEncoder.getPosition());
    }

}
