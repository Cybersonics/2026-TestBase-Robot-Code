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
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardLayout;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInLayouts;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.networktables.GenericEntry;


import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import frc.robot.Constants;

public class IntakeMotor extends SubsystemBase {
    private SparkFlex Intake;
    private SparkFlexConfig intakeConfig;
    private RelativeEncoder intakeEncoder;
    
    private SparkFlex IntakeFollower;
    private SparkFlexConfig intakeFollowerConfig;

    private SparkFlex IntakePickup;
    private SparkFlexConfig intakePickupConfig;
    private AbsoluteEncoder intakePickupAbsEncoder;
    private RelativeEncoder intakePickupRelEncoder;
    private boolean IntakeSparkInitialized = true;

    private ShuffleboardTab compTab = Shuffleboard.getTab("Competition");
    private ShuffleboardLayout intakeLayout = compTab.getLayout("Intake", BuiltInLayouts.kList);
    private GenericEntry IntakeEncoderPosition = intakeLayout.add("Arm Position", 0).getEntry();
    public IntakeMotor(){

        /****************************************************************
         * Intake Roller Motors (SparkFlex lead + follower)
         *****************************************************************/

        // Lead intake config
        intakeConfig = new SparkFlexConfig();
        intakeConfig.idleMode(IdleMode.kCoast);
        intakeConfig.openLoopRampRate(Constants.INTAKE_ROLLER_RAMP_RATE);
        intakeConfig.smartCurrentLimit(Constants.INTAKE_ROLLER_CURRENT_LIMIT);
        intakeConfig.inverted(false);
        intakeConfig.encoder.velocityConversionFactor(1);
        intakeConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        intakeConfig.closedLoop.pid(Constants.INTAKE_ROLLER_PID_P, Constants.INTAKE_ROLLER_PID_I, Constants.INTAKE_ROLLER_PID_D);
        intakeConfig.closedLoop.outputRange(-1, 1);

        intakeFollowerConfig = new SparkFlexConfig();
        intakeFollowerConfig.idleMode(IdleMode.kCoast);
        intakeFollowerConfig.openLoopRampRate(Constants.INTAKE_ROLLER_RAMP_RATE);
        intakeFollowerConfig.smartCurrentLimit(Constants.INTAKE_ROLLER_CURRENT_LIMIT);
        intakeFollowerConfig.inverted(false);
        intakeFollowerConfig.encoder.velocityConversionFactor(1);
        intakeFollowerConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        intakeFollowerConfig.closedLoop.pid(Constants.INTAKE_ROLLER_PID_P, Constants.INTAKE_ROLLER_PID_I, Constants.INTAKE_ROLLER_PID_D);
        intakeFollowerConfig.closedLoop.outputRange(-1, 1);
        intakeFollowerConfig = new SparkFlexConfig();
        intakeFollowerConfig.idleMode(IdleMode.kCoast);
        intakeFollowerConfig.openLoopRampRate(Constants.INTAKE_ROLLER_RAMP_RATE);
        intakeFollowerConfig.smartCurrentLimit(Constants.INTAKE_ROLLER_CURRENT_LIMIT);
        intakeFollowerConfig.inverted(true);
        intakeFollowerConfig.encoder.velocityConversionFactor(1);
        intakeFollowerConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        intakeFollowerConfig.closedLoop.pid(Constants.INTAKE_ROLLER_PID_P, Constants.INTAKE_ROLLER_PID_I, Constants.INTAKE_ROLLER_PID_D);
        intakeFollowerConfig.closedLoop.outputRange(-1, 1);

        // Follower config
        
        // intakeFollowerConfig.follow(Constants.IntakeCANID, true);

        // Instantiate intake motors
        Intake = new SparkFlex(Constants.IntakeCANID, MotorType.kBrushless);
        IntakeFollower = new SparkFlex(Constants.IntakeFollowerCANID, MotorType.kBrushless);
        

        // Apply configs
        Intake.configure(intakeConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        IntakeFollower.configure(intakeFollowerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        // Intake encoder
        intakeEncoder = Intake.getEncoder();

        /****************************************************************
         * Intake Pickup Arm Motor (SparkFlex + absolute encoder)
         *****************************************************************/

        // Pickup arm config
        intakePickupConfig = new SparkFlexConfig();
        intakePickupConfig.idleMode(IdleMode.kCoast);
        intakePickupConfig.openLoopRampRate(Constants.INTAKE_ARM_RAMP_RATE);
        intakePickupConfig.smartCurrentLimit(Constants.INTAKE_ARM_CURRENT_LIMIT);
        intakePickupConfig.inverted(true);
        intakePickupConfig.closedLoop.feedbackSensor(FeedbackSensor.kAbsoluteEncoder);

        // Absolute encoder — on the output shaft, reads arm position directly.
        // Used ONLY to seed the relative encoder on startup.
        intakePickupConfig.absoluteEncoder.positionConversionFactor(360);
        
        //intakePickupConfig.absoluteEncoder.positionConversionFactor(Constants.INTAKE_ARM_ENCODER_POS_FACTOR);
        intakePickupConfig.absoluteEncoder.velocityConversionFactor(Constants.INTAKE_ARM_ENCODER_VEL_FACTOR);
        intakePickupConfig.absoluteEncoder.inverted(false);
        intakePickupConfig.absoluteEncoder.zeroCentered(true);
        
        // Relative (internal) encoder — doesn't wrap, safe for soft limits.
        // Conversion factors: motor rotations → output degrees.
        // TODO: Uncomment?
        // intakePickupConfig.encoder.positionConversionFactor(Constants.INTAKE_ARM_REL_POS_FACTOR);
        // intakePickupConfig.encoder.velocityConversionFactor(Constants.INTAKE_ARM_REL_VEL_FACTOR);
        // intakePickupConfig.encoder.setPosition(intakePickupConfig.absoluteEncoder.getPosition());
        // Soft limits use the primary (relative) encoder so they never see a wrap.
        intakePickupConfig.softLimit
            .forwardSoftLimitEnabled(true)
            .forwardSoftLimit(15)
            // .forwardSoftLimit(Constants.INTAKE_ARM_MAX_DEG)
            .reverseSoftLimitEnabled(true)
            .reverseSoftLimit(-148);
            // .reverseSoftLimit(Constants.INTAKE_ARM_MIN_DEG);

        // Instantiate pickup motor
        try {
            IntakePickup = new SparkFlex(Constants.IntakePickupCANID, MotorType.kBrushless);
        } catch (Exception e) {
            System.out.println("Intake Pickup Motor Failed to Initialize");
            e.printStackTrace();
        }
 
        // Apply config & get encoders well
        IntakePickup.configure(intakePickupConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        intakePickupAbsEncoder = IntakePickup.getAbsoluteEncoder();
        intakePickupRelEncoder = IntakePickup.getEncoder();

        // Seed the relative encoder from the absolute encoder so the
        // relative encoder starts at the true arm position.  From here on
        // the relative encoder tracks continuously (no wrap), which keeps
        // the soft limits happy.
        System.out.println("\n\nseeding intake relative with " + intakePickupAbsEncoder.getPosition());
        intakePickupRelEncoder.setPosition(intakePickupAbsEncoder.getPosition());

        /****************************************************************
         * Shuffleboard Telemetry
         *****************************************************************/
        intakeLayout.addDouble("Roller RPM", () -> intakeEncoder.getVelocity());
    }    
    
    public void setIntakeSpeed(){
        if (!IntakeSparkInitialized){
            return;
        }
        // System.out.println("Intake Speed Set");
        Intake.set(Constants.INTAKE_ROLLER_DUTY_CYCLE);
        IntakeFollower.set(Constants.INTAKE_ROLLER_DUTY_CYCLE);
        
    }
    public void setIntakeSpeed_reverse(){
        if (!IntakeSparkInitialized){
            return;
        }
        // System.out.println("Intake Speed Set");
        Intake.set(-Constants.INTAKE_ROLLER_DUTY_CYCLE);
        IntakeFollower.set(-Constants.INTAKE_ROLLER_DUTY_CYCLE);
        
    }
    public void stopIntake(){
        if (!IntakeSparkInitialized){
            return;
        }
        // System.out.println("Intake Stopped");
        Intake.set(0.0);
        IntakeFollower.set(0.0);
    }
    public void liftIntake(){
        if (!IntakeSparkInitialized){
            return;
        }
        IntakePickup.set(-Constants.INTAKE_ARM_LIFT_DUTY_CYCLE);
    }
    public void lowerIntake(){
        if (!IntakeSparkInitialized){
            return;
        }
        IntakePickup.set(-Constants.INTAKE_ARM_LOWER_DUTY_CYCLE);
    }
    public void liftIntakeSlow(){
        if (!IntakeSparkInitialized){
            return;
        }
        IntakePickup.set(-Constants.INTAKE_ARM_LIFT_DUTY_CYCLE * 0.4);
    }
    public void stopRaiseMotor(){
        if (!IntakeSparkInitialized){
            return;
        }
        IntakePickup.set(0);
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
        return intakePickupAbsEncoder;
    }

    /**
     * Returns the IntakePickup relative encoder (seeded from absolute).
     * Use this for position tracking and soft-limit feedback.
     */
    public RelativeEncoder getIntakePickupRelEncoder() {
        return intakePickupRelEncoder;
    }

    /****************************************************************
     * CAN device accessors for health monitoring
     *****************************************************************/
    public SparkFlex getIntakeLeadMotor()     { return Intake; }
    public SparkFlex getIntakeFollowerMotor()  { return IntakeFollower; }

    
    @Override
    public void periodic() {
        // This method will be called once per scheduler run
        // IntakeEncoderPosition.setDouble(getIntakePickupEncoder().getPosition());
    }

}
