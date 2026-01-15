package frc.robot.subsystems.ultilities;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.config.SparkMaxConfig;



import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class test_motors {
    private final int IntakeCANID = 25;
    private SparkMax Intake;
    private SparkMaxConfig intakeConfig;
    private RelativeEncoder intakeEncoder;
    private final SparkClosedLoopController intakePIClosedLoopController;

    public test_motors(){
        Intake = new SparkMax(IntakeCANID, MotorType.kBrushless);
        intakeConfig = new SparkMaxConfig();
        intakeConfig.openLoopRampRate(0.5);
        intakeConfig.idleMode(IdleMode.kCoast);
        intakeConfig.smartCurrentLimit(55);
        intakeConfig.encoder.velocityConversionFactor(1);
        intakeConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        intakeConfig.closedLoop.pid(5,0,0);
        intakeConfig.closedLoop.outputRange(0, 1);

        Intake.configure(intakeConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        intakeEncoder = Intake.getEncoder();
        intakePIClosedLoopController = Intake.getClosedLoopController();
        SmartDashboard.putNumber("Intake RPM", 0);
    }    
    
    public void setIntakeSpeed(){
        double RPM = SmartDashboard.getNumber("Intake RPM", 0);
        intakePIClosedLoopController.setSetpoint(RPM,ControlType.kVelocity);
        SmartDashboard.putNumber("Intake RPM Actual", intakeEncoder.getVelocity());
    }
    public void stopIntake(){
        intakePIClosedLoopController.setSetpoint(0, ControlType.kVelocity);
    }
}
