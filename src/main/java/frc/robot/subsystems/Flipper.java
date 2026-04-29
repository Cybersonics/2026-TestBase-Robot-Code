// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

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
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardLayout;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInLayouts;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.networktables.GenericEntry;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;


import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import frc.robot.Constants;

public class Flipper extends SubsystemBase {
  /** Creates a new Flipper. */

    private SparkMaxConfig FlipperConfig;
    private SparkMax Flipper;
    private boolean FlipperSparkInitialized = true;
  
    public Flipper() {

             // Flipper lead config
        FlipperConfig = new SparkMaxConfig();
        FlipperConfig.idleMode(IdleMode.kBrake);
        FlipperConfig.openLoopRampRate(Constants.FLIPPER_RAMP_RATE);
        FlipperConfig.smartCurrentLimit(Constants.FLIPPER_CURRENT_LIMIT);
        FlipperConfig.inverted(true);
        FlipperConfig.encoder.velocityConversionFactor(1);

        // Absolute encoder — on the output shaft, reads arm position directly.
        // Used ONLY to seed the relative encoder on startup.
       // FlipperConfig.absoluteEncoder.positionConversionFactor(360);
        
        //intakePickupConfig.absoluteEncoder.positionConversionFactor(Constants.INTAKE_ARM_ENCODER_POS_FACTOR);
        //FlipperConfig.absoluteEncoder.velocityConversionFactor(Constants.INTAKE_ARM_ENCODER_VEL_FACTOR);
        FlipperConfig.absoluteEncoder.inverted(false);
        FlipperConfig.absoluteEncoder.zeroCentered(true);
        

        // Instantiate flipper motor
        try {
            Flipper = new SparkMax(Constants.FlipperCANID, MotorType.kBrushless);
            Flipper.configure(FlipperConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        } catch (Exception e) {
            System.out.println("Flipper Motor Failed to Initialize");
            e.printStackTrace();
            FlipperSparkInitialized = false;
        }

    }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }


  //FORWARD ON THE MOTOR IS TOWARDS THE INTAKE
      public void liftFlipper(){
        if (!FlipperSparkInitialized){
            return;
        }
        Flipper.set(Constants.FLIPPER_LIFT_DUTY_CYCLE);
    }
    public void lowerFlipper(){
        if (!FlipperSparkInitialized){
            return;
        }
        Flipper.set(Constants.FLIPPER_LOWER_DUTY_CYCLE);
    }

       public void stopFlipperMotor(){
        if (!FlipperSparkInitialized){
            return;
        }
        Flipper.stopMotor();
    }
}
