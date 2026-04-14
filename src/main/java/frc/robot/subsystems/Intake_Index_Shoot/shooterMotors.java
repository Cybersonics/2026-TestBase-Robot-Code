package frc.robot.subsystems.Intake_Index_Shoot;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import frc.robot.Constants;
import frc.robot.subsystems.utilities.LinearServo;

import java.util.function.Supplier;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.Faults;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import java.lang.Math;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardLayout;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInLayouts;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.networktables.GenericEntry;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

public class shooterMotors extends SubsystemBase {
    // Flywheel Motor Group
    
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

    private LinearServo HoodServo;
    private LinearServo HoodServo2;
    private double hoodPosition = 0.2; // Start with hood in middle position (0.0-1.0)
    private double LasthoodPosition = 0.2; // Start with hood in middle position (0.0-1.0)
    private boolean FlywheelSparkInitialized = true;
    private RelativeEncoder FlywheelEncoder;
    private final SparkClosedLoopController FlywheelPIClosedLoopController;
    private boolean FeederSparkInitialized = true;
    private RelativeEncoder FeederEncoder;
    private final SparkClosedLoopController FeederPIClosedLoopController;

    private ShuffleboardTab compTab = Shuffleboard.getTab("Competition");
    private ShuffleboardTab tuningTab = Shuffleboard.getTab("Tuning");
    private ShuffleboardLayout flywheelTuningLayout = tuningTab.getLayout("Flywheel Speed", BuiltInLayouts.kList);
    private GenericEntry BallLaunchMPS = flywheelTuningLayout.add("Ball Launch (mps)" , Constants.DEFAULT_FLYWHEEL_SPEED_MPS).getEntry();
    private GenericEntry ShooterMotorMPS = flywheelTuningLayout.add("Flywheel Setpoint (mps)" , Constants.DEFAULT_FLYWHEEL_SPEED_MPS).getEntry();
    private GenericEntry dashboardPitchSupplier = tuningTab.add("flywheelPitchSupplier" , 0.1).getEntry();
    private GenericEntry dashboardPitchreadout = tuningTab.add("flywheelPitchreadback" , 0.1).getEntry();
    private GenericEntry dashboardPitchSetreadout = tuningTab.add("flywheelPitchSet" , 0.1).getEntry();
    private Supplier<Double> distanceToTargetSupplier = () -> 0.0;
    private Supplier<Double> pitchSupplier = () -> 0.0;
    private Supplier<Double> radialVelocitySupplier = () -> 0.0; // m/s toward target (negative = closing, positive = opening)
    private boolean pitchSupplierExists = false;
    private boolean cameras_paused = false;

    private final InterpolatingDoubleTreeMap ballVelocityToFlywheel = new InterpolatingDoubleTreeMap();
    private final InterpolatingDoubleTreeMap flywheelToBallVelocity = new InterpolatingDoubleTreeMap();

    private static final double HOOD_MAX_POSITION = 50.0; // percent servo travel to max hood position
    private static final double HOOD_MIN_POSITION = 0.0; // percent servo travel to min hood position

   
    public shooterMotors(){
        setupInterpolationMap();

        /****************************************************************
         * Flywheel Motor Group (4x SparkFlex)
         * Motor 1 = lead, Motors 2-4 = followers
         *****************************************************************/

        // Lead flywheel config
        MainFlywheelConfig = new SparkFlexConfig();
        MainFlywheelConfig.idleMode(IdleMode.kCoast);
        MainFlywheelConfig.openLoopRampRate(Constants.FLYWHEEL_RAMP_RATE);
        MainFlywheelConfig.closedLoopRampRate(Constants.FLYWHEEL_RAMP_RATE);
        MainFlywheelConfig.smartCurrentLimit(Constants.FLYWHEEL_CURRENT_LIMIT);
        // MainFlywheelConfig.disableVoltageCompensation();
        MainFlywheelConfig.encoder.velocityConversionFactor(Constants.FLYWHEEL_RPM_TO_MPS_CF);
        MainFlywheelConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        MainFlywheelConfig.closedLoop.feedForward.sva(Constants.FLYWHEEL_SVA_S, Constants.FLYWHEEL_SVA_V, Constants.FLYWHEEL_SVA_A);
        MainFlywheelConfig.closedLoop.pid(Constants.FLYWHEEL_PID_P, Constants.FLYWHEEL_PID_I, Constants.FLYWHEEL_PID_D);
        MainFlywheelConfig.closedLoop.outputRange(-1, 1);

        FlywheelFollowerConfigInverted = new SparkFlexConfig();
        FlywheelFollowerConfigInverted.inverted(true);
        FlywheelFollowerConfigInverted.idleMode(IdleMode.kCoast);
        FlywheelFollowerConfigInverted.openLoopRampRate(Constants.FLYWHEEL_RAMP_RATE);
        FlywheelFollowerConfigInverted.closedLoopRampRate(Constants.FLYWHEEL_RAMP_RATE);
        FlywheelFollowerConfigInverted.smartCurrentLimit(Constants.FLYWHEEL_CURRENT_LIMIT);
        // FlywheelFollowerConfigInverted.disableVoltageCompensation();
        FlywheelFollowerConfigInverted.encoder.velocityConversionFactor(Constants.FLYWHEEL_RPM_TO_MPS_CF);
        FlywheelFollowerConfigInverted.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        FlywheelFollowerConfigInverted.closedLoop.feedForward.sva(Constants.FLYWHEEL_SVA_S, Constants.FLYWHEEL_SVA_V, Constants.FLYWHEEL_SVA_A);
        FlywheelFollowerConfigInverted.closedLoop.pid(Constants.FLYWHEEL_PID_P, Constants.FLYWHEEL_PID_I, Constants.FLYWHEEL_PID_D);
        FlywheelFollowerConfigInverted.closedLoop.outputRange(-1, 1);
        // MainFlywheelConfig.closedLoop.maxMotion
        //     .cruiseVelocity(Constants.FLYWHEEL_MAX_VELOCITY)  // RPM or m/s depending on your conversion factor
        //     .maxAcceleration(Constants.FLYWHEEL_MAX_ACCELERATION)  // RPM/s or m/s² 
        //     .allowedProfileError(Constants.FLYWHEEL_ALLOWED_ERROR);
        // Follower configs (same direction and inverted)
        // FlywheelFollowerConfig = new SparkFlexConfig();
        // FlywheelFollowerConfig.disableVoltageCompensation();
        // FlywheelFollowerConfig.idleMode(IdleMode.kCoast);
        // FlywheelFollowerConfig.smartCurrentLimit(Constants.FLYWHEEL_CURRENT_LIMIT);
        
        // FlywheelFollowerConfigInverted = new SparkFlexConfig();
        // FlywheelFollowerConfigInverted.disableVoltageCompensation();
        // FlywheelFollowerConfigInverted.smartCurrentLimit(Constants.FLYWHEEL_CURRENT_LIMIT);
        // FlywheelFollowerConfigInverted.idleMode(IdleMode.kCoast);

        // Instantiate lead flywheel motor
        try {
            MainFlywheelMotor = new SparkFlex(Constants.SHOOTER_FLYWHEEL_CAN_ID1, MotorType.kBrushless);
            MainFlywheelMotor.configure(MainFlywheelConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        } catch (Exception e) {
            System.out.println("Shooter Flywheel Motor Failed to Initialize");
            e.printStackTrace();
            FlywheelSparkInitialized = false;
        }

        // Finish follower configs now that lead motor exists
        // FlywheelFollowerConfig.follow(MainFlywheelMotor.getDeviceId(), false);
        // FlywheelFollowerConfigInverted.follow(MainFlywheelMotor.getDeviceId(), true);

        // Instantiate flywheel follower motors
        try {
            Flywheel2 = new SparkFlex(Constants.SHOOTER_FLYWHEEL_CAN_ID2, MotorType.kBrushless);
            Flywheel2.configure(MainFlywheelConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        } catch (Exception e) {
            System.out.println("Shooter Flywheel Follower Motor 2 Failed to Initialize");
            e.printStackTrace();
        }
        try {
            Flywheel3 = new SparkFlex(Constants.SHOOTER_FLYWHEEL_CAN_ID3, MotorType.kBrushless);
            Flywheel3.configure(FlywheelFollowerConfigInverted, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        } catch (Exception e) {
            System.out.println("Shooter Flywheel Follower Motor 3 Failed to Initialize");
            e.printStackTrace();
        }
        try {
            Flywheel4 = new SparkFlex(Constants.SHOOTER_FLYWHEEL_CAN_ID4, MotorType.kBrushless);
            Flywheel4.configure(FlywheelFollowerConfigInverted, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        } catch (Exception e) {
            System.out.println("Shooter Flywheel Follower Motor 4 Failed to Initialize");
            e.printStackTrace();
        }

        // Flywheel encoder & closed-loop controller
        FlywheelEncoder = MainFlywheelMotor.getEncoder();
        FlywheelPIClosedLoopController = MainFlywheelMotor.getClosedLoopController();

        /****************************************************************
         * Feeder Motor (SparkMax lead + commented-out follower)
         *****************************************************************/

        // Feeder lead config
        FeederConfig = new SparkMaxConfig();
        FeederConfig.idleMode(IdleMode.kCoast);
        FeederConfig.openLoopRampRate(Constants.FEEDER_RAMP_RATE);
        FeederConfig.smartCurrentLimit(Constants.FEEDER_CURRENT_LIMIT);
        FeederConfig.inverted(true);
        FeederConfig.encoder.velocityConversionFactor(1);
        

        // Feeder follower config (currently unused)
        FeederFollowerConfig = new SparkMaxConfig();
        FeederFollowerConfig.idleMode(IdleMode.kCoast);

        // Instantiate feeder lead motor
        try {
            Feeder = new SparkMax(Constants.SHOOTER_FEEDER_CAN_ID1, MotorType.kBrushless);
            Feeder.configure(FeederConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        } catch (Exception e) {
            System.out.println("Shooter Feeder Motor Failed to Initialize");
            e.printStackTrace();
            FeederSparkInitialized = false;
        }

        // Feeder follower config needs lead device ID
        FeederFollowerConfig.follow(Feeder.getDeviceId(), true);
       

        // Feeder encoder & closed-loop controller
        FeederEncoder = Feeder.getEncoder();
        FeederPIClosedLoopController = Feeder.getClosedLoopController();

        /****************************************************************
         * Feeder Belt & Roller (SparkFlex, open-loop)
         *****************************************************************/

        FeederBeltConfig = new SparkFlexConfig();
        FeederBeltConfig.idleMode(IdleMode.kCoast);
        FeederBeltConfig.openLoopRampRate(Constants.FEEDER_RAMP_RATE);
        FeederBeltConfig.smartCurrentLimit(Constants.FEEDER_CURRENT_LIMIT);

        FeederRollerConfig = new SparkFlexConfig();
        FeederRollerConfig.idleMode(IdleMode.kCoast);
        FeederRollerConfig.openLoopRampRate(Constants.FEEDER_RAMP_RATE);
        FeederRollerConfig.smartCurrentLimit(Constants.FEEDER_CURRENT_LIMIT);

        FeederBelt = new SparkFlex(Constants.SHOOTER_FEEDER_BELT_ID, MotorType.kBrushless);
        FeederBelt.configure(FeederBeltConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        FeederRoller = new SparkFlex(Constants.SHOOTER_FEEDER_ROLLER_ID, MotorType.kBrushless);
        FeederRoller.configure(FeederRollerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        /****************************************************************
         * Hood Servo (PWM)
         *****************************************************************/
        HoodServo = new LinearServo(0,140,50); // Change 0 to your desired PWM port
        


        HoodServo2 = new LinearServo(1,140,50); // Change 1 to your desired PWM port for second servo
                
        HoodServo.setPosition(hoodPosition); 
        HoodServo2.setPosition(hoodPosition);

        /****************************************************************
         * Shuffleboard Telemetry
         *****************************************************************/
        ShuffleboardLayout shooterLayout = compTab.getLayout("Shooter", BuiltInLayouts.kList);
        shooterLayout.addDouble("Flywheel MPS", () -> FlywheelEncoder.getVelocity());
        shooterLayout.addDouble("Feeder RPM", () -> FeederEncoder.getVelocity());
    }    

    private void setupInterpolationMap() {
        for (double[] entry : Constants.BALL_VEL_TO_FLYWHEEL_MAP) {
            ballVelocityToFlywheel.put(entry[0], entry[1]);
        }
        for (double[] entry : Constants.FLYWHEEL_TO_BALL_VEL_MAP) {
            flywheelToBallVelocity.put(entry[0], entry[1]);
        }
    }
    public void setTargetDistanceSupplier(Supplier<Double> distanceToTargetSupplier){
        this.distanceToTargetSupplier = distanceToTargetSupplier;
    }
    public void setRadialVelocitySupplier(Supplier<Double> radialVelocitySupplier){
        this.radialVelocitySupplier = radialVelocitySupplier;
    }   
    public void setFlywheelSpeed(){
        if (!FlywheelSparkInitialized){
            return;
        }
        double MPS;
        if(cameras_paused){
            MPS = ShooterMotorMPS.getDouble(Constants.DEFAULT_FLYWHEEL_SPEED_MPS);
        }else{
            MPS = getOptimalFlywheelSpeed();
        }
        FlywheelPIClosedLoopController.setSetpoint(MPS,ControlType.kVelocity);
        Flywheel2.getClosedLoopController().setSetpoint(MPS,ControlType.kVelocity);
        Flywheel3.getClosedLoopController().setSetpoint(MPS,ControlType.kVelocity);
        Flywheel4.getClosedLoopController().setSetpoint(MPS,ControlType.kVelocity);
        
    }
    public void setFlywheelSpeed14_5(){
        ShooterMotorMPS.setDouble(Constants.DEFAULT_FLYWHEEL_SPEED_MPS);
        FlywheelPIClosedLoopController.setSetpoint(Constants.DEFAULT_FLYWHEEL_SPEED_MPS,ControlType.kVelocity);
        Flywheel2.getClosedLoopController().setSetpoint(Constants.DEFAULT_FLYWHEEL_SPEED_MPS,ControlType.kVelocity);
        Flywheel3.getClosedLoopController().setSetpoint(Constants.DEFAULT_FLYWHEEL_SPEED_MPS,ControlType.kVelocity);
        Flywheel4.getClosedLoopController().setSetpoint(Constants.DEFAULT_FLYWHEEL_SPEED_MPS,ControlType.kVelocity);
        
    }

    // For testing: set flywheel speed directly from Shuffleboard without calculating optimal speed from distance
    public void setDefaultFlywheelSpeedValue(){
    ShooterMotorMPS.setDouble(Constants.DEFAULT_FLYWHEEL_SPEED_MPS);
    }

    public void setFlywheelSpeedLobbing(){
        ShooterMotorMPS.setDouble(Constants.LOBBING_FLYWHEEL_SPEED_MPS);
        FlywheelPIClosedLoopController.setSetpoint(Constants.LOBBING_FLYWHEEL_SPEED_MPS,ControlType.kVelocity);
        Flywheel2.getClosedLoopController().setSetpoint(Constants.LOBBING_FLYWHEEL_SPEED_MPS,ControlType.kVelocity);
        Flywheel3.getClosedLoopController().setSetpoint(Constants.LOBBING_FLYWHEEL_SPEED_MPS,ControlType.kVelocity);
        Flywheel4.getClosedLoopController().setSetpoint(Constants.LOBBING_FLYWHEEL_SPEED_MPS,ControlType.kVelocity);
        
    }

    public void stopFlywheel(){
        if (!FlywheelSparkInitialized){
            return;
        }
        MainFlywheelMotor.stopMotor();
        Flywheel2.stopMotor();
        Flywheel3.stopMotor();
        Flywheel4.stopMotor();

        // FlywheelPIClosedLoopController.setSetpoint(0, ControlType.kVelocity);
    }

    public void setFeederSpeed(){
        if (!FeederSparkInitialized){
            return;
        }
        Feeder.set(Constants.FEEDER_DUTY_CYCLE);
        FeederBelt.set(Constants.FEEDER_BELT_DUTY_CYCLE);
        FeederRoller.set(Constants.FEEDER_ROLLER_DUTY_CYCLE);
        // double RPM = FeederMotorRPM.getDouble(1000.0);
        // FeederPIClosedLoopController.setSetpoint(RPM,ControlType.kVelocity);
        
    }
    public void setFeederSpeed_reverse(){
        if (!FeederSparkInitialized){
            return;
        }
        Feeder.set(-Constants.FEEDER_DUTY_CYCLE);
        FeederBelt.set(-Constants.FEEDER_BELT_DUTY_CYCLE);
        FeederRoller.set(-Constants.FEEDER_ROLLER_DUTY_CYCLE);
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
    public double getOptimalMuzzleVelocity(){
        double distance = distanceToTargetSupplier.get();
        double height = Constants.HopperPose.getZ();
        double g = 9.8-Constants.MAGNUS_EFFECT_ACCEL;
        double OptimalBallSpeed = 0.3+(distance)*Math.sqrt(g/(Math.sqrt(Math.pow(distance,2) + Math.pow(height,2)) - height));

        // Radial velocity compensation: if the robot is moving away from the target
        // (positive radialVelocity), add speed; if closing, subtract.
        // This keeps the ball's ground-frame velocity consistent with the static solution.
        // double radialVel = radialVelocitySupplier.get(); // m/s, positive = opening distance
        // OptimalBallSpeed += radialVel * Constants.RADIAL_VELOCITY_SCALE;

        BallLaunchMPS.setDouble(OptimalBallSpeed);
        return OptimalBallSpeed;
    }
    public double getOptimalFlywheelSpeed(){
        double OptimalBallSpeed = getOptimalMuzzleVelocity();
        double OptimalFlywheelSpeed = ballVelocityToFlywheel.get(OptimalBallSpeed);
        ShooterMotorMPS.setDouble(OptimalFlywheelSpeed);
        return OptimalFlywheelSpeed;
    }
    public double getMuzzleVelocity(){
        if (RobotBase.isSimulation()){
            double OptimalFlywheelSpeed = getOptimalFlywheelSpeed();
            return getOptimalMuzzleVelocity();
        }
        if (!FlywheelSparkInitialized){
            return 0;
        }
        return flywheelToBallVelocity.get(FlywheelEncoder.getVelocity());
    }

    /**
     * Returns the lead SparkFlex motor for us`e by SysId characterization.
     * The SysId subsystem drives this motor with raw voltage; followers follow automatically.
     */
    public SparkFlex getMainFlywheelMotor() {
        return MainFlywheelMotor;
    }

    /****************************************************************
     * CAN device accessors for health monitoring.
     * Each method returns the SparkBase reference so the
     * CANHealthMonitor can poll faults without needing to know
     * the internal wiring of this subsystem.
     *****************************************************************/
    public SparkFlex getFlywheelMotor2() { return Flywheel2; }
    public SparkFlex getFlywheelMotor3() { return Flywheel3; }
    public SparkFlex getFlywheelMotor4() { return Flywheel4; }
    public SparkMax  getFeederMotor()    { return Feeder; }
    public SparkFlex getFeederBelt()     { return FeederBelt; }
    public SparkFlex getFeederRoller()   { return FeederRoller; }

    public void setPitchSupplier(Supplier<Double> pitchSupplier){
        this.pitchSupplier = pitchSupplier;
        pitchSupplierExists = true;
    }
    public void raiseLinearActuator(){

    }
    public void lowerLinearActuator(){

    }
    
    /**
     * Set the hood servo position (0.0 to 1.0)
     * 0.0 = fully retracted (lower hood)
     * 1.0 = fully extended (raise hood)
     * @param position servo position from 0.0 to 1.0
     */
    public void setHoodPosition(double position) {
        
        hoodPosition = position;
    }
    
    /**
     * Raise the hood (set servo to maximum position)
     */
    public void raiseHood() {
        hoodPosition += 0.1; // Adjust this value to control how much the hood moves when raising
        if (hoodPosition > 30) {
            hoodPosition = 30; // Ensure hood position does not exceed 30
        }
        HoodServo.setPosition(hoodPosition);
        HoodServo2.setPosition(hoodPosition); //
    }
    
    /**
     * Lower the hood (set servo to minimum position)
     */
    public void lowerHood() {
        hoodPosition -= 0.001; // Adjust this value to control how much the hood moves when lowering
        if (hoodPosition < 0.0) {
            hoodPosition = 0.0; // Ensure hood position does not go below 0.0
        }
        HoodServo.setPosition(hoodPosition);
        HoodServo2.setPosition(hoodPosition); //
    }
    
    /**
     * Get the current hood servo position
     * @return position from 0.0 to 1.0
     */
    public double getHoodPosition() {
        if (HoodServo != null) {
            return HoodServo.getPosition();
        }
        return 0.0;
    }
    public void setCameraUpdatesPaused(boolean paused){
        // If there were camera updates in this subsystem, we would pause them here
        this.cameras_paused = paused;
        if(cameras_paused){
            ShooterMotorMPS.setDouble(Constants.DEFAULT_FLYWHEEL_SPEED_MPS);
            hoodPosition = 30;
            HoodServo.setPosition(hoodPosition);
            HoodServo2.setPosition(hoodPosition);
        }
    }
    
    @Override
    public void periodic() {
                // double pitch = 0;
        // if (pitchSupplierExists) {
        //     pitch = pitchSupplier.get();
        // }else{
        //     pitch = dashboardPitchSupplier.getDouble(0);
        // }
        // if(hoodPosition != LasthoodPosition){
        // // set fingers to the correct pitch, will need another nonlinear interpolation map
        // // This method will be called once per scheduler run
        //     // HoodServo.set(hoodPosition);
        //     // HoodServo2.set(hoodPosition); // Second servo follows the first
        // }
        // HoodServo.updateCurPos();
        // HoodServo2.updateCurPos();
        // dashboardPitchreadout.setDouble(HoodServo.getPosition());
        // dashboardPitchSetreadout.setDouble(hoodPosition);
        // LasthoodPosition = hoodPosition;

        // checkMotorFaults(MainFlywheelMotor, "Flywheel Motor 1");
        // checkMotorFaults(Flywheel2, "Flywheel Motor 2");
        // checkMotorFaults(Flywheel3, "Flywheel Motor 3");
        // checkMotorFaults(Flywheel4, "Flywheel Motor 4");
    }

    private void checkMotorFaults(SparkFlex motor, String motorName) {
        var faults = motor.getWarnings();
        StringBuilder faultString = new StringBuilder();
        if (faults.brownout) faultString.append("Brownout ");
        if (faults.other) faultString.append("Other ");
        if (faults.overcurrent) faultString.append("OverCurrent ");
        var stickyFaults = motor.getStickyFaults();
        if (stickyFaults.gateDriver) faultString.append("GateDriver ");
        if (stickyFaults.temperature) faultString.append("OverTemp ");
        
        if (faultString.length() > 0) {
            System.out.println(motorName + " \t\tSticky Faults: " + faultString.toString().trim());
            motor.clearFaults();
        }
    }
}
