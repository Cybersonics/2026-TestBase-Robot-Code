package frc.robot.subsystems.Intake_Index_Shoot;

import static edu.wpi.first.units.Units.*;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkFlex;

import edu.wpi.first.units.measure.MutAngularVelocity;
import edu.wpi.first.units.measure.MutLinearVelocity;
import edu.wpi.first.units.measure.MutVoltage;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

/**
 * SysId characterization wrapper for the shooter flywheel.
 * 
 * This subsystem exists solely for running WPILib SysIdRoutine tests on the
 * flywheel motor group. It drives the main SparkFlex with raw voltage and logs
 * the applied voltage + encoder velocity so the SysId tool can fit a plant model.
 * 
 * WHAT THIS GIVES YOU:
 * --------------------
 * After running all 4 routines (quasistatic forward/reverse, dynamic forward/reverse)
 * and loading the resulting WPILOG into the SysId tool, you get:
 * 
 *   kS  (static friction voltage)  — volts needed to overcome stiction
 *   kV  (velocity feedforward)     — volts per (rad/s) or (m/s) at steady state
 *   kA  (acceleration feedforward) — volts per (rad/s²) for transient response
 * 
 * These map directly into the SparkFlex closed-loop config:
 *   • kS → closedLoop.feedForward.s(kS)          (or manual offset)
 *   • kV → closedLoop.feedForward.v(kV)           (replaces your current guess)
 *   • kA → closedLoop.feedForward.a(kA)           (optional, improves transient)
 *   • The SysId tool also recommends PID gains for the feedback controller.
 * 
 * HOW TO USE:
 * -----------
 *   1. Bind the 4 commands to buttons (see RobotContainer.configureSysIdBindings)
 *   2. Put robot on blocks / wheels off ground so flywheel spins freely
 *   3. Enable teleop, run each routine one at a time:
 *        - Quasistatic Forward  (slow ramp up)
 *        - Quasistatic Reverse  (slow ramp down)
 *        - Dynamic Forward      (step voltage up)
 *        - Dynamic Reverse      (step voltage down)
 *   4. Disable between each test (the routine auto-stops on disable)
 *   5. Pull the WPILOG file from the roboRIO: /home/lvuser/logs/
 *   6. Open in WPILib SysId tool → load log → select "flywheel" mechanism
 *   7. Read off kS, kV, kA and recommended P gain
 *   8. Plug values into shooterMotors SparkFlex config
 * 
 * NOTES:
 * ------
 *   • Only the MAIN flywheel motor is driven; followers follow automatically.
 *   • Encoder velocity is read in the native units set by your velocityConversionFactor
 *     (currently m/s via FLYWHEEL_RPM_TO_MPS_CF). The SysId tool handles unit conversion.
 *   • The ramp rate and step voltage are configurable via the SysIdRoutine.Config.
 *   • Do NOT run this during competition — the configureSysIdBindings method
 *     already guards against FMS-attached operation.
 */
public class FlywheelSysId extends SubsystemBase {

    private final SparkFlex mainMotor;
    private final RelativeEncoder encoder;

    // Mutable measurement holders to avoid per-cycle allocation
    private final MutVoltage appliedVoltage = Volts.mutable(0);
    private final MutLinearVelocity flywheelVelocity = MetersPerSecond.mutable(0);

    private final SysIdRoutine sysIdRoutine;

    /**
     * @param mainFlywheelMotor The lead SparkFlex that the followers are already following.
     *                          Voltage commands to this motor propagate to all followers.
     */
    public FlywheelSysId(SparkFlex mainFlywheelMotor) {
        this.mainMotor = mainFlywheelMotor;
        this.encoder = mainMotor.getEncoder();

        sysIdRoutine = new SysIdRoutine(
            // Config: ramp rate for quasistatic, step voltage for dynamic, timeout
            new SysIdRoutine.Config(
                Volts.per(Seconds).of(1.0),   // Quasistatic ramp: 1 V/s (slow enough for steady-state)
                Volts.of(7.0),                  // Dynamic step voltage: 7V step (adjust if too aggressive)
                Seconds.of(10.0)                // Timeout: 10 seconds max per test
            ),
            new SysIdRoutine.Mechanism(
                // Drive function: apply raw voltage to the motor
                voltage -> mainMotor.setVoltage(voltage.in(Volts)),
                // Log function: record applied voltage and encoder velocity
                this::logMotorState,
                this,                           // This subsystem (for command requirements)
                "flywheel"                      // Mechanism name in the log file
            )
        );
    }

    /**
     * Logs motor state for SysId analysis.
     * Called every cycle during a SysId routine.
     */
    private void logMotorState(SysIdRoutineLog log) {
        // Applied voltage = duty cycle × battery voltage
        double dutyCycle = mainMotor.getAppliedOutput();
        double busVoltage = RobotController.getBatteryVoltage();

        // Encoder velocity is in native units (m/s from your conversion factor).
        // Convert to rad/s for SysId: v_tangential = omega * r
        // Your conversion factor gives m/s at the flywheel surface.
        // For SysId we want angular velocity. The flywheel circumference is 0.3292m,
        // so radius = 0.3292 / (2*pi) ≈ 0.05239 m.
        // omega (rad/s) = v (m/s) / r (m)
        // However, if you prefer to characterize in linear (m/s) units, 
        // you can use LinearVelocity instead — the kV/kA units will just be different.
        // We use rad/s here since that's what the SparkFlex PID natively operates on.
        double velocityMPS = encoder.getVelocity(); // m/s (after your conversion factor)
        double flywheelRadiusM = 0.3292 / (2.0 * Math.PI); // from circumference
        double velocityRadPerSec = velocityMPS / flywheelRadiusM;

        log.motor("flywheel-main")
            .voltage(appliedVoltage.mut_replace(dutyCycle * busVoltage, Volts))
            .linearVelocity(flywheelVelocity.mut_replace(velocityMPS, MetersPerSecond));
    }

    /** Quasistatic test: slowly ramps voltage. Run forward, then reverse. */
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction);
    }

    /** Dynamic test: steps to a constant voltage. Run forward, then reverse. */
    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction);
    }

    @Override
    public void periodic() {
        // Nothing needed — SysIdRoutine handles driving and logging during tests.
        // Outside of tests this subsystem is idle.
    }
}
