package frc.robot.subsystems.Intake_Index_Shoot;

import static edu.wpi.first.units.Units.*;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.spark.SparkFlex;

import edu.wpi.first.units.measure.MutAngle;
import edu.wpi.first.units.measure.MutAngularVelocity;
import edu.wpi.first.units.measure.MutVoltage;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

/**
 * SysId characterization wrapper for the intake pickup arm.
 * 
 * This is a ROTATIONAL ARM that holds angular positions, so SysId must characterize
 * it as an arm mechanism (not a simple flywheel). The key differences from flywheel SysId:
 * 
 *   1. POSITION SAFETY — The arm has hard physical limits. If SysId ramps voltage beyond
 *      the safe travel range, it will slam into a hardstop and damage the mechanism.
 *      This class enforces software position limits: if the arm reaches the boundary,
 *      voltage is cut to zero and the routine ends.
 * 
 *   2. POSITION LOGGING — For an arm, SysId needs both velocity AND position data.
 *      The position tells the tool where in the travel the measurement was taken,
 *      which matters because gravity torque changes with angle (kCos term).
 * 
 *   3. GRAVITY FEEDFORWARD — The SysId tool will give you kG (gravity compensation)
 *      in addition to kS, kV, kA. This maps to the SparkFlex kCos feedforward.
 * 
 * WHAT THIS GIVES YOU:
 * --------------------
 * After running all 4 routines and loading the WPILOG into the SysId tool
 * (select "Arm" mechanism type), you get:
 * 
 *   kS  (static friction voltage)    — volts to overcome stiction
 *   kG  (gravity compensation)       — volts to hold the arm at horizontal (cos-scaled)
 *   kV  (velocity feedforward)       — volts per (deg/s) at steady state
 *   kA  (acceleration feedforward)   — volts per (deg/s²) for transient response
 * 
 * These map to SparkFlex config:
 *   • kG → closedLoop.feedForward.kCos(kG)    (replaces your current .1 guess)
 *   • kS → applied as a manual static offset or via closedLoop.feedForward.s(kS)
 *   • kV → closedLoop.feedForward.v(kV)
 *   • kA → closedLoop.feedForward.a(kA)        (optional, improves step response)
 *   • Recommended P gain from the SysId tool replaces your current pid(1,0,0)
 * 
 * POSITION SAFETY:
 * ----------------
 * Constructor takes minDeg and maxDeg — the SAFE travel limits in encoder degrees.
 * Set these conservatively INSIDE the physical hardstops.
 * 
 * During any SysId routine:
 *   - Every cycle, the arm position is checked against these limits
 *   - If a limit is reached, voltage is immediately set to 0
 *   - The command self-cancels via the end condition
 *   - Quasistatic ramp rate and dynamic step voltage are set LOW for arms
 * 
 * IMPORTANT: Before running, manually verify that positive voltage moves the arm
 * in the direction of INCREASING encoder degrees. If it's inverted, swap the
 * min/max limits or invert the motor.
 * 
 * HOW TO USE:
 * -----------
 *   1. Set SYSID_MODE = true in RobotContainer, deploy
 *   2. Start with the arm at roughly mid-travel
 *   3. Enable teleop, press one D-pad direction at a time:
 *        Left Bumper + D-pad Up    → Quasistatic Forward  (slow ramp, arm rises)
 *        Left Bumper + D-pad Down  → Quasistatic Reverse  (slow ramp, arm lowers)
 *        Left Bumper + D-pad Right → Dynamic Forward      (step voltage, arm rises)
 *        Left Bumper + D-pad Left  → Dynamic Reverse      (step voltage, arm lowers)
 *   4. If the arm hits a limit, the routine auto-stops safely
 *   5. Re-center the arm manually between tests if needed
 *   6. Pull logs, open in SysId tool, select "Arm" mechanism type
 *   7. Plug kG, kS, kV, kA, P into IntakeMotor's pickup config
 * 
 * NOTES:
 * ------
 *   • Uses the ABSOLUTE encoder (same one used for closed-loop position control)
 *   • Units are degrees throughout — position in deg, velocity in deg/s
 *   • Ramp rate is 0.5 V/s (half of flywheel) — arms are much lighter and faster to respond
 *   • Step voltage is 2V (much lower than flywheel 7V) — arms are dangerous at high voltage
 *   • Timeout is 8 seconds — shorter than flywheel since arm travel is limited
 */
public class IntakePickupSysId extends SubsystemBase {

    private final SparkFlex armMotor;
    private final AbsoluteEncoder armEncoder;

    // Safe travel boundaries in encoder degrees
    private final double minPositionDeg;
    private final double maxPositionDeg;

    // Maximum voltage magnitude allowed during SysId (hard clamp)
    private final double maxVolts;

    // Mutable measurement holders to avoid per-cycle allocation
    private final MutVoltage appliedVoltage = Volts.mutable(0);
    private final MutAngle armPosition = Degrees.mutable(0);
    private final MutAngularVelocity armVelocity = DegreesPerSecond.mutable(0);

    private final SysIdRoutine sysIdRoutine;

    // Track whether we've hit a limit so we can stop cleanly
    private boolean limitReached = false;

    /**
     * @param armMotor   The SparkFlex driving the intake pickup arm.
     * @param armEncoder The absolute encoder measuring arm position in degrees.
     * @param minDeg     Minimum safe arm position in degrees (software stop).
     * @param maxDeg     Maximum safe arm position in degrees (software stop).
     * @param maxVolts   Maximum voltage magnitude allowed during any SysId routine.
     *                   Both quasistatic ramp and dynamic step are clamped to this value.
     *                   Recommended: 3-4V for a light arm, 2V to be very conservative.
     */
    public IntakePickupSysId(SparkFlex armMotor, AbsoluteEncoder armEncoder, double minDeg, double maxDeg, double maxVolts) {
        this.armMotor = armMotor;
        this.armEncoder = armEncoder;
        this.minPositionDeg = minDeg;
        this.maxPositionDeg = maxDeg;
        this.maxVolts = maxVolts;

        sysIdRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.per(Seconds).of(0.5),    // Quasistatic ramp: 0.5 V/s — slow for arm safety
                Volts.of(2.0),                   // Dynamic step: 2V — conservative for arm
                Seconds.of(8.0)                  // Timeout: 8 seconds max per test
            ),
            new SysIdRoutine.Mechanism(
                // Drive function with position safety check and voltage clamp
                voltage -> {
                    double positionDeg = armEncoder.getPosition();
                    double volts = voltage.in(Volts);

                    // Clamp voltage to safe maximum for arm
                    volts = Math.max(-maxVolts, Math.min(maxVolts, volts));

                    // Enforce position limits:
                    // If at max and voltage is positive (pushing further), cut to 0
                    // If at min and voltage is negative (pushing further), cut to 0
                    if ((positionDeg >= maxPositionDeg && volts > 0) ||
                        (positionDeg <= minPositionDeg && volts < 0)) {
                        armMotor.setVoltage(0);
                        limitReached = true;
                    } else {
                        armMotor.setVoltage(volts);
                        limitReached = false;
                    }
                },
                // Log function: voltage, position, AND velocity (all three needed for arm SysId)
                this::logMotorState,
                this,
                "intake-pickup-arm"              // Mechanism name in the log file
            )
        );
    }

    /**
     * Logs motor state for SysId analysis.
     * For an arm, SysId needs:
     *   - Applied voltage (to know the input)
     *   - Angular position (to know where gravity acts — kG depends on angle)
     *   - Angular velocity (to fit kV and kA)
     */
    private void logMotorState(SysIdRoutineLog log) {
        double dutyCycle = armMotor.getAppliedOutput();
        double busVoltage = RobotController.getBatteryVoltage();
        double positionDeg = armEncoder.getPosition();
        double velocityDegPerSec = armEncoder.getVelocity();

        log.motor("intake-pickup")
            .voltage(appliedVoltage.mut_replace(dutyCycle * busVoltage, Volts))
            .angularPosition(armPosition.mut_replace(positionDeg, Degrees))
            .angularVelocity(armVelocity.mut_replace(velocityDegPerSec, DegreesPerSecond));
    }

    /**
     * Creates a quasistatic SysId command with position safety.
     * The command ends immediately if a position limit is reached.
     */
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        System.out.println("SysidQuasistatic");
        return sysIdRoutine.quasistatic(direction)
            .beforeStarting(() -> limitReached = false)
            .until(() -> limitReached);
    }

    /**
     * Creates a dynamic SysId command with position safety.
     * The command ends immediately if a position limit is reached.
     */
    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        System.out.println("SysidDynam");
        return sysIdRoutine.dynamic(direction)
            .beforeStarting(() -> limitReached = false)
            .until(() -> limitReached);
    }

    /** @return true if the arm hit a software position limit during the last routine. */
    public boolean isLimitReached() {
        return limitReached;
    }

    /** @return current arm position in degrees from the absolute encoder. */
    public double getPositionDeg() {
        return armEncoder.getPosition();
    }

    @Override
    public void periodic() {
        // Nothing needed — SysIdRoutine handles driving and logging during tests.
    }
}
