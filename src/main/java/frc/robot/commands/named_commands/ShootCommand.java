package frc.robot.commands.named_commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake_Index_Shoot.IntakeMotor;
import frc.robot.subsystems.Intake_Index_Shoot.shooterMotors;

/**
 * Runs the full shooting sequence: spins up the flywheel first, then
 * starts the feeder, intake, and intake lift after a 0.5-second delay
 * to allow the flywheel to reach speed. Stops everything on end.
 * Used as a PathPlanner named command ("Shoot").
 */
public class ShootCommand extends Command {

    private static final double SPINUP_DELAY_SECONDS = 0.5;

    private final shooterMotors m_shooterMotors;
    private final IntakeMotor m_intake;
    private final Timer m_timer = new Timer();
    private boolean m_feedingStarted, m_liftSlowStarted;

    public ShootCommand(shooterMotors shooterMotors, IntakeMotor intake) {
        m_shooterMotors = shooterMotors;
        m_intake = intake;
    }

    @Override
    public void initialize() {
        m_timer.restart();
        m_feedingStarted = false;
        m_liftSlowStarted = false;
        // m_shooterMotors.setFlywheelSpeed();
        m_shooterMotors.setFlywheelSpeed14_5();
    }

    @Override
    public void execute() {
        if (!m_feedingStarted && m_timer.hasElapsed(SPINUP_DELAY_SECONDS)) {
            m_feedingStarted = true;
            m_shooterMotors.setFeederSpeed();
            m_intake.setIntakeSpeed();
            //m_intake.liftIntakeSlow();
        }

        if (m_feedingStarted && !m_liftSlowStarted && m_timer.hasElapsed(SPINUP_DELAY_SECONDS + 2))
        {
            m_liftSlowStarted = true;
            m_intake.liftIntakeSlow();
        }
    }

    @Override
    public void end(boolean interrupted) {
        m_timer.stop();
        m_shooterMotors.stopFlywheel();
        m_shooterMotors.stopFeeder();
        m_intake.stopIntake();
        m_intake.lowerIntake();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
