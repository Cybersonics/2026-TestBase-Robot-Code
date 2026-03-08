package frc.robot.commands.named_commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake_Index_Shoot.shooterMotors;

/**
 * Instantly starts spinning up the flywheel to shooting speed.
 * Used as a PathPlanner named command ("SpinUp").
 */
public class SpinUpCommand extends Command {

    private final shooterMotors m_shooterMotors;

    public SpinUpCommand(shooterMotors shooterMotors) {
        m_shooterMotors = shooterMotors;
    }

    @Override
    public void initialize() {
        m_shooterMotors.setFlywheelSpeed();
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}
