package frc.robot.commands.named_commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake_Index_Shoot.IntakeMotor;

/**
 * Instantly lowers the intake mechanism.
 * Used as a PathPlanner named command ("lowerIntake").
 */
public class LowerIntakeCommand extends Command {

    private final IntakeMotor m_intake;

    public LowerIntakeCommand(IntakeMotor intake) {
        m_intake = intake;
    }

    @Override
    public void initialize() {
        m_intake.lowerIntake();
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}
