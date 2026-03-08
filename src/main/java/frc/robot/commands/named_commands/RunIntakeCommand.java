package frc.robot.commands.named_commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake_Index_Shoot.IntakeMotor;

/**
 * Runs the intake rollers while the command is active, stops on end.
 * Used as a PathPlanner named command ("RunIntake").
 */
public class RunIntakeCommand extends Command {

    private final IntakeMotor m_intake;

    public RunIntakeCommand(IntakeMotor intake) {
        m_intake = intake;
    }

    @Override
    public void initialize() {
        m_intake.setIntakeSpeed();
    }

    @Override
    public void end(boolean interrupted) {
        m_intake.stopIntake();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
