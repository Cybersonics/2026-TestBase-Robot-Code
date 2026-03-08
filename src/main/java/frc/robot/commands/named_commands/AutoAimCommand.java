package frc.robot.commands.named_commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake_Index_Shoot.shooterAimingSubsystem;
import frc.robot.subsystems.Locomotion.Drive;

/**
 * Enables auto-aiming while the command is active, disables on end.
 * Used as a PathPlanner named command ("AutoAim").
 *
 * <p>When another command (DriveCommand, PathPlanner path-following, etc.)
 * has already called {@code processInput} this cycle, this command simply
 * sets the aiming flag and lets the internal AutoAimRequestedFlag handle
 * the yaw override.
 *
 * <p>When NO other command has called {@code processInput} this cycle
 * (e.g. after all PathPlanner paths have finished but the sequential
 * group still owns the Drive requirement), this command calls
 * {@code processInputIfIdle} so the robot can still rotate to the target.
 */
public class AutoAimCommand extends Command {

    private final shooterAimingSubsystem m_aimingSubsystem;
    private final Drive m_drive;

    public AutoAimCommand(shooterAimingSubsystem aimingSubsystem, Drive drive) {
        m_aimingSubsystem = aimingSubsystem;
        m_drive = drive;
        // Deliberately does NOT addRequirements(drive) so it can run
        // in parallel with PathPlanner path-following commands.
    }

    @Override
    public void execute() {
        m_aimingSubsystem.AllowAiming(true);

        // If DriveCommand or a PathPlanner path already called
        // processInput this cycle, this is a no-op.  If nobody has
        // (e.g. paths are finished but the sequential group still
        // holds the Drive requirement), this drives the modules so
        // the auto-aim yaw override actually takes effect.
        m_drive.processInputIfIdle(0, 0, 0, false, false, false);
    }

    @Override
    public void end(boolean interrupted) {
        m_aimingSubsystem.AllowAiming(false);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
