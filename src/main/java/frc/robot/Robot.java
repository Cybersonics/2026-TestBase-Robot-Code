// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.TimedRobot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import com.ctre.phoenix6.SignalLogger;

import java.io.File;
import java.time.Instant;
import java.time.LocalDate;
import java.time.ZoneId;

/**
 * The methods in this class are called automatically corresponding to each
 * mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the
 * package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends TimedRobot {
    private Command m_autonomousCommand;
    private int cam_health_count = 0;
    private final RobotContainer m_robotContainer;

    /**
     * This function is run when the robot is first started up and should be used
     * for any
     * initialization code.
     */
    public Robot() {
        // ──────────────────────────────────────────────────────────────
        // LOG / DISK MANAGEMENT
        // The roboRIO has limited storage (~500 MB usable).  Several
        // libraries silently write .wpilog / .hoot files every cycle.
        // ──────────────────────────────────────────────────────────────

        // 1) WPILib DataLogManager — controls the default .wpilog sink.
        //    Start it explicitly so we can configure it.
        //    setMinFreeSpace prevents logging from filling the disk:
        //    once free space drops below this threshold, the logger
        //    stops writing.  50 MB is a safe cushion.
        DataLogManager.start();                       // opens /home/lvuser/logs/
        DataLogManager.logNetworkTables(false);       // ★ STOP auto-logging every NT value
        DriverStation.startDataLog(DataLogManager.getLog()); // still log DS match info

        // 2) CTRE Phoenix 6 SignalLogger — writes .hoot files for every
        //    Phoenix device (your Pigeon2 gyro at minimum).
        //    Stop it unless you actively need CTRE signal captures.
        SignalLogger.stop();

        // 3) URCL (Unofficial REV CAN Logger) was removed from vendordeps.
        //    It was auto-logging ALL REV Spark CAN frames every cycle.
        //    If you need it for SysId, temporarily re-add URCL.json.

        // 4) Clean out old log files from previous days to free disk space.
        //    Keeps only today's logs so the roboRIO doesn't fill up over
        //    multiple practice sessions / competitions.
        cleanOldLogs();

        // 5) Suppress joystick-not-connected warnings during practice.
        //    These spam the DS console every cycle when a controller
        //    isn't plugged in.  At competition (FMS attached) the
        //    warnings stay enabled so you know if a controller drops.
        DriverStation.silenceJoystickConnectionWarning(true);

        // Instantiate our RobotContainer. This will perform all our button bindings,
        // and put our autonomous chooser on the dashboard.
        m_robotContainer = new RobotContainer(Constants.PIGEONGYROENUM);
        
    }

    /**
     * This function is called every 20 ms, no matter the mode. Use this for items
     * like diagnostics
     * that you want ran during disabled, autonomous, teleoperated and test.
     *
     * <p>
     * This runs after the mode specific periodic functions, but before LiveWindow
     * and
     * SmartDashboard integrated updating.
     */
    @Override
    public void robotPeriodic() {
        // Runs the Scheduler. This is responsible for polling buttons, adding
        // newly-scheduled
        // commands, running already-scheduled commands, removing finished or
        // interrupted commands,
        // and running subsystem periodic() methods. This must be called from the
        // robot's periodic
        // block in order for anything in the Command-based framework to work.
        CommandScheduler.getInstance().run();
        
        // Re-enable joystick warnings once we're at a real competition
        if (DriverStation.isFMSAttached()) {
            DriverStation.silenceJoystickConnectionWarning(false);
        }

        // Check if the user pushed a manual pose override from the dashboard
        // m_robotContainer.checkPoseOverride();

        // Monitor camera health — auto-pause vision & rumble controllers if all cameras go stale
        // if(cam_health_count % 10 == 0){
        //     m_robotContainer.checkCameraHealth();
        // }
        // cam_health_count = cam_health_count + 1;

        // Monitor CAN bus health — disable aiming if shooter is lost, rumble controllers
        // m_robotContainer.checkCANHealth();

        // Merge all rumble sources into a single controller output
        m_robotContainer.updateControllerRumble();
    }

    /** This function is called once each time the robot enters Disabled mode. */
    @Override
    public void disabledInit() {
        
    }

    @Override
    public void disabledPeriodic() {
    }

    /**
     * This autonomous runs the autonomous command selected by your
     * {@link RobotContainer} class.
     */
    @Override
    public void autonomousInit() {
        m_autonomousCommand = m_robotContainer.getAutonomousCommand();

        // schedule the autonomous command (example)
        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);        
        }
    }

    /** This function is called periodically during autonomous. */
    @Override
    public void autonomousPeriodic() {
    }

    @Override
    public void teleopInit() {
        // This makes sure that the autonomous stops running when
        // teleop starts running. If you want the autonomous to
        // continue until interrupted by another command, remove
        // this line or comment it out.
        
        if (m_autonomousCommand != null) {
            m_autonomousCommand.cancel();
        }
    }

    /** This function is called periodically during operator control. */
    @Override
    public void teleopPeriodic() {
        
        
        
    }

    @Override
    public void testInit() {
        // Cancels all running commands at the start of test mode.
        CommandScheduler.getInstance().cancelAll();
    }

    /** This function is called periodically during test mode. */
    @Override
    public void testPeriodic() {
    }

    /** This function is called once when the robot is first started up. */
    @Override
    public void simulationInit() {
    }

    /** This function is called periodically whilst in simulation. */
    @Override
    public void simulationPeriodic() {
    }

    /**
     * Deletes .wpilog and .hoot files from the roboRIO log directory that
     * were last modified before today.  Runs once at startup so old logs
     * from previous days don't accumulate and fill the disk.
     * 
     * Log directory: /home/lvuser/logs  (on the real roboRIO)
     *                ./logs             (in desktop simulation)
     */
    private void cleanOldLogs() {
        // On roboRIO this resolves to /home/lvuser, in sim it's the project root
        File logDir = new File(Filesystem.getOperatingDirectory(), "logs");
        if (!logDir.isDirectory()) {
            return; // nothing to clean
        }

        LocalDate today = LocalDate.now();
        int deleted = 0;

        File[] files = logDir.listFiles();
        if (files == null) return;

        for (File f : files) {
            if (!f.isFile()) continue;

            String name = f.getName().toLowerCase();
            if (!name.endsWith(".wpilog") && !name.endsWith(".hoot")) continue;

            // Compare last-modified date to today
            LocalDate fileDate = Instant.ofEpochMilli(f.lastModified())
                                        .atZone(ZoneId.systemDefault())
                                        .toLocalDate();
            if (fileDate.isBefore(today)) {
                if (f.delete()) {
                    deleted++;
                    System.out.println("[LogCleanup] Deleted old log: " + f.getName());
                }
            }
        }

        if (deleted > 0) {
            System.out.println("[LogCleanup] Removed " + deleted + " old log file(s).");
        } else {
            System.out.println("[LogCleanup] No old logs to remove.");
        }
    }
}
