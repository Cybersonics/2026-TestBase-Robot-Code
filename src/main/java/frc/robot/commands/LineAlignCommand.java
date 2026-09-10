// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import frc.robot.Constants;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.LineAlignConstants;
import frc.robot.subsystems.Locomotion.Drive;

/**
 * Line-Align Command
 *
 * While held, the robot locks to the line defined by the nearest waypoint
 * (closest by Euclidean distance to the robot's current position).
 *
 * <ul>
 *   <li>The driver's left-stick input is projected onto the line direction,
 *       so the joystick only moves the robot forward/backward along the line.</li>
 *   <li>A cross-track PID controller pushes the robot back onto the line
 *       if it drifts sideways.</li>
 *   <li>The robot's heading snaps to the line's forward or backward direction
 *       (whichever requires less rotation at the moment the button is pressed).</li>
 * </ul>
 *
 * The command requires the Drive subsystem, so it automatically interrupts
 * the default DriveCommand while held, and DriveCommand resumes on release.
 */
public class LineAlignCommand extends Command {

    // --- Subsystem & input ---
    private final Drive _drive;
    private CommandXboxController _controller;
    private final JoystickButton _leftBumper;
    private final JoystickButton _rightBumper;
    private CommandJoystick _leftstick;
    private CommandJoystick _rightstick;

    // --- Joystick tuning (mirrors DriveCommand) ---
    private static final double DEADZONE_LSTICK = DriveCommand.DEADZONE_LSTICK;

    // --- Line state (computed once in initialize) ---
    private Pose2d   lockedWaypoint;       // the waypoint we locked to
    private Translation2d lineDir;         // unit vector along the line
    private Translation2d lineNormal;      // unit vector perpendicular to the line
    private double   targetHeadingRad;     // heading the robot should hold

    // --- Cross-track PID ---
    private final PIDController crossTrackPID;

    // --- Safety flag: true when no valid waypoint was found ---
    private boolean noWaypoint;
    /**
     * @param drive      the swerve drive subsystem
     * @param controller the driver's Xbox controller
     */
    public LineAlignCommand(Drive drive, CommandXboxController controller) {
        _drive      = drive;
        _controller = controller;
        _leftBumper  = new JoystickButton(controller.getHID(), XboxController.Button.kLeftBumper.value);
        _rightBumper = new JoystickButton(controller.getHID(), XboxController.Button.kRightBumper.value);

        crossTrackPID = new PIDController(
            LineAlignConstants.kCrossTrackP,
            LineAlignConstants.kCrossTrackI,
            LineAlignConstants.kCrossTrackD);
        crossTrackPID.setTolerance(0.02); // 2 cm

        addRequirements(drive);
    }
    /**
     * @param drive      the swerve drive subsystem
     * @param leftStick  the driver's left joystick
     * @param rightStick the driver's right joystick
     */
    public LineAlignCommand(Drive drive, CommandJoystick leftStick, CommandJoystick rightStick) {
        _drive      = drive;
        _leftstick = leftStick;
        _rightstick = rightStick;
        _leftBumper  = new JoystickButton(leftStick.getHID(), 4);
        _rightBumper = new JoystickButton(rightStick.getHID(), 3);

        crossTrackPID = new PIDController(
            LineAlignConstants.kCrossTrackP,
            LineAlignConstants.kCrossTrackI,
            LineAlignConstants.kCrossTrackD);
        crossTrackPID.setTolerance(0.02); // 2 cm

        addRequirements(drive);
    }

    // ---------------------------------------------------------------
    // initialize — find the closest waypoint and lock geometry
    // ---------------------------------------------------------------
    @Override
    public void initialize() {
        crossTrackPID.reset();
        noWaypoint = false;

        Pose2d robotPose = _drive.getPose();
        Translation2d robotPos = robotPose.getTranslation();

        
        Pose2d[] waypoints;
        if(robotPose.getX() > Constants.LOCAL_ZONE_X_LIMIT) {
            waypoints = LineAlignConstants.getMidFieldWaypoints();
        } else {
            waypoints = LineAlignConstants.getWaypoints();
        }
        if (waypoints.length == 0) {
            noWaypoint = true;
            return;
        }
        // --- Find closest waypoint by Euclidean distance ---
        double bestDist = Double.MAX_VALUE;
        Pose2d bestWP   = waypoints[0];
        for (Pose2d wp : waypoints) {
            double d = robotPos.getDistance(wp.getTranslation());
            if (d < bestDist) {
                bestDist = d;
                bestWP   = wp;
            }
        }

        // Refuse to engage if the closest waypoint is too far away
        if (bestDist > LineAlignConstants.kMaxSnapDistance) {
            noWaypoint = true;
            System.out.printf("[LineAlign] Closest waypoint is %.2f m away (limit %.2f m) — not engaging%n",
                bestDist, LineAlignConstants.kMaxSnapDistance);
            return;
        }

        lockedWaypoint = bestWP;

        // Line direction = the X-axis of the waypoint's pose
        double theta = lockedWaypoint.getRotation().getRadians();
        lineDir    = new Translation2d(Math.cos(theta), Math.sin(theta));
        lineNormal = new Translation2d(-Math.sin(theta), Math.cos(theta));

        // --- Choose heading: forward or backward along the line ---
        double forwardAngle  = theta;
        double backwardAngle = MathUtil.angleModulus(theta + Math.PI);
        double currentAngle  = robotPose.getRotation().getRadians();

        double errForward  = Math.abs(MathUtil.angleModulus(forwardAngle  - currentAngle));
        double errBackward = Math.abs(MathUtil.angleModulus(backwardAngle - currentAngle));

        targetHeadingRad = (errForward <= errBackward) ? forwardAngle : backwardAngle;

        System.out.printf("[LineAlign] Locked to waypoint (%.2f, %.2f) @ %.1f°  heading → %.1f°  dist=%.2f m%n",
            lockedWaypoint.getX(), lockedWaypoint.getY(),
            Math.toDegrees(theta), Math.toDegrees(targetHeadingRad), bestDist);
    }

    // ---------------------------------------------------------------
    // execute — project joystick onto line + cross-track correction
    // ---------------------------------------------------------------
    @Override
    public void execute() {
        if (noWaypoint) return;

        // ---- Speed multiplier (same logic as DriveCommand) ----
        double speedMultiplier;
        if (_leftBumper.getAsBoolean()) {
            speedMultiplier = 0.7;
        } else if (_controller.rightTrigger().getAsBoolean()) {
            speedMultiplier = 0.5;
        } else if (_rightBumper.getAsBoolean()) {
            speedMultiplier = 0.25;
        } else {
            speedMultiplier = 0.50;
        }

        // ---- Read joystick (same sign conventions as DriveCommand) ----
        double stickForward = -MathUtil.applyDeadband(
            _controller.getLeftY() * speedMultiplier, DEADZONE_LSTICK);
        double stickStrafe  = -MathUtil.applyDeadband(
            _controller.getLeftX() * speedMultiplier, DEADZONE_LSTICK);

        // Scale to m/s
        double maxSpeed = DriveConstants.FrameConstants.kPhysicalMaxSpeedMetersPerSecond;
        double joyFwd   = stickForward * maxSpeed;
        double joyStr   = stickStrafe  * maxSpeed;

        // Build field-relative joystick velocity
        Translation2d fieldJoy = new Translation2d(joyFwd, joyStr);

        // Flip for Red alliance (same as DriveCommand field-centric)
        var alliance = DriverStation.getAlliance();
        if (alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red) {
            fieldJoy = fieldJoy.rotateBy(Rotation2d.fromDegrees(180));
        }

        // ---- Project joystick velocity onto the line direction ----
        // dot(fieldJoy, lineDir) gives the signed speed along the line
        double alongSpeed = fieldJoy.getX() * lineDir.getX()
                          + fieldJoy.getY() * lineDir.getY();

        // Along-line velocity vector (field-relative)
        Translation2d alongVel = new Translation2d(
            alongSpeed * lineDir.getX(),
            alongSpeed * lineDir.getY());

        // ---- Cross-track correction PID ----
        Translation2d robotPos = _drive.getPose().getTranslation();
        Translation2d delta    = robotPos.minus(lockedWaypoint.getTranslation());
        // Signed perpendicular distance (positive = robot is on the +normal side)
        double crossTrackError = delta.getX() * lineNormal.getX()
                               + delta.getY() * lineNormal.getY();

        double correction = crossTrackPID.calculate(crossTrackError, 0.0);
        correction = MathUtil.clamp(correction,
            -LineAlignConstants.kMaxCrossTrackCorrection,
             LineAlignConstants.kMaxCrossTrackCorrection);

        // Correction pushes along the normal to reduce error.
        // PID.calculate(measurement, setpoint) returns (setpoint - measurement) * Kp
        // which is already negative when robot is on the +normal side, so we
        // apply it directly (no extra negation).
        Translation2d correctionVel = new Translation2d(
            correction * lineNormal.getX(),
            correction * lineNormal.getY());

        // ---- Combine into field-relative velocity ----
        Translation2d fieldVelocity = new Translation2d(
            alongVel.getX() + correctionVel.getX(),
            alongVel.getY() + correctionVel.getY());

        // ---- Convert field-relative → robot-relative ----
        Translation2d robotVelocity = fieldVelocity.rotateBy(
            _drive.getPose().getRotation().unaryMinus());

        double forward = robotVelocity.getX();
        double strafe  = robotVelocity.getY();

        boolean deadStick = (stickForward == 0.0 && stickStrafe == 0.0
                             && crossTrackPID.atSetpoint());

        // ---- Telemetry ----
        SmartDashboard.putNumber("LineAlign/CrossTrackError", crossTrackError);
        SmartDashboard.putNumber("LineAlign/AlongSpeed", alongSpeed);
        SmartDashboard.putString("LineAlign/Waypoint",
            String.format("(%.2f, %.2f)", lockedWaypoint.getX(), lockedWaypoint.getY()));

        // ---- Send to drive: use angle-command mode to hold heading ----
        _drive.processInput(forward, strafe, targetHeadingRad, deadStick, false, true);
    }

    // ---------------------------------------------------------------
    // end — nothing special; default DriveCommand resumes
    // ---------------------------------------------------------------
    @Override
    public void end(boolean interrupted) {
        crossTrackPID.reset();
        SmartDashboard.putString("LineAlign/Waypoint", "—");
    }

    // Never finishes on its own — held button via whileTrue
    @Override
    public boolean isFinished() {
        return noWaypoint;
    }
}
