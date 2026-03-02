package frc.robot.subsystems.utilities;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.revrobotics.spark.SparkBase;
import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInLayouts;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardLayout;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * CANHealthMonitor — Periodically polls every registered CAN device for
 * communication faults and builds a human-readable status string that is
 * pushed to the Competition Shuffleboard tab.
 *
 * <h3>Usage</h3>
 * <pre>
 *   CANHealthMonitor monitor = new CANHealthMonitor();
 *   monitor.register(myMotor, "Shooter", "Flywheel Lead (CAN 40)");
 *   monitor.register(myMotor2, "Shooter", "Flywheel Follower 2 (CAN 41)");
 *   ...
 * </pre>
 *
 * Each device is tagged with a <b>subsystem group</b> (e.g. "Shooter",
 * "Intake", "Swerve FL") and a <b>human-readable description</b> of
 * what the motor actually does.
 *
 * <h3>Health check logic (REV Spark)</h3>
 * <ul>
 *   <li>{@code getFaults().can} — true when the device has an active CAN fault
 *       (no response from the controller).</li>
 *   <li>{@code getBusVoltage() == 0} — secondary heuristic; a connected Spark
 *       always reports battery voltage &gt; 0.</li>
 * </ul>
 *
 * <h3>Outputs</h3>
 * <ul>
 *   <li>Competition tab "CAN Status" text widget — multi-line, shows OK or
 *       each faulted device with its function name.</li>
 *   <li>{@link #hasAnyFault()} — single boolean for rumble / aiming lockout.</li>
 *   <li>{@link #isGroupHealthy(String)} — per-subsystem query.</li>
 * </ul>
 */
public class CANHealthMonitor extends SubsystemBase {

    // -- Registered device bookkeeping ---------------------------------
    /** One entry per registered CAN device. */
    private static class DeviceEntry {
        final SparkBase spark;
        final String group;       // e.g. "Shooter", "Intake", "Swerve FL"
        final String description; // e.g. "Flywheel Lead (CAN 40)"
        boolean faulted;          // current health state

        DeviceEntry(SparkBase spark, String group, String description) {
            this.spark = spark;
            this.group = group;
            this.description = description;
            this.faulted = false;
        }
    }

    private final List<DeviceEntry> devices = new ArrayList<>();

    // -- CTRE device bookkeeping (Pigeon2, etc.) ----------------------
    /** One entry per registered CTRE CAN device. */
    private static class CTREDeviceEntry {
        final Pigeon2 pigeon;
        final String group;
        final String description;
        boolean faulted;

        CTREDeviceEntry(Pigeon2 pigeon, String group, String description) {
            this.pigeon = pigeon;
            this.group = group;
            this.description = description;
            this.faulted = false;
        }
    }

    private final List<CTREDeviceEntry> ctreDevices = new ArrayList<>();

    // -- Rate-limiting -------------------------------------------------
    /** How often (seconds) the monitor actually polls the CAN devices.
     *  Polling every cycle (20 ms) is wasteful -- 250 ms is responsive
     *  enough for a dashboard indicator.                              */
    private static final double POLL_INTERVAL_SECONDS = 0.25;
    private double lastPollTime = 0.0;

    // -- Shuffleboard widgets -------------------------------------------
    private final ShuffleboardTab compTab = Shuffleboard.getTab("Competition");
    private final ShuffleboardLayout canLayout =
            compTab.getLayout("CAN Health", BuiltInLayouts.kList)
                   .withSize(2, 3)
                   .withPosition(8, 0);

    private final GenericEntry statusText =
            canLayout.add("CAN Status", "Initializing...")
                     .withWidget(BuiltInWidgets.kTextView)
                     .getEntry();

    private final GenericEntry overallHealthEntry =
            canLayout.add("All CAN OK", true)
                     .withWidget(BuiltInWidgets.kBooleanBox)
                     .getEntry();

    // -- Cached results (readable between polls) -----------------------
    private boolean anyFault = false;
    /** group name -> healthy? */
    private final Map<String, Boolean> groupHealth = new LinkedHashMap<>();

    // =================================================================
    //  Public API
    // =================================================================

    /**
     * Register a REV Spark motor controller for periodic health monitoring.
     *
     * @param spark       the SparkMax / SparkFlex instance
     * @param group       logical group name (e.g. "Shooter", "Intake",
     *                    "Swerve FL Drive")
     * @param description human-readable role, including CAN ID
     *                    (e.g. "Flywheel Lead (CAN 40)")
     */
    public void register(SparkBase spark, String group, String description) {
        devices.add(new DeviceEntry(spark, group, description));
        // Ensure the group exists in the health map
        groupHealth.putIfAbsent(group, true);
    }

    /**
     * Register a CTRE Pigeon2 IMU for periodic health monitoring.
     * Uses the StatusSignal API to detect CAN dropouts.
     *
     * @param pigeon      the Pigeon2 instance
     * @param group       logical group name (e.g. "Gyro")
     * @param description human-readable role, including CAN ID
     *                    (e.g. "Pigeon2 IMU (CAN 5)")
     */
    public void register(Pigeon2 pigeon, String group, String description) {
        ctreDevices.add(new CTREDeviceEntry(pigeon, group, description));
        groupHealth.putIfAbsent(group, true);
    }

    /** @return true if <b>any</b> registered device currently has a CAN fault. */
    public boolean hasAnyFault() {
        return anyFault;
    }

    /**
     * @param group the subsystem group name passed to {@link #register}
     * @return true if <b>every</b> device in that group is healthy;
     *         true if group was never registered (fail-open).
     */
    public boolean isGroupHealthy(String group) {
        return groupHealth.getOrDefault(group, true);
    }

    /**
     * Returns a multi-line human-readable summary of all faulted devices,
     * or "All CAN devices OK" if nothing is faulted.
     */
    public String getStatusString() {
        return statusText.getString("Unknown");
    }

    // =================================================================
    //  Periodic -- called every scheduler tick (~20 ms)
    // =================================================================

    @Override
    public void periodic() {
        double now = Timer.getFPGATimestamp();
        if (now - lastPollTime < POLL_INTERVAL_SECONDS) {
            return; // rate-limit
        }
        lastPollTime = now;

        // -- Reset accumulators ------------------------------------------
        anyFault = false;
        for (String key : groupHealth.keySet()) {
            groupHealth.put(key, true);
        }

        StringBuilder sb = new StringBuilder();
        int faultCount = 0;

        // -- Poll each device --------------------------------------------
        for (DeviceEntry entry : devices) {
            boolean deviceFaulted = false;
            try {
                // Primary check: CAN fault flag
                SparkBase.Faults faults = entry.spark.getFaults();
                if (faults.can) {
                    deviceFaulted = true;
                }
                // Secondary heuristic: bus voltage is 0 when no CAN response
                if (!deviceFaulted && entry.spark.getBusVoltage() < 0.5) {
                    deviceFaulted = true;
                }
            } catch (Exception e) {
                // If we can't even query the device, it's definitely faulted
                deviceFaulted = true;
            }

            entry.faulted = deviceFaulted;

            if (deviceFaulted) {
                anyFault = true;
                groupHealth.put(entry.group, false);
                faultCount++;
                sb.append("FAULT  [")
                  .append(entry.group)
                  .append("] ")
                  .append(entry.description)
                  .append("\n");
            }
        }

        // -- Poll each CTRE device (Pigeon2, etc.) -----------------------
        for (CTREDeviceEntry entry : ctreDevices) {
            boolean deviceFaulted = false;
            try {
                // CTRE StatusSignal returns a StatusCode; if the device is
                // unreachable the status will not be OK.
                var yawSignal = entry.pigeon.getYaw();
                if (!yawSignal.getStatus().isOK()) {
                    deviceFaulted = true;
                }
            } catch (Exception e) {
                deviceFaulted = true;
            }

            entry.faulted = deviceFaulted;

            if (deviceFaulted) {
                anyFault = true;
                groupHealth.put(entry.group, false);
                faultCount++;
                sb.append("FAULT  [")
                  .append(entry.group)
                  .append("] ")
                  .append(entry.description)
                  .append("\n");
            }
        }

        // -- Update Shuffleboard -----------------------------------------
        int totalDevices = devices.size() + ctreDevices.size();
        if (faultCount == 0) {
            statusText.setString("All CAN devices OK (" + totalDevices + " monitored)");
        } else {
            sb.insert(0, faultCount + " CAN FAULT(S) DETECTED:\n");
            statusText.setString(sb.toString());
        }
        overallHealthEntry.setBoolean(!anyFault);
    }
}
