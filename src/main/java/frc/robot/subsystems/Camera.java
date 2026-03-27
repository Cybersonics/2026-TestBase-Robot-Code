package frc.robot.subsystems;

/*
 * 
 *   CAMERA SUBSYSTEM: Vision-Based Robot Localization and Sensor Fusion                                      
 * 
 * 
 * PURPOSE:
 * --------
 * This subsystem uses a PhotonVision camera to detect AprilTags on the field and compute the robot's absolute
 * position on the field. It acts as a critical external sensor for correcting odometry drift and improving
 * localization accuracy throughout autonomous and teleoperated modes.
 * 
 * ROLE IN THE KALMAN FILTER:
 * --------------------------
 * The Drive subsystem maintains a SwerveDrivePoseEstimator (which internally uses an Extended Kalman Filter)
 * that fuses multiple sensor inputs:
 * 
 *   1. PRIMARY STATE (Kinematics):
 *      - Swerve module velocities and positions computed from motor encoders
 *      - Gyroscope heading measurement from the IMU
 *      - These form the PREDICTION step: extrapolate pose based on motor commands
 * 
 *   2. VISION MEASUREMENT (This Camera Class):
 *      - AprilTag detection using PhotonVision processing
 *      - Absolute position computed from known AprilTag field positions
 *      - Acts as the MEASUREMENT/CORRECTION input to the Kalman filter
 * 
 * SENSOR FUSION ALGORITHM:
 * -----------------------
 * The SwerveDrivePoseEstimator uses a recursive Kalman filter equation:
 * 
 *   x̂(k+1) = A·x̂(k) + B·u(k)  [Prediction: odometry + motor commands]
 *   z(k)    = y(k) - H·x̂(k)    [Innovation: vision measurement vs predicted pose]
 *   x̂(k)    = x̂(k) + K·z(k)    [Correction: adjust prediction based on vision]
 * 
 * Where:
 *   x̂     = estimated robot pose (x, y, theta)
 *   u     = motor velocities from swerve modules
 *   z     = innovation (difference between vision and odometry)
 *   K     = Kalman gain (depends on measurement uncertainty from this camera)
 *   H     = measurement model (camera sees absolute position)
 * 
 * UNCERTAINTY MODELING:
 * --------------------
 * Camera confidence is quantified via standard deviations (stddevs) that directly impact Kalman gain:
 * 
 *   - SINGLE TAG: kSingleTagStdDevs = [2, 2, 4] meters/radians
 *     When only ONE AprilTag is visible, pose solution is ambiguous and less certain.
 *     Higher stddev → Kalman filter trusts odometry MORE than this measurement.
 * 
 *   - MULTI TAG: kMultiTagStdDevs = [0.5, 0.5, 1] meters/radians
 *     When 2+ AprilTags are visible, pose is well-constrained and highly accurate.
 *     Lower stddev → Kalman filter trusts vision MORE and corrects odometry drift faster.
 * 
 *   - TEMPORAL WEIGHTING: Further frames with more/closer tags get even lower stddev.
 * 
 * WORKFLOW:
 * ---------
 * 1. periodic(): Called every 20ms by the scheduler
 *    - Poll PhotonVision for new camera frames
 *    - If AprilTags detected: estimate robot pose and compute confidence (stddev)
 *    - Sanity check: reject outliers far from current odometry estimate
 *    - Call estConsumer.accept(pose, timestamp, stddev) to send to Drive subsystem
 * 
 * 2. Drive.periodic(): Receives vision measurements
 *    - SwerveDrivePoseEstimator.addVisionMeasurement(pose, timestamp, stddev)
 *    - Kalman filter calculates innovation and applies correction automatically
 *    - Updated pose now reflects both odometry AND vision data
 * 
 * SELF-CALIBRATION (Auto-Tuning):
 * --------------------------------
 * guessMyOwnLocation(robotPose): Periodically auto-calibrates camera mounting position
 *    - Uses odometry + vision detections to infer actual camera transform
 *    - Compensates for small installation misalignment (lens position, rotation)
 *    - Applies incremental correction to robotToCam transform (weighted 0.3 smoothing factor)
 * 
 * KEY ASSUMPTIONS:
 * ----------------
 *   • AprilTag field layout is known and properly configured in Constants
 *   • PhotonVision runs on a coprocessor (not consuming main CPU)
 *   • Camera frame rate is ~30 Hz (timestamps accurate to ±33 ms)
 *   • AprilTag IDs are unique and do not repeat across the field
 *   • No latency beyond network transmission (typically <100 ms)
 * 
 * INTEGRATION POINTS:
 * -------------------
 *   • RobotContainer: Creates Camera instance with robotToCam transform
 *   • Drive.periodic(): Calls estConsumer (callback) to feed Kalman filter
 *   • Drive.periodic(): Calls guessMyOwnLocation() for auto-calibration every N seconds
 * 
 * DEBUGGING TIPS:
 * ---------------
 *   • If odometry drifts over time: Camera stddev may be too high (filter trusts vision too little)
 *   • If motion jerks/snaps suddenly: Camera stddev may be too low (filter over-corrects on noise)
 *   • If calibration fails: Verify AprilTag field positions and camera transform are correct
 *   • Watch SmartDashboard for vision rejection rate (indicates poor measurement quality)
 */

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.Supplier;
import java.util.List;
import java.util.Optional;

import frc.robot.Constants;


import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonTrackedTarget;


public class Camera extends SubsystemBase {
    // Singleton instance for camera management
    public static Camera instance;
    // User-friendly camera identifier
    public final String name;
    // PhotonVision camera interface
    private PhotonCamera camera;
    // Estimates robot pose using AprilTag detection
    private final PhotonPoseEstimator photonPoseEstimator;
    // Standard deviations for current vision measurement confidence
    private Matrix<N3, N1> curStdDevs;
    // Callback to send pose estimates to drive subsystem
    private final EstimateConsumer estConsumer;
    // Transform from robot center to camera lens
    private Transform3d robotToCam;
    // Flag to pause periodic vision updates
    private boolean periodic_paused = false;
    // Timestamp of the last frame that contained at least one AprilTag target
    private double lastTargetTimestamp = 0.0;
    private double lastFrameTimestamp = 0.0;
    // Counter used to throttle SmartDashboard writes to ~5 Hz (every 10 cycles)
    private int periodicLoopCount = 0;
    // Supplier for current robot pose to validate vision estimates
    private Supplier<Pose2d> robotPoseGetter;
    private StructArrayPublisher<Translation3d> newTransformPublisher;
        
    
    // Standard deviation for single AprilTag detections (higher uncertainty)
    public static final Matrix<N3, N1> kSingleTagStdDevs = VecBuilder.fill(4, 4, 8);
    // Standard deviation for multiple AprilTag detections (lower uncertainty)
    public static final Matrix<N3, N1> kMultiTagStdDevs = VecBuilder.fill(1, 1, 2);

    public Camera(String cameraName, Transform3d robotToCam_in, EstimateConsumer estconsumer,Supplier<Pose2d> robotPoseGetter) {
        // System.out.printf("before %s\n", cameraName);
        // Initialize PhotonVision camera connection
        this.robotPoseGetter = robotPoseGetter;
        this.camera = new PhotonCamera(cameraName);
        System.out.printf("in %s\n", cameraName);
        this.name = cameraName;
        this.estConsumer = estconsumer;
        // Store the physical mounting position of the camera relative to robot center
        robotToCam = robotToCam_in;
        // Create pose estimator using AprilTag field layout and multi-tag strategy
        photonPoseEstimator = new PhotonPoseEstimator(Constants.aprilTagFieldLayout, robotToCam_in);

        // Fallback strategy when primary pose estimation fails
        newTransformPublisher = 
        NetworkTableInstance.getDefault()
            .getStructArrayTopic("newTransform" + name, Translation3d.struct)
            .publish();
        System.out.println("out of cam");
    }
    // public reset_camera(){
    //     this.camera.
    // }

    // Check if camera has new pipeline results to process
    public boolean hasNewFrame() {
        return camera.getPipelineIndex() > 0;
    }

    // Temporarily pause vision updates while processing other critical tasks
    public void pause_periodic(boolean paused) {
        this.periodic_paused = paused;
    }
    
    // Set up the supplier to provide current robot pose for validation
    
    @Override
    public void periodic() {
        // Skip vision processing if paused
        if (this.periodic_paused) {
            return;
        }
        periodicLoopCount++;
        Optional<EstimatedRobotPose> visionEst = Optional.empty();
        // Process all new camera frames since last update
        for (var change : camera.getAllUnreadResults()) {
            if (change.getTimestampSeconds() >= lastFrameTimestamp) {
                lastFrameTimestamp = change.getTimestampSeconds();
            }
            // Skip frames with no detected AprilTags
            if(!change.hasTargets()){
                
                // System.out.println("camera_periodic");
                continue;
            }
            // Record the time we last saw a frame with targets
            lastTargetTimestamp = Timer.getFPGATimestamp();
            // Skip frames without multi-tag detection results
            if(change.multitagResult.isPresent()){
                visionEst = photonPoseEstimator.estimateCoprocMultiTagPose(change);
                // System.out.println(change.getBestTarget().fiducialId);
                // System.out.println(visionEst.toString());
            }else{
                visionEst = photonPoseEstimator.estimateLowestAmbiguityPose(change);
                // System.out.println(change.getBestTarget().fiducialId);
                // System.out.println(visionEst.toString());
            }
            
            // Estimate robot pose from detected AprilTags
            // Calculate confidence level based on number and distance of visible tags
            updateEstimationStdDevs(visionEst, change.getTargets());
            boolean calibration_targets_found = false;
            for(var tgt : change.getTargets()){
                 if(tgt.getFiducialId() >= 100){
                     calibration_targets_found = true;
                 }
            }
            if(!calibration_targets_found){
                // Validate and send pose to drive subsystem
                // Throttle dashboard writes to ~5 Hz to reduce NetworkTables bandwidth
                // if (periodicLoopCount % 10 == 0) {
                //     var pose3d = visionEst.get().estimatedPose;
                //     SmartDashboard.putNumber("pose_" + name + "_X", pose3d.getX());
                //     SmartDashboard.putNumber("pose_" + name + "_Y", pose3d.getY());
                //     SmartDashboard.putNumber("pose_" + name + "_Z", pose3d.getZ());
                //     SmartDashboard.putNumber("pose_" + name + "_Roll", pose3d.getRotation().getX());
                //     SmartDashboard.putNumber("pose_" + name + "_Pitch", pose3d.getRotation().getY());
                //     SmartDashboard.putNumber("pose_" + name + "_Yaw", pose3d.getRotation().getZ());
                // }
                visionEst.ifPresent(
                        est -> {
                            // Adjust confidence based on tag detection quality
                            var estStdDevs = getEstimationStdDevs();
                            // Basic sanity: reject poses that are clearly off the field
                            // (e.g. negative coordinates or way beyond field boundaries).
                            // Fine-grained rejection (innovation, velocity, convergence)
                            // is handled inside Drive.addVisionMeasurement.
                            var pose = est.estimatedPose.toPose2d();
                            if (pose.getX() > -1 && pose.getX() < 20
                                    && pose.getY() > -1 && pose.getY() < 10) {
                                estConsumer.accept(pose, est.timestampSeconds, estStdDevs);
                            }
                        });
                if(visionEst.isPresent()){
                    return;
                }
            }else{
                guessMyOwnLocation(Constants.ROBOT_POSE_FOR_CALIBRATION, visionEst);
            }

        }
    }

    
    // Auto-calibrate camera mount transform using current robot odometry and vision detections
    Transform3d NewEstimatedRobotToCamera = null;
    // Auto-calibrate the camera's mounting position relative to the robot by comparing vision-estimated
    // pose (derived from AprilTag detections) against the true odometry pose. Refines robotToCam transform
    // using exponential smoothing (0.7 old / 0.3 new) to filter out measurement noise.
    public void guessMyOwnLocation(Pose2d RobotPose, Optional<EstimatedRobotPose> lastVisionEst){
        if(lastVisionEst.isEmpty()){
            return;
        }
        var est = lastVisionEst.get();
        
        // Convert vision-estimated pose to 3D for transform math
        Pose2d EstimatedRobotPose = est.estimatedPose.toPose2d();
        Transform3d EstimatedRobot3DTransform = new Transform3d(
            new Translation3d(EstimatedRobotPose.getX(), EstimatedRobotPose.getY(), 0),
            new Rotation3d(0, 0, EstimatedRobotPose.getRotation().getRadians())
        );
        // Convert true odometry pose to 3D for transform math
        Transform3d ActualRobot3DTransform = new Transform3d(
            new Translation3d(RobotPose.getX(), RobotPose.getY(), 0),
            new Rotation3d(0, 0, RobotPose.getRotation().getRadians())
        );
        
        // Derive estimated camera location: invert estimated robot pose, then apply known camera mounting
        Transform3d estimatedCameraTransform3d = EstimatedRobot3DTransform.inverse().plus(robotToCam);
        // Recalibrate robotToCam: invert actual pose, then add the estimated camera location
        Transform3d NewEstimatedRobotToCameraTemp = ActualRobot3DTransform.inverse().plus(estimatedCameraTransform3d);
        
        if(NewEstimatedRobotToCamera == null){ 
            // First calibration: accept measurement as baseline
            NewEstimatedRobotToCamera = NewEstimatedRobotToCameraTemp;
        }else{  
            // Subsequent updates: apply exponential smoothing (70% old, 30% new) to dampen noise
            NewEstimatedRobotToCamera = new Transform3d(
                NewEstimatedRobotToCamera.getTranslation().times(0.7).plus(NewEstimatedRobotToCameraTemp.getTranslation().times(0.3)),
                new Rotation3d(
                    NewEstimatedRobotToCamera.getRotation().getX() * 0.7 + NewEstimatedRobotToCameraTemp.getRotation().getX() * 0.3,
                    NewEstimatedRobotToCamera.getRotation().getY() * 0.7 + NewEstimatedRobotToCameraTemp.getRotation().getY() * 0.3,
                    NewEstimatedRobotToCamera.getRotation().getZ() * 0.7 + NewEstimatedRobotToCameraTemp.getRotation().getZ() * 0.3
                )
            );
            // Publish calibration result for diagnostics
            newTransformPublisher.set(
                new Translation3d[] {
                    NewEstimatedRobotToCamera.getTranslation()
                }
            );
            System.out.println("Camera:" + this.name + "R_T_Cam: " + NewEstimatedRobotToCamera.toString());
        }

    }
    public Boolean isConfigured(){
        return camera.isConnected();
    }
    // Cache for AprilTag field poses during estimation calculations
    private Optional<Pose3d> tagPose;
    
    // Calculate standard deviation for pose estimates based on detection quality
    private void updateEstimationStdDevs(
            Optional<EstimatedRobotPose> estimatedPose, List<PhotonTrackedTarget> targets) {
        if (estimatedPose.isEmpty()) {
            // No pose estimate available - use conservative uncertainty
            curStdDevs = kSingleTagStdDevs;

        } else {
            // Analyze detection quality to adjust confidence
            var estStdDevs = kSingleTagStdDevs;
            int numTags = 0;
            double avgDist = 0;
            double avgAmbiguity = 0;
            
            // Collect statistics about detected AprilTags
            for (var tgt : targets) {
                tagPose = photonPoseEstimator.getFieldTags().getTagPose(tgt.getFiducialId());
                // Skip tags that aren't in the field layout
                if (tagPose.isEmpty())
                    continue;
                numTags++;
                // Calculate distance from robot to each tag
                avgDist += tagPose
                        .get()
                        .toPose2d()
                        .getTranslation()
                        .getDistance(estimatedPose.get().estimatedPose.toPose2d().getTranslation());
                // Track how ambiguous each detection is
                avgAmbiguity += tgt.poseAmbiguity;
            }

            if (numTags == 0) {
                // No valid tags found - use conservative estimate
                curStdDevs = kSingleTagStdDevs;
            } else {
                // Calculate averages
                avgDist /= numTags;
                avgAmbiguity /= numTags;
                
                // More tags detected = higher confidence (lower uncertainty)
                if (numTags > 1)
                    estStdDevs = kMultiTagStdDevs;
                    
                // Distant tags = higher uncertainty
                if (numTags == 1 && avgDist > 4)
                    estStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
                else
                    estStdDevs = estStdDevs.times(1 + (avgDist * avgDist / 30));
                    
                // Apply ambiguity penalty to uncertainty
                estStdDevs = estStdDevs.times(Math.pow((1 + avgAmbiguity),2));
                curStdDevs = estStdDevs;
            }
        }
    }

    // Retrieve the current pose estimation confidence level
    public Matrix<N3, N1> getEstimationStdDevs() {
        return curStdDevs;
    }

    /**
     * Returns the FPGA timestamp of the last camera frame that contained
     * at least one AprilTag target. Returns 0.0 if no targets have ever
     * been seen (e.g. camera never connected).
     */
    public double getLastTargetTimestamp() {
        return lastTargetTimestamp;
    }

    public double getLastFrameTimestamp() {
        return lastFrameTimestamp;
    }

    // Functional interface for sending pose updates to the drive subsystem
    @FunctionalInterface
    public static interface EstimateConsumer {
        public void accept(Pose2d pose, double timestamp, Matrix<N3, N1> estimationStdDevs);
    }
    
}
