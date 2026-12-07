package frc.robot.subsystems;

import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.VisionConstants;
import java.util.List;
import java.util.Optional;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

/**
 * Multi-camera AprilTag vision subsystem supporting multi-tag primary estimation,
 * ambiguity-filtered single-tag fallback, field-bounds outlier rejection, and telemetry.
 */
public class Vision extends SubsystemBase {

    private record CameraUnit(
        String name,
        PhotonCamera camera,
        PhotonPoseEstimator estimator
    ) {}

    private final List<CameraUnit> cameras;
    private final CommandSwerveDrivetrain swerve;
    private Field fieldLayout;

    private final long[] acceptedCounts;
    private final long[] rejectedCounts;

    public Vision(CommandSwerveDrivetrain drive) {
        this.swerve = drive;

        try {
            fieldLayout = Fields.DEFAULT_FIELD.loadField();
        } catch (Exception e) {
            System.err.println("Failed to load AprilTag field layout! Vision pose estimation disabled.");
            e.printStackTrace();
            fieldLayout = null;
        }

        if (fieldLayout != null) {
            cameras = List.of(
                new CameraUnit(
                    VisionConstants.CAMERA_1_NAME,
                    new PhotonCamera(VisionConstants.CAMERA_1_NAME),
                    new PhotonPoseEstimator(fieldLayout, VisionConstants.ROBOT_TO_CAM_1)
                ),
                new CameraUnit(
                    VisionConstants.CAMERA_2_NAME,
                    new PhotonCamera(VisionConstants.CAMERA_2_NAME),
                    new PhotonPoseEstimator(fieldLayout, VisionConstants.ROBOT_TO_CAM_2)
                ),
                new CameraUnit(
                    VisionConstants.CAMERA_3_NAME,
                    new PhotonCamera(VisionConstants.CAMERA_3_NAME),
                    new PhotonPoseEstimator(fieldLayout, VisionConstants.ROBOT_TO_CAM_3)
                ),
                new CameraUnit(
                    VisionConstants.CAMERA_4_NAME,
                    new PhotonCamera(VisionConstants.CAMERA_4_NAME),
                    new PhotonPoseEstimator(fieldLayout, VisionConstants.ROBOT_TO_CAM_4)
                )
            );
        } else {
            cameras = List.of();
        }

        acceptedCounts = new long[cameras.size()];
        rejectedCounts = new long[cameras.size()];
    }

    /**
     * Estimates global pose for a 1-based camera index using multi-tag first and
     * trig/lowest-ambiguity single-tag fallback.
     */
    public Optional<EstimatedRobotPose> getEstimatedGlobalPose(int cameraIndex) {
        int idx = cameraIndex - 1;
        if (fieldLayout == null || idx < 0 || idx >= cameras.size()) {
            return Optional.empty();
        }
        return estimateFromCamera(cameras.get(idx));
    }

    private Optional<EstimatedRobotPose> estimateFromCamera(CameraUnit unit) {
        var results = unit.camera().getAllUnreadResults();
        if (results.isEmpty()) {
            return Optional.empty();
        }

        PhotonPipelineResult latest = results.get(results.size() - 1);
        if (!latest.hasTargets()) {
            return Optional.empty();
        }

        unit.estimator().addHeadingData(Timer.getTimestamp(), swerve.getState().Pose.getRotation());

        Optional<EstimatedRobotPose> multiTag = unit.estimator().estimateCoprocMultiTagPose(latest);
        if (multiTag.isPresent()) {
            return multiTag;
        }

        // Fallback to single-tag pose estimation (trig solve with gyro heading, then lowest ambiguity)
        Optional<EstimatedRobotPose> trigPose = unit.estimator().estimatePnpDistanceTrigSolvePose(latest);
        if (trigPose.isPresent()) {
            return trigPose;
        }
        return unit.estimator().estimateLowestAmbiguityPose(latest);
    }

    private boolean isValidEstimate(EstimatedRobotPose pose, double avgDistanceMeters) {
        if (pose.targetsUsed.isEmpty()) {
            return false;
        }
        Pose3d p3 = pose.estimatedPose;
        if (p3.getX() < -VisionConstants.kFieldBorderMarginMeters
            || p3.getX() > FieldConstants.FieldLength + VisionConstants.kFieldBorderMarginMeters
            || p3.getY() < -VisionConstants.kFieldBorderMarginMeters
            || p3.getY() > FieldConstants.FieldWidth + VisionConstants.kFieldBorderMarginMeters
            || Math.abs(p3.getZ()) > VisionConstants.kMaxPoseZErrorMeters) {
            return false;
        }

        int tagCount = pose.targetsUsed.size();
        if (tagCount == 1) {
            PhotonTrackedTarget target = pose.targetsUsed.get(0);
            double ambiguity = target.getPoseAmbiguity();
            if (ambiguity < 0.0 || ambiguity > VisionConstants.kMaxSingleTagAmbiguity) {
                return false;
            }
            return avgDistanceMeters <= VisionConstants.kMaxSingleTagDistanceMeters;
        }

        return avgDistanceMeters <= VisionConstants.kMaxMultiTagDistanceMeters;
    }

    @Override
    public void periodic() {
        for (int i = 0; i < cameras.size(); i++) {
            CameraUnit unit = cameras.get(i);
            String prefix = "Vision/" + unit.name() + "/";
            Telemetry.log(prefix + "Connected", unit.camera().isConnected());

            Optional<EstimatedRobotPose> poseOpt = estimateFromCamera(unit);
            if (poseOpt.isEmpty()) {
                continue;
            }

            EstimatedRobotPose pose = poseOpt.get();
            int tagCount = pose.targetsUsed.size();
            double totalDistance = 0.0;
            for (var target : pose.targetsUsed) {
                totalDistance += target.getBestCameraToTarget().getTranslation().getNorm();
            }
            double avgDistance = totalDistance / Math.max(1, tagCount);

            Telemetry.log(prefix + "LastTagCount", tagCount);
            Telemetry.log(prefix + "AvgTagDist_m", avgDistance);

            if (!isValidEstimate(pose, avgDistance)) {
                rejectedCounts[i]++;
                Telemetry.log(prefix + "RejectedCount", rejectedCounts[i]);
                continue;
            }

            double xyStdDev;
            double thetaStdDev;
            if (tagCount > 1) {
                xyStdDev = (0.10 * avgDistance * avgDistance) / tagCount;
                thetaStdDev = 0.20 * avgDistance * avgDistance;
            } else {
                xyStdDev = 0.50 * avgDistance * avgDistance;
                // Do not let noisy single-tag PnP heading pull the Pigeon2 gyro heading
                thetaStdDev = VisionConstants.kSingleTagThetaStdDevRad;
            }

            swerve.addVisionMeasurement(
                pose.estimatedPose.toPose2d(),
                pose.timestampSeconds,
                VecBuilder.fill(xyStdDev, xyStdDev, thetaStdDev)
            );
            acceptedCounts[i]++;
            Telemetry.log(prefix + "AcceptedCount", acceptedCounts[i]);
        }
    }
}
