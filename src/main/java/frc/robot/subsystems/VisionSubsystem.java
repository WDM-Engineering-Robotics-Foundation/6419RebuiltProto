package frc.robot.subsystems;

import java.util.List;
import java.util.Optional;

import javax.print.event.PrintJobAttributeEvent;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonUtils;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineResult;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static frc.robot.Constants.CameraConstants;

public class VisionSubsystem extends SubsystemBase {
    
    private PhotonCamera frontCamera;

    private PhotonPoseEstimator estimator;

    public VisionSubsystem() {
        frontCamera = new PhotonCamera(CameraConstants.FRONT_CAM_NAME);
        
        estimator = new PhotonPoseEstimator(AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark), 
            CameraConstants.FRONT_CAM_TRANSFORM
        );
    }

    @Override
    public void periodic() {
        List<PhotonPipelineResult> latest = frontCamera.getAllUnreadResults();
        if (latest.isEmpty()) return;
        PhotonPipelineResult result = latest.get(0);
        
        Optional<EstimatedRobotPose> visionEst = estimator.estimateCoprocMultiTagPose(result);
        if (visionEst.isEmpty()) {
            visionEst = estimator.estimateLowestAmbiguityPose(result);
        }
        if (visionEst.isEmpty()) return;
        Subsystems.driveTrain().addVisionMeasurement(visionEst.get().estimatedPose.toPose2d(), visionEst.get().timestampSeconds);
    }
}
