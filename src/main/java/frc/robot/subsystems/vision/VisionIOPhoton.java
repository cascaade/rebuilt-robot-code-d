package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.*;
import frc.robot.subsystems.vision.VisionConstants.CameraConfig;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;

import java.util.*;

public class VisionIOPhoton implements VisionIO {
    private final PhotonCamera camera;
    private final Transform3d robotToCamera;

    public VisionIOPhoton(String name, Transform3d robotToCamera) {
        this.camera = new PhotonCamera(name);
        this.robotToCamera = robotToCamera;
    }

    public VisionIOPhoton(CameraConfig config) {
        this(config.name(), config.robotToCamera());
    }

    private void processMultitagResult(
        PhotonPipelineResult result,
        Set<Short> tagIds,
        List<PoseObservation> poseObservations
    ) {
        var multitagResult = result.multitagResult.get();

        Transform3d fieldToCamera = multitagResult.estimatedPose.best;
        Transform3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());
        Pose3d robotPose = new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation());

        double totalTagDistance = 0.0;
        for (var target : result.targets) {
            totalTagDistance += target.bestCameraToTarget.getTranslation().getNorm();
        }

        tagIds.addAll(multitagResult.fiducialIDsUsed);
        poseObservations.add(
            new PoseObservation(
                result.getTimestampSeconds(), // Timestamp
                robotPose, // 3D pose estimate
                multitagResult.estimatedPose.ambiguity, // Ambiguity
                multitagResult.fiducialIDsUsed.size(), // Tag count
                totalTagDistance / result.targets.size(), // Average tag distance
                PoseObservationType.PHOTONVISION
            )
        );
    }

    private void processSingleTagResult(
        PhotonPipelineResult result,
        Set<Short> tagIds,
        List<PoseObservation> poseObservations
    ) {
        var target = result.targets.get(0);

        var tagPose = VisionConstants.aprilTagLayout.getTagPose(target.fiducialId);
        if (tagPose.isPresent()) {

            Transform3d fieldToTarget = new Transform3d(
                tagPose.get().getTranslation(),
                tagPose.get().getRotation()
            );
            Transform3d cameraToTarget = target.bestCameraToTarget;

            Transform3d fieldToCamera = fieldToTarget.plus(cameraToTarget.inverse());
            Transform3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());

            Pose3d robotPose = new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation());

            tagIds.add((short) target.fiducialId);
            poseObservations.add(
                new PoseObservation(
                    result.getTimestampSeconds(), // Timestamp
                    robotPose, // 3D pose estimate
                    target.poseAmbiguity, // Ambiguity
                    1, // Tag count
                    cameraToTarget.getTranslation().getNorm(), // Average tag distance
                    PoseObservationType.PHOTONVISION
                )
            );
        }
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        inputs.connected = camera.isConnected();

        Set<Short> tagIds = new HashSet<>();
        List<PoseObservation> poseObservations = new LinkedList<>();

        for (PhotonPipelineResult result : camera.getAllUnreadResults()) {
            if (result.hasTargets()) {
                inputs.latestTargetObservation = new TargetObservation(
                    Rotation2d.fromDegrees(result.getBestTarget().getYaw()),
                    Rotation2d.fromDegrees(result.getBestTarget().getPitch())
                );
            } else {
                inputs.latestTargetObservation = new TargetObservation(Rotation2d.kZero, Rotation2d.kZero);
            }

            if (result.multitagResult.isPresent()) {
                processMultitagResult(result, tagIds, poseObservations);
            } else if (!result.targets.isEmpty()) {
                processSingleTagResult(result, tagIds, poseObservations);
            }
        }

        inputs.poseObservations = new PoseObservation[poseObservations.size()];
        for (int i = 0; i < poseObservations.size(); i++) {
            inputs.poseObservations[i] = poseObservations.get(i);
        }

        inputs.tagIds = new int[tagIds.size()];
        int i = 0;
        for (int id : tagIds) {
            inputs.tagIds[i++] = id;
        }
    }
}
