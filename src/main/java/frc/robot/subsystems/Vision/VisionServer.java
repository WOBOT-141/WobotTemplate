package frc.robot.subsystems.Vision;

import java.util.ArrayList;
import java.util.Optional;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.VisionServerConstants;
import frc.robot.subsystems.Vision.Detections.DetectionList;
import frc.robot.subsystems.Vision.Detections.IDetection;
import frc.robot.subsystems.Vision.Detections.NullDetection;
import frc.robot.subsystems.Vision.Detections.ObjectType;

public class VisionServer extends SubsystemBase {

    PhotonCamera camera;
    int tagID;
    boolean hasTargets;
    PhotonPipelineResult results;

    DetectionList[] m_detections_Apriltag;
    private AprilTagFieldLayout m_aprilTagFieldLayout;

    String taginfomationTosmartDashboardString; //

    public VisionServer() {
        // Initialize the PhotonVision server here
        camera = new PhotonCamera("PC_Camera");

        m_detections_Apriltag = new DetectionList[VisionServerConstants.NumberOfCameras];
        for (int i = 0; i < m_detections_Apriltag.length; ++i) {
            m_detections_Apriltag[i] = new DetectionList(ObjectType.APRILTAG, VisionServerConstants.NumberOfTags);
        }

    }

    public Void getTagID(int tagID, PhotonPipelineResult result) { // IDetection type in old // Look for photonUtils
        // looks through targtes litds
        for (int i = 0; i < result.getTargets().size(); i++) {
            if (result.getTargets().get(i).getFiducialId() == tagID) {
                // return result.getTargets().get(i);
            }
        }
        return null;
        // double distance; //testing
        // camea = d.calculateDistanceToTargetMeters(); // testing

        // Calculate robot's field relative pose

    }

    public DetectionList[] getApriltagDetectionLists() {
        return m_detections_Apriltag;
    }

    public void getBestTarget(PhotonPipelineResult result) {
        if (result.hasTargets()) {
            PhotonTrackedTarget bestTarget = result.getBestTarget();
            tagID = bestTarget.getFiducialId();
            taginfomationTosmartDashboardString = bestTarget.toString();
            // You can also get other information about the target here
        }
    }

    public boolean hasTargets() {
        return hasTargets;
    }

    @AutoLogOutput(key = "VisionServer/getTagPose/")
    public Pose2d getTagPose() {
        IDetection detection = getApriltagDetectionLists()[0].getDetection(0);
        if (detection == NullDetection.Instance) {
            // The console print spam has been completely removed from here
            return getTagPose(NullDetection.Instance.getId());
        }

        return getTagPose(detection.getId());
    }

    public Pose2d getTagPose(int tagID) {
        Optional<Pose3d> pose = m_aprilTagFieldLayout.getTagPose(tagID);

        if (pose.isEmpty()) {
            return new Pose2d(0.0, 0.0, new Rotation2d(0.0));
        }

        Pose3d p3 = pose.get();
        Pose2d p2 = p3.toPose2d();
        Logger.recordOutput("VisionPose", p2);
        return p2;
    }

    public ArrayList<IDetection> getAllDetectedTagsDetections() {
        ArrayList<IDetection> poseList = new ArrayList<>();
        for (DetectionList detection_list : getApriltagDetectionLists()) {
            for (int i = 0; i < detection_list.getSize(); i++) {
                IDetection currentDetection = detection_list.getDetection(i);
                if (currentDetection != NullDetection.Instance) {
                    poseList.add(currentDetection);
                }
            }
        }
        return poseList;
    }

    public ArrayList<Pose2d> getAllDetectedTagsPose() {
        ArrayList<Pose2d> poseList = new ArrayList<>();
        for (DetectionList detection_list : getApriltagDetectionLists()) {
            for (int i = 0; i < detection_list.getSize(); i++) {
                IDetection currentDetection = detection_list.getDetection(i);
                if (currentDetection != NullDetection.Instance) {
                    poseList.add(getTagPose(currentDetection.getId()));
                }
            }
        }
        return poseList;
    }

    public ArrayList<Double> getAllDetectedTagsDistance() {
        ArrayList<Double> distanceList = new ArrayList<>();
        for (DetectionList detection_list : getApriltagDetectionLists()) {
            for (int i = 0; i < detection_list.getSize(); i++) {
                IDetection currentDetection = detection_list.getDetection(i);
                if (currentDetection != NullDetection.Instance) {
                    distanceList.add(currentDetection.getDistance());
                }
            }
        }
        return distanceList;
    }

    public ArrayList<Double> getAllDetectedTagsYaw() {
        ArrayList<Double> distanceList = new ArrayList<>();
        for (DetectionList detection_list : getApriltagDetectionLists()) {
            for (int i = 0; i < detection_list.getSize(); i++) {
                IDetection currentDetection = detection_list.getDetection(i);
                if (currentDetection != NullDetection.Instance) {
                    distanceList.add(currentDetection.getYaw());
                }
            }
        }
        return distanceList;
    }

    public ArrayList<Double> getAllDetectedTagsBearing() {
        ArrayList<Double> distanceList = new ArrayList<>();
        for (DetectionList detection_list : getApriltagDetectionLists()) {
            for (int i = 0; i < detection_list.getSize(); i++) {
                IDetection currentDetection = detection_list.getDetection(i);
                if (currentDetection != NullDetection.Instance) {
                    distanceList.add(currentDetection.getBearing());
                }
            }
        }
        return distanceList;
    }

    public Pose2d getSimulatedRobotPose() {
        int tagToFind = (int) SmartDashboard.getNumber("SimVision/TagID", 3);
        double distFromTag = SmartDashboard.getNumber("SimVision/Distance_in", 72.0);
        double angleFromTag = SmartDashboard.getNumber("SimVision/Angle_deg", 30.0);
        double robotBearing = SmartDashboard.getNumber("SimVision/RobotBearing_deg", 10.0);

        Optional<Pose3d> tagPoseOptional = m_aprilTagFieldLayout.getTagPose(tagToFind);
        if (tagPoseOptional.isEmpty()) {
            return null;
        }

        Pose2d tagPose = tagPoseOptional.get().toPose2d();

        double distanceMeters = Units.inchesToMeters(distFromTag);
        double bearingRadians = Units.degreesToRadians(-angleFromTag);

        double tagYawRadians = Units.degreesToRadians(robotBearing);

        Rotation2d relativeRotation = new Rotation2d(Math.PI + tagYawRadians);

        Transform2d cameraToTag = new Transform2d(
                distanceMeters * Math.cos(bearingRadians),
                distanceMeters * Math.sin(bearingRadians),
                relativeRotation);

        Pose2d finalPose = tagPose.transformBy(cameraToTag.inverse());
        Logger.recordOutput("SimulatedRobotPose", finalPose);
        return finalPose;
    }

    public ArrayList<Pose2d> getEstimatedRobotPoseFromList() {
        ArrayList<Pose2d> poseList = new ArrayList<>();

        ArrayList<IDetection> detections = getAllDetectedTagsDetections();
        ArrayList<Pose2d> tagPoses = getAllDetectedTagsPose();

        for (int i = 0; i < detections.size(); i++) {
            IDetection detection = detections.get(i);
            Pose2d tagPose = tagPoses.get(i);

            double distanceMeters = Units.inchesToMeters(detection.getDistance());
            double bearingRadians = Units.degreesToRadians(-detection.getBearing());

            double tagYawRadians = Units.degreesToRadians(detection.getYaw());

            Rotation2d relativeRotation = new Rotation2d(Math.PI + tagYawRadians);

            Transform2d cameraToTag = new Transform2d(
                    distanceMeters * Math.cos(bearingRadians),
                    distanceMeters * Math.sin(bearingRadians),
                    relativeRotation);

            Pose2d cameraPose = tagPose.transformBy(cameraToTag.inverse());

            Transform2d robotToCamera = new Transform2d(
                    new Translation2d(Units.inchesToMeters(-4.0), 0.0),
                    new Rotation2d(0.0));

            poseList.add(cameraPose.transformBy(robotToCamera.inverse()));
        }
        return poseList;
    }

    public Pose2d getEstimatedRobotPose(double gyroAngle) {
        IDetection detection = getClosestDetection();
        if (detection == NullDetection.Instance) {
            return null;
        }

        Optional<Pose3d> tagPoseOptional = m_aprilTagFieldLayout.getTagPose(detection.getId());
        if (tagPoseOptional.isEmpty()) {
            return null;
        }

        Pose2d tagPose = tagPoseOptional.get().toPose2d();

        double distanceMeters = Units.inchesToMeters(detection.getDistance());
        double bearingRadians = Units.degreesToRadians(-detection.getBearing());

        double tagYawRadians = Units.degreesToRadians(detection.getYaw());

        Rotation2d relativeRotation = new Rotation2d(Math.PI + tagYawRadians);

        Transform2d cameraToTag = new Transform2d(
                distanceMeters * Math.cos(bearingRadians),
                distanceMeters * Math.sin(bearingRadians),
                relativeRotation);

        Pose2d cameraPose = tagPose.transformBy(cameraToTag.inverse());

        Transform2d robotToCamera = new Transform2d(
                new Translation2d(Units.inchesToMeters(-4.0), 0.0),
                new Rotation2d(0.0));

        return cameraPose.transformBy(robotToCamera.inverse());
    }

    public int getClosestSimTagID() {
        return (int) SmartDashboard.getNumber("SimVision/TagID", 3);
    }

    public IDetection getClosestDetection() {
        IDetection closestDetection = NullDetection.Instance;
        for (DetectionList detection_list : m_detections_Apriltag) {
            for (int i = 0; i < detection_list.getSize(); i++) {
                IDetection currentDetection = detection_list.getDetection(i);
                if (currentDetection.getDistance() < closestDetection.getDistance()) {
                    closestDetection = currentDetection;
                }
            }
        }

        return closestDetection;
    }

    @Override
    public void periodic() {
        // This method will be called once per scheduler run
        results = camera.getLatestResult();
        hasTargets = results.hasTargets(); // returns none if no targets
        SmartDashboard.putBoolean("Has Targets vision photon", hasTargets);
        if (hasTargets) {
            PhotonTrackedTarget bestTarget = results.getBestTarget();
            var multiTag = results.getMultiTagResult();
            // tagID = bestTarget.getFiducialId();
            taginfomationTosmartDashboardString = multiTag.toString();
            // System.out.print(bestTarget);
            // // if (!hasTargets) {
            // // return;
            SmartDashboard.putNumber("atagID Photon", tagID);
            System.out.println(taginfomationTosmartDashboardString);
            // m_controller.setRumble(RumbleType.kBothRumble, .6);

        }

        // }
        // results.getTargets().forEach(target -> {
        // tagID = target.getFiducialId();
        // target.getBestCameraToTarget().getTranslation().getMeasureX();
        // target.getBestCameraToTarget().getRotation(); // returns the translation
        // vector from the camera to the target
        // // You can also get other information about the target here
        // });

    }

}
