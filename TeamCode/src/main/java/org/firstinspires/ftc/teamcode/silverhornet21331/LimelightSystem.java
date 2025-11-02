package org.firstinspires.ftc.teamcode.silverhornet21331;


import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.List;

/**
 * LimelightSystem
 * Author: Silver Hornet Team 21331
 * Description: Provides AprilTag detection, distance estimation, and pose retrieval via Limelight 3A.
 */
public class LimelightSystem {

    private static final double LIMELIGHT_MOUNT_ANGLE_DEGREES = 27;
    private static final double LIMELIGHT_HEIGHT_INCHES = 10.4724;
    private static final double APRILTAG_HEIGHT_INCHES = 29.5;

    private final Limelight3A limelight;

    public LimelightSystem(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
    }

    public void start() {
        limelight.start();
    }

    public int getTagId() {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            List<LLResultTypes.FiducialResult> detections = result.getFiducialResults();
            if (!detections.isEmpty()) return detections.get(0).getFiducialId();
        }
        return -1;
    }

    public double getTargetDistance() {
        limelight.pipelineSwitch(0);
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            double angleToGoalDegrees = LIMELIGHT_MOUNT_ANGLE_DEGREES + result.getTy();
            double angleToGoalRadians = Math.toRadians(angleToGoalDegrees);
            return (APRILTAG_HEIGHT_INCHES - LIMELIGHT_HEIGHT_INCHES) / Math.tan(angleToGoalRadians);
        }
        return -1;
    }

    public Pose3D getBotPose3d() {
        limelight.pipelineSwitch(1);
        LLResult result = limelight.getLatestResult();
        return (result != null && result.isValid()) ? result.getBotpose() : null;
    }
}
