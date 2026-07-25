// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.ArrayList;
import java.util.Optional;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.LimelightHelpers;
import frc.robot.LimelightHelpers.PoseEstimate;

public class Vision extends SubsystemBase {
    public record VisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {}

    public Vision() {}

    /**
     * Reads a MegaTag-1 estimate from one camera and returns it only if it passes
     * basic sanity filtering. Empty means "reject this frame". Logs the raw values
     * and the accept/reject decision under Vision/{cameraID}/... for debugging.
     */
    public Optional<VisionMeasurement> getPoseEstimate(String cameraID) {
        String key = "Vision/" + cameraID;
        boolean hasTarget = LimelightHelpers.getTV(cameraID);
        Logger.recordOutput(key + "/HasTarget", hasTarget);

        PoseEstimate estimate = LimelightHelpers.getBotPoseEstimate_wpiBlue(cameraID);

        if (estimate == null || estimate.tagCount == 0) {
            Logger.recordOutput(key + "/Accepted", false);
            Logger.recordOutput(key + "/RejectReason", "no tags");
            Logger.recordOutput(key + "/TagCount", 0);
            return Optional.empty();
        }

        // Always log the raw inputs so we can see why a frame was accepted or not.
        double ambiguity = estimate.rawFiducials.length > 0 ? estimate.rawFiducials[0].ambiguity : 1.0;
        Logger.recordOutput(key + "/TagCount", estimate.tagCount);
        Logger.recordOutput(key + "/AvgTagDist", estimate.avgTagDist);
        Logger.recordOutput(key + "/Ambiguity", ambiguity);
        Logger.recordOutput(key + "/RawPose", estimate.pose);

        // Reject jumpy single-tag reads: too ambiguous, or too far to trust.
        if (Constants.Vision.enableFiltering && estimate.tagCount == 1) {
            if (ambiguity > Constants.Vision.maxAmbiguity) {
                Logger.recordOutput(key + "/Accepted", false);
                Logger.recordOutput(key + "/RejectReason", "ambiguity");
                return Optional.empty();
            }
            if (estimate.avgTagDist > Constants.Vision.maxSingleTagDist) {
                Logger.recordOutput(key + "/Accepted", false);
                Logger.recordOutput(key + "/RejectReason", "single tag too far");
                return Optional.empty();
            }
        }

        // Dynamic std devs.
        Matrix<N3, N1> stdDevs = null;
        double linearStdDev = 0.0;
        if (Constants.Vision.enableDynamicStdDevs) {
            double factor = Math.pow(estimate.avgTagDist, 2.0) / estimate.tagCount;
            linearStdDev = Constants.Vision.linearStdDevBaseline * factor;
            double angularStdDev = Constants.Vision.angularStdDevBaseline * factor;
            stdDevs = VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev);
        }

        Logger.recordOutput(key + "/Accepted", true);
        Logger.recordOutput(key + "/RejectReason", "");
        Logger.recordOutput(key + "/LinearStdDev", linearStdDev);
        Logger.recordOutput(key + "/AcceptedPose", estimate.pose);

        return Optional.of(new VisionMeasurement(
            estimate.pose,
            estimate.timestampSeconds,
            stdDevs));
    }

    public ArrayList<VisionMeasurement> getPoseEstimates() {
        String[] camIDs = {
            Constants.Vision.leftCamID,
            Constants.Vision.rightCamID
        };

        ArrayList<VisionMeasurement> measurements = new ArrayList<>();
        for (String camID : camIDs) {
            getPoseEstimate(camID).ifPresent(measurements::add);
        }
        Logger.recordOutput("Vision/AcceptedCount", measurements.size());
        return measurements;
    }

    @Override
    public void periodic() {}
}
