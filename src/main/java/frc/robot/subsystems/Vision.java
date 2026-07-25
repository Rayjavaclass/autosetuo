// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.ArrayList;
import java.util.Optional;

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
     * basic sanity filtering. Empty means "reject this frame".
     */
    public Optional<VisionMeasurement> getPoseEstimate(String cameraID) {
        PoseEstimate estimate = LimelightHelpers.getBotPoseEstimate_wpiBlue(cameraID);

        if (estimate == null || estimate.tagCount == 0) return Optional.empty();

        // Reject jumpy single-tag reads: too ambiguous, or too far to trust
        if (Constants.Vision.enableFiltering && estimate.tagCount == 1) {
            double ambiguity = estimate.rawFiducials.length > 0
                ? estimate.rawFiducials[0].ambiguity
                : 1.0;
            if (ambiguity > Constants.Vision.maxAmbiguity) return Optional.empty();
            if (estimate.avgTagDist > Constants.Vision.maxSingleTagDist) return Optional.empty();
        }

        // Dynamic std devs
        Matrix<N3, N1> stdDevs = null;
        if (Constants.Vision.enableDynamicStdDevs) {
            double factor = Math.pow(estimate.avgTagDist, 2.0) / estimate.tagCount;
            double linearStdDev = Constants.Vision.linearStdDevBaseline * factor;
            double angularStdDev = Constants.Vision.angularStdDevBaseline * factor;
            stdDevs = VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev);
        }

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
        return measurements;
    }

    @Override
    public void periodic() {}
}
