// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.ArrayList;
import java.util.Optional;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.LimelightHelpers;
import frc.robot.Utilities;

public class Vision extends SubsystemBase {
    public Vision() {}

    public Optional<Pose2d> getPoseEstimate(String cameraID) {
        if (LimelightHelpers.getFiducialID(cameraID) == -1) return Optional.empty();

        Pose2d estimate = Utilities.getAlliance() == Alliance.Red ?
            LimelightHelpers.getBotPose2d_wpiRed(cameraID) :
            LimelightHelpers.getBotPose2d_wpiBlue(cameraID);

        return Optional.of(estimate);
    }

    public ArrayList<Optional<Pose2d>> getPoseEstimates() {
        String[] camIDs = {
            Constants.Vision.leftCamID,
            Constants.Vision.rightCamID
        };

        ArrayList<Optional<Pose2d>> estimates = new ArrayList<>();

        for (String camID : camIDs) {
            estimates.add(getPoseEstimate(camID));
        }

        return estimates;
    }

    @Override
    public void periodic() {}
}
