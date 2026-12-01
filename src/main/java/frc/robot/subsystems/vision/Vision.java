// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot.subsystems.vision;

import static frc.robot.subsystems.vision.VisionConstants.angularStdDevBaseline;
import static frc.robot.subsystems.vision.VisionConstants.angularStdDevMegatag2Factor;
import static frc.robot.subsystems.vision.VisionConstants.aprilTagLayout;
import static frc.robot.subsystems.vision.VisionConstants.cameraStdDevFactors;
import static frc.robot.subsystems.vision.VisionConstants.linearStdDevBaseline;
import static frc.robot.subsystems.vision.VisionConstants.linearStdDevMegatag2Factor;
import static frc.robot.subsystems.vision.VisionConstants.maxAmbiguity;
import static frc.robot.subsystems.vision.VisionConstants.maxZError;
import static frc.robot.subsystems.vision.VisionConstants.pipelineSwitching;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.Status;
import frc.robot.subsystems.vision.VisionIO.PoseObservationType;
import frc.robot.util.AllianceFlipUtil;
import frc.robot.util.statusableUtils.Statusable;
import java.util.LinkedList;
import java.util.List;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Vision extends SubsystemBase implements Statusable {
  private final VisionConsumer consumer;
  private final TimelessVisionConsumer targetSpaceConsumer;
  private final VisionIO[] io;
  private final VisionIOInputsAutoLogged[] inputs;
  private final Alert[] disconnectedAlerts;
  private boolean hasAcceptedTarget;

  public Vision(
      VisionConsumer consumer, TimelessVisionConsumer targetSpaceConsumer, VisionIO... io) {
    this.consumer = consumer;
    this.targetSpaceConsumer = targetSpaceConsumer;
    this.io = io;
    setName("Subsystems/Vision");
    // Initialize inputs
    this.inputs = new VisionIOInputsAutoLogged[io.length];
    for (int i = 0; i < inputs.length; i++) {
      inputs[i] = new VisionIOInputsAutoLogged();
    }

    hasAcceptedTarget = false;

    // Initialize disconnected alerts
    this.disconnectedAlerts = new Alert[io.length];
    for (int i = 0; i < inputs.length; i++) {
      disconnectedAlerts[i] =
          new Alert(
              "Subsystems/Vision camera " + Integer.toString(i) + " is disconnected.",
              AlertType.kWarning);
    }
  }

  /**
   * Returns the X angle to the best target, which can be used for simple servoing with vision.
   *
   * @param cameraIndex The index of the camera to use.
   */
  @AutoLogOutput(key = "Subsystems/Vision/CameraReadTx")
  public Rotation2d getTargetX(int cameraIndex) {
    return inputs[cameraIndex].latestTargetObservation.tx();
  }

  @Override
  public void periodic() {
    for (int i = 0; i < io.length; i++) {
      io[i].updateInputs(inputs[i]);
      Logger.processInputs("Vision/Camera" + Integer.toString(i), inputs[i]);
    }

    // Initialize logging values
    List<Pose3d> allTagPoses = new LinkedList<>();
    List<Pose3d> allRobotPoses = new LinkedList<>();
    List<Pose3d> allRobotPosesAccepted = new LinkedList<>();
    List<Pose3d> allRobotPosesRejected = new LinkedList<>();

    // Loop over cameras
    for (int cameraIndex = 0; cameraIndex < io.length; cameraIndex++) {
      // Update disconnected alert
      disconnectedAlerts[cameraIndex].set(!inputs[cameraIndex].connected);

      // Initialize logging values
      List<Pose3d> tagPoses = new LinkedList<>();
      List<Pose3d> robotPoses = new LinkedList<>();
      List<Pose3d> robotPosesAccepted = new LinkedList<>();
      List<Pose3d> robotPosesRejected = new LinkedList<>();

      // Add tag poses
      for (int tagId : inputs[cameraIndex].tagIds) {
        var tagPose = aprilTagLayout.getTagPose(tagId);
        if (tagPose.isPresent()) {
          tagPoses.add(tagPose.get());
        }
      }

      // Loop over pose observations
      for (var observation : inputs[cameraIndex].poseObservations) {
        // Check whether to reject pose
        boolean rejectPose =
            observation.tagCount() == 0 // Must have at least one tag
                || (observation.tagCount() == 1
                    && observation.ambiguity() > maxAmbiguity) // Cannot be
                // high
                // ambiguity
                || Math.abs(observation.pose().getZ())
                    > maxZError // Must have realistic Z coordinate

                // Must be within the field boundaries
                || observation.pose().getX() < 0.0
                || observation.pose().getX() > aprilTagLayout.getFieldLength()
                || observation.pose().getY() < 0.0
                || observation.pose().getY() > aprilTagLayout.getFieldWidth();
                // || observation.type() == PoseObservationType.MEGATAG_2; // Temporary until we figure out

        if (rejectPose) {
            if (observation.tagCount() == 1 && observation.ambiguity() > maxAmbiguity) {
                Logger.recordOutput("Subsystems/Vision/rejectionReason", "Ambiguity too high");
            } else if (Math.abs(observation.pose().getZ()) > maxZError) {
                Logger.recordOutput("Subsystems/Vision/rejectionReason", "Z error");
            } else if (observation.pose().getX() < 0.0 || observation.pose().getX() > aprilTagLayout.getFieldLength() || observation.pose().getY() < 0.0 || observation.pose().getY() > aprilTagLayout.getFieldWidth()) {
                Logger.recordOutput("Subsystems/Vision/rejectionReason", "Outside bounds");
            } else {
                Logger.recordOutput("Subsystems/Vision/rejectionReason", "I have no clue man");
            }
        }

        // Add pose to log
        robotPoses.add(observation.pose());
        if (rejectPose) {
          robotPosesRejected.add(observation.pose());
        } else {
          robotPosesAccepted.add(observation.pose());
          hasAcceptedTarget = true;
        }

        // Skip if rejected
        if (rejectPose) {
          continue;
        }

        // Calculate standard deviations
        double stdDevFactor =
            Math.pow(observation.averageTagDistance(), 2.0) / observation.tagCount();
        double linearStdDev = linearStdDevBaseline * stdDevFactor;
        double angularStdDev = angularStdDevBaseline * stdDevFactor;
        if (observation.type() == PoseObservationType.MEGATAG_2) {
          linearStdDev *= linearStdDevMegatag2Factor;
          angularStdDev *= angularStdDevMegatag2Factor;
        }
        if (cameraIndex < cameraStdDevFactors.length) {
          linearStdDev *= cameraStdDevFactors[cameraIndex];
          angularStdDev *= cameraStdDevFactors[cameraIndex];
        }

        // Send vision observation
        consumer.accept(
            observation.pose().toPose2d(),
            observation.timestamp(),
            VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev));
      }

      // Log camera datadata
      Logger.recordOutput(
          "Subsystems/Vision/Camera" + Integer.toString(cameraIndex) + "/TagPoses",
          tagPoses.toArray(new Pose3d[tagPoses.size()]));
      Logger.recordOutput(
          "Subsystems/Vision/Camera" + Integer.toString(cameraIndex) + "/RobotPoses",
          robotPoses.toArray(new Pose3d[robotPoses.size()]));
      Logger.recordOutput(
          "Subsystems/Vision/Camera" + Integer.toString(cameraIndex) + "/RobotPosesAccepted",
          robotPosesAccepted.toArray(new Pose3d[robotPosesAccepted.size()]));
      Logger.recordOutput(
          "Subsystems/Vision/Camera" + Integer.toString(cameraIndex) + "/RobotPosesRejected",
          robotPosesRejected.toArray(new Pose3d[robotPosesRejected.size()]));
      allTagPoses.addAll(tagPoses);
      allRobotPoses.addAll(robotPoses);
      allRobotPosesAccepted.addAll(robotPosesAccepted);
      allRobotPosesRejected.addAll(robotPosesRejected);
    }

    // Update Botpose_targetspace
    Pose2d targetspaceObservation = getTagRelativePose();
    if (!(targetspaceObservation.getX() == 0 || targetspaceObservation.getY() == 0)) {
      double stdDevFactor =
          targetspaceObservation.getX() * targetspaceObservation.getX()
              + targetspaceObservation.getY() * targetspaceObservation.getY();
      double linearStdDev = linearStdDevBaseline * stdDevFactor;
      double angularStdDev = angularStdDevBaseline * stdDevFactor;
      targetSpaceConsumer.accept(
          targetspaceObservation, VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev));
    }
    // Log summary data
    Logger.recordOutput(
        "Subsystems/Vision/Summary/TagPoses", allTagPoses.toArray(new Pose3d[allTagPoses.size()]));
    Logger.recordOutput(
        "Subsystems/Vision/Summary/RobotPoses",
        allRobotPoses.toArray(new Pose3d[allRobotPoses.size()]));
    Logger.recordOutput(
        "Subsystems/Vision/Summary/RobotPosesAccepted",
        allRobotPosesAccepted.toArray(new Pose3d[allRobotPosesAccepted.size()]));
    Logger.recordOutput(
        "Subsystems/Vision/Summary/RobotPosesRejected",
        allRobotPosesRejected.toArray(new Pose3d[allRobotPosesRejected.size()]));
  }

  @FunctionalInterface
  public static interface VisionConsumer {
    public void accept(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs);
  }

  @FunctionalInterface
  public static interface TimelessVisionConsumer {
    public void accept(Pose2d visionRobotPoseMeters, Matrix<N3, N1> visionMeasurementStdDevs);
  }

  public void setPipeline(int pipeline, int cameraIndex) {
    if(!pipelineSwitching.get()){
      return;
    }
    io[cameraIndex].setPipeline(pipeline);
  }

  public int getPipeline(int cameraIndex) {
    return io[cameraIndex].getPipeline();
  }

  public void resetPipeline(int cameraIndex) {
    io[cameraIndex].resetPipeline();
  }

  @AutoLogOutput(key = "Subsystems/Vision/Tag-RelativePose")
  public Pose2d getTagRelativePose(int cameraIndex) {
    return io[cameraIndex].getTagRelativePose();
  }

  // Average Pose
  // May have some issues with the rotation code.
  @AutoLogOutput(key = "Subsystems/Vision/relative_pose")
  public Pose2d getTagRelativePose() {
    int validTags = 0;
    Translation2d translation2d = new Translation2d();
    double rotation = 0;
    for (VisionIO targetIO : io) {
      Pose2d ioPose = targetIO.getTagRelativePose();
      if (ioPose.equals(new Pose2d())) {
        continue;
      }
      validTags++;
      translation2d = translation2d.plus(ioPose.getTranslation());
      rotation += ioPose.getRotation().getRadians();
    }
    // catch for no valid tags
    return (validTags == 0
        ? new Pose2d()
        : new Pose2d(translation2d.div(validTags), new Rotation2d(rotation / validTags)));
  }

  // If any of the cameras are disconnected, returns ERROR. If all of the cameras
  // are connected and at least one sees an AprilTag, returns OK. If all are connected
  // but none see an AprilTag, returns WARNING.
  @Override
  public Status getStatus() {
    for (VisionIOInputsAutoLogged camera : inputs) {
      if (!camera.connected) {
        Logger.recordOutput("Debug/Subsystems/Vision/error", "cameraDisconnected");
        return Status.ERROR;
      }
    }
    for (VisionIOInputsAutoLogged camera : inputs) {
      if (camera.hasSeenTarget) {
        return Status.OK;
      }
    }
    if (!hasAcceptedTarget) {
      Logger.recordOutput("Debug/Subsystems/Vision/warning", "Has Not Accepted Target");
      return Status.WARNING;
    }
    return Status.WARNING;
  }

  public double getTx(int IOIndex) {
    return io[IOIndex].getTx();
  }
}
