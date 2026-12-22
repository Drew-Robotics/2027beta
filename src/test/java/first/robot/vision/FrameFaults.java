// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import java.util.ArrayList;
import java.util.Optional;
import java.util.Random;
import org.opencv.core.Point;
import org.photonvision.PhotonCamera;
import org.photonvision.estimation.OpenCVHelp;
import org.photonvision.estimation.TargetModel;
import org.photonvision.estimation.VisionEstimation;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.fields.Field;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.numbers.N8;

// What is wrong with the camera, on top of VisionSim's own noise. A focal length or centre the
// estimators are told wrongly also spoils the coprocessor's solves, so those are redone here.
record FrameFaults(
    double focalScale,
    double centreShiftPx,
    double cornerSigmaPx,
    double outlierRate,
    double outlierSigmaPx,
    double jitterSigmaSeconds) {
  static final FrameFaults NONE = new FrameFaults(1, 0, 0, 0, 0, 0);

  static FrameFaults calibration(double focalScale, double centreShiftPx) {
    return new FrameFaults(focalScale, centreShiftPx, 0, 0, 0, 0);
  }

  static FrameFaults corners(double sigmaPx) {
    return new FrameFaults(1, 0, sigmaPx, 0, 0, 0);
  }

  // A whole tag's corners shifted together, as a wrong detection would be.
  static FrameFaults outliers(double rate, double sigmaPx) {
    return new FrameFaults(1, 0, 0, rate, sigmaPx, 0);
  }

  static FrameFaults jitter(double sigmaSeconds) {
    return new FrameFaults(1, 0, 0, 0, 0, sigmaSeconds);
  }

  record Calibration(Matrix<N3, N3> intrinsics, Matrix<N8, org.wpilib.math.numbers.N1> distortion) {
    static Optional<Calibration> of(PhotonCamera camera) {
      return camera
          .getCameraMatrix()
          .flatMap(k -> camera.getDistCoeffs().map(d -> new Calibration(k, d)));
    }
  }

  Calibration believed(Calibration actual) {
    var k = actual.intrinsics().copy();
    k.set(0, 0, k.get(0, 0) * focalScale);
    k.set(1, 1, k.get(1, 1) * focalScale);
    k.set(0, 2, k.get(0, 2) + centreShiftPx);
    k.set(1, 2, k.get(1, 2) + centreShiftPx);
    return new Calibration(k, actual.distortion());
  }

  PhotonPipelineResult apply(
      PhotonPipelineResult frame, Calibration believed, Field layout, Random random) {
    var metadata = frame.metadata;
    long capture =
        metadata.captureTimestampNanos
            + Math.round(random.nextGaussian() * jitterSigmaSeconds * 1e9);
    var targets = new ArrayList<PhotonTrackedTarget>();
    Optional<MultiTargetPNPResult> multiTag = frame.multitagResult;
    if (focalScale == 1 && centreShiftPx == 0 && cornerSigmaPx == 0 && outlierRate == 0) {
      targets.addAll(frame.targets);
    } else {
      var properties =
          new SimCameraProperties()
              .setCalibration(
                  (int) Math.round(2 * believed.intrinsics().get(0, 2) + 1),
                  (int) Math.round(2 * believed.intrinsics().get(1, 2) + 1),
                  believed.intrinsics(),
                  believed.distortion());
      for (var target : frame.targets) {
        targets.add(resolve(target, properties, random));
      }
      multiTag =
          VisionEstimation.estimateCamPosePNP(
                  properties.getIntrinsics(),
                  properties.getDistCoeffs(),
                  targets,
                  layout,
                  TargetModel.kAprilTag36h11)
              .filter(solve -> frame.multitagResult.isPresent())
              .map(
                  solve ->
                      new MultiTargetPNPResult(
                          solve, frame.multitagResult.orElseThrow().fiducialIDsUsed));
    }
    return new PhotonPipelineResult(
        metadata.sequenceID,
        capture,
        metadata.publishTimestampNanos,
        metadata.timeSinceLastPong,
        targets,
        multiTag);
  }

  // What the coprocessor would have sent had it only looked for these tags.
  static PhotonPipelineResult only(
      java.util.Set<Integer> tags, PhotonPipelineResult frame, Calibration believed, Field layout) {
    var targets =
        frame.targets.stream().filter(target -> tags.contains(target.getFiducialId())).toList();
    Optional<MultiTargetPNPResult> multiTag =
        targets.size() < 2
            ? Optional.empty()
            : VisionEstimation.estimateCamPosePNP(
                    believed.intrinsics(),
                    believed.distortion(),
                    targets,
                    layout,
                    TargetModel.kAprilTag36h11)
                .map(
                    solve ->
                        new MultiTargetPNPResult(
                            solve, targets.stream().map(t -> (short) t.getFiducialId()).toList()));
    return new PhotonPipelineResult(
        frame.metadata.sequenceID,
        frame.metadata.captureTimestampNanos,
        frame.metadata.publishTimestampNanos,
        frame.metadata.timeSinceLastPong,
        targets,
        multiTag);
  }

  // PhotonCameraSim.process's own steps for one tag.
  private PhotonTrackedTarget resolve(
      PhotonTrackedTarget target, SimCameraProperties properties, Random random) {
    double shiftX = 0;
    double shiftY = 0;
    if (random.nextDouble() < outlierRate) {
      shiftX = random.nextGaussian() * outlierSigmaPx;
      shiftY = random.nextGaussian() * outlierSigmaPx;
    }
    var corners = OpenCVHelp.cornersToPoints(target.getDetectedCorners());
    for (int i = 0; i < corners.length; i++) {
      corners[i] =
          new Point(
              corners[i].x + shiftX + random.nextGaussian() * cornerSigmaPx,
              corners[i].y + shiftY + random.nextGaussian() * cornerSigmaPx);
    }
    var box = OpenCVHelp.getMinAreaRect(corners);
    var boxCorners = new Point[4];
    box.points(boxCorners);
    var rotation = properties.getPixelRot(box.center);
    var solve =
        OpenCVHelp.solvePNP_SQUARE(
                properties.getIntrinsics(),
                properties.getDistCoeffs(),
                TargetModel.kAprilTag36h11.vertices,
                corners)
            .orElseThrow();
    return new PhotonTrackedTarget(
        -Math.toDegrees(rotation.getZ()),
        -Math.toDegrees(rotation.getY()),
        properties.getContourAreaPercent(corners),
        Math.toDegrees(rotation.getX()),
        target.getFiducialId(),
        target.getDetectedObjectClassID(),
        target.getDetectedObjectConfidence(),
        solve.best,
        solve.alt,
        solve.ambiguity,
        OpenCVHelp.pointsToCorners(boxCorners),
        OpenCVHelp.pointsToCorners(corners));
  }
}
