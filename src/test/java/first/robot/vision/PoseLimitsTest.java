// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

class PoseLimitsTest {
  private static final PoseLimits LIMITS = VisionConstants.VISION.poseLimits();
  private static final Transform3d AT_CENTRE = new Transform3d();

  // Half of 16.541 by 8.0692, plus half a metre.
  private static final double X_LIMIT = 8.7705;
  private static final double Y_LIMIT = 4.5346;
  private static final double JUST = 0.001;

  @ParameterizedTest
  @CsvSource({
    "9.2705, 0, OutsideField",
    "-9.2705, 0, OutsideField",
    "0, 5.0346, OutsideField",
    "0, -5.0346, OutsideField",
    "8.5705, 0, ''",
    "-8.5705, 0, ''",
    "0, 4.3346, ''",
    "0, -4.3346, ''",
  })
  void aPoseAMetrePastAWallIsOutsideTheFieldAndThreeTenthsIsNot(
      double x, double y, String reason) {
    assertEquals(reason, LIMITS.reason(at(x, y, 0), AT_CENTRE, tagsAt(x, y, 0, 3.0)));
  }

  @ParameterizedTest
  @CsvSource({
    X_LIMIT + JUST + ", 0, OutsideField",
    X_LIMIT - JUST + ", 0, ''",
    -X_LIMIT - JUST + ", 0, OutsideField",
    -X_LIMIT + JUST + ", 0, ''",
    "0, " + (Y_LIMIT + JUST) + ", OutsideField",
    "0, " + (Y_LIMIT - JUST) + ", ''",
    "0, " + (-Y_LIMIT - JUST) + ", OutsideField",
    "0, " + (-Y_LIMIT + JUST) + ", ''",
  })
  void theFieldEdgeIsHalfAMetrePastEachWall(double x, double y, String reason) {
    assertEquals(reason, LIMITS.reason(at(x, y, 0), AT_CENTRE, tagsAt(x, y, 0, 3.0)));
  }

  @ParameterizedTest
  @CsvSource({
    "1.5, OffTheFloor",
    "-1.0, OffTheFloor",
    "0.1, ''",
    "1.001, OffTheFloor",
    "0.999, ''",
    "-0.501, OffTheFloor",
    "-0.499, ''",
  })
  void aPoseHigherThanAMetreOrLowerThanHalfAMetreIsOffTheFloor(double z, String reason) {
    assertEquals(reason, LIMITS.reason(at(0, 0, z), AT_CENTRE, tagsAt(0, 0, z, 3.0)));
  }

  @ParameterizedTest
  @CsvSource({
    "8.0, TagsTooFar",
    "3.0, ''",
    "6.001, TagsTooFar",
    "5.999, ''",
  })
  void tagsMoreThanSixMetresAwayOnAverageAreTooFar(double distance, String reason) {
    assertEquals(reason, LIMITS.reason(at(0, 0, 0), AT_CENTRE, tagsAt(0, 0, 0, distance)));
  }

  @Test
  void theDistanceIsTheMeanOverTheTagsUsed() {
    var tags = List.of(tagAhead(0, 0, 0, 5.0), tagAhead(0, 0, 0, 7.2));

    assertEquals("TagsTooFar", LIMITS.reason(at(0, 0, 0), AT_CENTRE, tags));
  }

  @Test
  void theDistanceIsFromTheCameraNotTheRobot() {
    var aMetreAhead = new Transform3d(1.0, 0, 0, new Rotation3d());
    var tags = List.of(tagAhead(0, 0, 0, 6.5));

    assertEquals("", LIMITS.reason(at(0, 0, 0), aMetreAhead, tags));
    assertEquals("TagsTooFar", LIMITS.reason(at(0, 0, 0), AT_CENTRE, tags));
  }

  @Test
  void aPoseOffTheFieldIsReportedAsThatBeforeAnythingElse() {
    assertEquals("OutsideField", LIMITS.reason(at(10, 0, 2), AT_CENTRE, tagsAt(10, 0, 2, 8.0)));
    assertEquals("OffTheFloor", LIMITS.reason(at(0, 0, 2), AT_CENTRE, tagsAt(0, 0, 2, 8.0)));
  }

  private static Pose3d at(double x, double y, double z) {
    return new Pose3d(x, y, z, new Rotation3d());
  }

  // Two tags this far from (x, y, z), one along each of +X and +Y, so the mean is the distance.
  private static List<Pose3d> tagsAt(double x, double y, double z, double distance) {
    return List.of(
        tagAhead(x, y, z, distance), new Pose3d(x, y + distance, z, new Rotation3d()));
  }

  private static Pose3d tagAhead(double x, double y, double z, double distance) {
    return new Pose3d(x + distance, y, z, new Rotation3d());
  }
}
