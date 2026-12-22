// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.stream.IntStream;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

// A field that is not where its layout says: from `time` on, each structure's tags have moved
// together, and single tags may also have moved on their structure.
record MovedField(
    String name, double time, Map<Element, Shift> shifts, Map<Integer, Transform3d> bent) {
  record Shift(double x, double y, double radians) {
    static final Shift NONE = new Shift(0, 0, 0);
  }

  record Element(String name, List<Integer> tags, Pose3d centre) {}

  static final Element RED_HUB = element("redHub", -3.645, 0, 2, 3, 4, 5, 8, 9, 10, 11);
  static final List<Element> ELEMENTS =
      List.of(
          RED_HUB,
          element("blueHub", 3.645, 0, 18, 19, 20, 21, 24, 25, 26, 27),
          element("redTrenchLow", -3.645, -3.39, 1, 12),
          element("redTrenchHigh", -3.645, 3.39, 6, 7),
          element("blueTrenchHigh", 3.645, 3.39, 17, 28),
          element("blueTrenchLow", 3.645, -3.39, 22, 23),
          element("redOutpost", -8.263, -3.153, 13, 14),
          element("blueOutpost", 8.263, 3.153, 29, 30),
          element("redTower", -8.262, -0.073, 15, 16),
          element("blueTower", 8.262, 0.073, 31, 32));

  private static Element element(String name, double x, double y, int... tags) {
    return new Element(
        name, IntStream.of(tags).boxed().toList(), new Pose3d(x, y, 0, Rotation3d.ZERO));
  }

  static List<Element> singleTags(Field layout) {
    var singles = new ArrayList<Element>();
    for (int id = 1; id <= 32; id++) {
      singles.add(new Element("tag" + id, List.of(id), layout.getTagPose(id).orElseThrow()));
    }
    return singles;
  }

  static MovedField still() {
    return new MovedField("still", 0, Map.of(), Map.of());
  }

  static MovedField hub(String name, double time) {
    return new MovedField(
        name, time, Map.of(RED_HUB, new Shift(0.02, 0.022, Math.toRadians(1.5))), Map.of());
  }

  // The middle tag of the face the robot aims at.
  static MovedField bentTag() {
    return new MovedField(
        "one tag bent",
        0,
        Map.of(),
        Map.of(4, new Transform3d(0.01, 0, 0, new Rotation3d(0, 0, Math.toRadians(5)))));
  }

  static MovedField everything(long seed) {
    var random = new Random(seed);
    var shifts = new HashMap<Element, Shift>();
    var bent = new HashMap<Integer, Transform3d>();
    for (var element : ELEMENTS) {
      shifts.put(
          element,
          new Shift(
              0.015 * random.nextGaussian(),
              0.015 * random.nextGaussian(),
              Math.toRadians(0.7) * random.nextGaussian()));
      for (int id : element.tags()) {
        bent.put(
            id,
            new Transform3d(
                0.003 * random.nextGaussian(),
                0.003 * random.nextGaussian(),
                0.003 * random.nextGaussian(),
                new Rotation3d(0, 0, Math.toRadians(0.5) * random.nextGaussian())));
      }
    }
    return new MovedField("everything off", 0, shifts, bent);
  }

  Pose3d truePose(Element element, double t) {
    var shift = t < time ? Shift.NONE : shifts.getOrDefault(element, Shift.NONE);
    return new Pose3d(
        element.centre().getTranslation().plus(new Translation3d(shift.x(), shift.y(), 0)),
        new Rotation3d(0, 0, shift.radians()));
  }

  void apply(double t, Field layout, VisionSim cameras) {
    for (var element : ELEMENTS) {
      var moved = truePose(element, t);
      for (int id : element.tags()) {
        if (layout.getTagPose(id).isEmpty()) {
          continue;
        }
        var onElement = new Transform3d(element.centre(), layout.getTagPose(id).orElseThrow());
        var offset = t < time ? new Transform3d() : bent.getOrDefault(id, new Transform3d());
        cameras.moveTag(id, moved.plus(onElement).plus(offset));
      }
    }
  }
}
