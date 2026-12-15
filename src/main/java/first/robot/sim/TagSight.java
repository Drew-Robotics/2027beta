// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.sim;

import java.util.ArrayList;
import java.util.List;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

// A pinhole camera's view of the field's tags. A tag's local +X is its face normal and its
// corners lie in its local Y-Z plane.
final class TagSight {
  // The 36h11 black square, 6.5 in, as PhotonLib models it.
  private static final double HALF_TAG = 0.1651 / 2;
  // Jolt is single precision and rounds hull edges, and a tag sits on the face of its part.
  private static final double MARGIN = 0.01;
  private static final double[][] CORNER_SIGNS = {{-1, -1}, {-1, 1}, {1, -1}, {1, 1}};

  private TagSight() {}

  static TagSighting look(
      JoltWorld world,
      Pose3d camera,
      double horizontalFovRadians,
      double verticalFovRadians,
      List<FieldTag> tags) {
    double tanHalfH = Math.tan(horizontalFovRadians / 2);
    double tanHalfV = Math.tan(verticalFovRadians / 2);
    var eye = camera.getTranslation();
    var visible = new ArrayList<Integer>();
    var hidden = new ArrayList<TagSighting.Hidden>();
    for (var tag : tags) {
      var pose = tag.getPose();
      var normal = new Translation3d(1, 0, 0).rotateBy(pose.getRotation());
      if (normal.dot(eye.minus(pose.getTranslation())) <= 0) {
        continue;
      }
      var corners = corners(pose);
      if (!corners.stream().allMatch(c -> inView(camera, c, tanHalfH, tanHalfV))) {
        continue;
      }
      String blocker = null;
      for (int i = 0; i < corners.size() && blocker == null; i++) {
        var c = corners.get(i);
        blocker =
            world.firstFieldPart(
                eye.getX(), eye.getY(), eye.getZ(), c.getX(), c.getY(), c.getZ(), MARGIN);
      }
      if (blocker == null) {
        visible.add(tag.getID());
      } else {
        hidden.add(new TagSighting.Hidden(tag.getID(), blocker));
      }
    }
    return new TagSighting(visible, hidden);
  }

  private static List<Translation3d> corners(Pose3d tag) {
    var corners = new ArrayList<Translation3d>(CORNER_SIGNS.length);
    for (var signs : CORNER_SIGNS) {
      corners.add(
          tag.transformBy(
                  new Transform3d(0, signs[0] * HALF_TAG, signs[1] * HALF_TAG, Rotation3d.ZERO))
              .getTranslation());
    }
    return corners;
  }

  // Camera +X is forward, +Y left and +Z up.
  private static boolean inView(
      Pose3d camera, Translation3d point, double tanHalfH, double tanHalfV) {
    var p = new Pose3d(point, Rotation3d.ZERO).relativeTo(camera).getTranslation();
    return p.getX() > 0
        && Math.abs(p.getY()) <= p.getX() * tanHalfH
        && Math.abs(p.getZ()) <= p.getX() * tanHalfV;
  }
}
