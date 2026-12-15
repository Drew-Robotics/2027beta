// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import first.robot.sim.CollisionModel;
import io.avaje.jsonb.Json;
import io.avaje.jsonb.Jsonb;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

// Reads what tools/field-collision writes. The format is that tool's, documented in its README.
public final class CollisionModelFile {
  private static final int FORMAT_VERSION = 1;

  @Json
  record File(int version, List<Shape> shapes) {}

  @Json
  record Shape(
      String type,
      String source,
      double[] position,
      @Json.Property("quaternion_wxyz") double[] quaternionWxyz,
      double[] size,
      Double radius,
      Double length,
      List<double[]> vertices) {}

  private CollisionModelFile() {}

  public static CollisionModel read(Path path) {
    File file;
    try {
      file = Jsonb.builder().build().type(File.class).fromJson(Files.readString(path));
    } catch (IOException e) {
      throw new UncheckedIOException("Cannot read " + path, e);
    }
    if (file.version() != FORMAT_VERSION) {
      throw new IllegalStateException(
          path + " is collision format " + file.version() + ", not " + FORMAT_VERSION);
    }
    return new CollisionModel(
        file.shapes().stream()
            .map(shape -> new CollisionModel.Part(shape.source(), toShape(shape, path)))
            .toList());
  }

  private static CollisionModel.Shape toShape(Shape shape, Path path) {
    return switch (shape.type()) {
      case "box" ->
          new CollisionModel.Box(pose(shape), shape.size()[0], shape.size()[1], shape.size()[2]);
      case "cylinder" -> new CollisionModel.Cylinder(pose(shape), shape.radius(), shape.length());
      case "convex_hull" ->
          new CollisionModel.ConvexHull(
              shape.vertices().stream().map(v -> new Translation3d(v[0], v[1], v[2])).toList());
      default ->
          throw new IllegalStateException(
              path + ": " + shape.source() + " is an unknown shape type " + shape.type());
    };
  }

  private static Pose3d pose(Shape shape) {
    var p = shape.position();
    var q = shape.quaternionWxyz();
    return new Pose3d(p[0], p[1], p[2], new Rotation3d(new Quaternion(q[0], q[1], q[2], q[3])));
  }
}
