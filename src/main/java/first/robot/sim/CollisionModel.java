// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.sim;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

// What a simulated robot touches, in the WPILib field frame with Z up, in metres. The floor is one
// of the shapes: a model without one lets the robot fall forever. Each shape's source is the name
// of the field-model part it was fitted to, and a part can be several shapes.
public record CollisionModel(List<Shape> shapes, List<String> sources) {
  public CollisionModel {
    shapes = List.copyOf(shapes);
    sources = List.copyOf(sources);
    if (sources.size() != shapes.size()) {
      throw new IllegalArgumentException(
          shapes.size() + " shapes but " + sources.size() + " source names");
    }
  }

  public CollisionModel(List<Shape> shapes) {
    this(shapes, Collections.nCopies(shapes.size(), ""));
  }

  public sealed interface Shape permits Box, Cylinder, ConvexHull {}

  // Centred on its pose.
  public record Box(Pose3d pose, double lengthMeters, double widthMeters, double heightMeters)
      implements Shape {}

  // Centred on its pose, with its axis along the pose's local Z.
  public record Cylinder(Pose3d pose, double radiusMeters, double lengthMeters) implements Shape {}

  public record ConvexHull(List<Translation3d> vertices) implements Shape {
    public ConvexHull {
      vertices = List.copyOf(vertices);
    }
  }

  // Wider than any field, with its top at z = 0.
  private static final double FLOOR_SIZE = 100;
  private static final double FLOOR_THICKNESS = 1;
  // Outward from the field edge, so only the inner face is a field dimension.
  private static final double WALL_THICKNESS = 1;
  private static final double WALL_HEIGHT = 0.5;

  public static CollisionModel floor() {
    return new CollisionModel(List.of(floorSlab()), List.of("floor"));
  }

  // A floor and four walls around a rectangle centred on the origin.
  public static CollisionModel walledFloor(double lengthMeters, double widthMeters) {
    double offsetX = (lengthMeters + WALL_THICKNESS) / 2;
    double offsetY = (widthMeters + WALL_THICKNESS) / 2;
    double spanX = lengthMeters + 2 * WALL_THICKNESS;
    double spanY = widthMeters + 2 * WALL_THICKNESS;
    return floor()
        .with("wall", wall(0, offsetY, spanX, WALL_THICKNESS))
        .with("wall", wall(0, -offsetY, spanX, WALL_THICKNESS))
        .with("wall", wall(offsetX, 0, WALL_THICKNESS, spanY))
        .with("wall", wall(-offsetX, 0, WALL_THICKNESS, spanY));
  }

  public CollisionModel with(Shape shape) {
    return with("", shape);
  }

  public CollisionModel with(String source, Shape shape) {
    var more = new ArrayList<>(shapes);
    more.add(shape);
    var named = new ArrayList<>(sources);
    named.add(source);
    return new CollisionModel(more, named);
  }

  private static Box floorSlab() {
    return new Box(
        new Pose3d(0, 0, -FLOOR_THICKNESS / 2, Rotation3d.ZERO),
        FLOOR_SIZE,
        FLOOR_SIZE,
        FLOOR_THICKNESS);
  }

  private static Box wall(double x, double y, double length, double width) {
    return new Box(new Pose3d(x, y, WALL_HEIGHT / 2, Rotation3d.ZERO), length, width, WALL_HEIGHT);
  }
}
