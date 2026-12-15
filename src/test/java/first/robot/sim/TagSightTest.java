// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;

import first.robot.CollisionModelFile;
import first.robot.DriveConstants;
import first.robot.FieldConstants;
import java.nio.file.Path;
import java.util.Comparator;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

// Hand-built cases put one tag at the origin facing +X and a camera 2 m out in front of it looking
// back, so a 2 cm cube half way along one corner's line of sight blocks that corner and no other.
class TagSightTest {
  private static final double FOV = Math.toRadians(60);
  private static final double HALF_TAG = 0.1651 / 2;
  private static final double HEIGHT = 1.0;
  private static final List<FieldTag> TAG =
      List.of(new FieldTag(7, new Pose3d(0, 0, HEIGHT, Rotation3d.ZERO)));
  private static final Pose3d CAMERA = new Pose3d(2, 0, HEIGHT, new Rotation3d(0, 0, Math.PI));

  private static SwerveDriveSim world(CollisionModel field) {
    return new SwerveDriveSim(DriveConstants.simConfig().withField(field));
  }

  private static TagSighting sight(SwerveDriveSim world, Pose3d camera) {
    return world.sightTags(new CameraView(camera, FOV, FOV), TAG);
  }

  @Test
  void aTagWithOneBlockedCornerIsHiddenByThePartBlockingIt() {
    var cube =
        new CollisionModel.Box(
            new Pose3d(1, HALF_TAG / 2, HEIGHT + HALF_TAG / 2, Rotation3d.ZERO), 0.02, 0.02, 0.02);
    var sighting = sight(world(CollisionModel.floor().with("cube", cube)), CAMERA);

    assertEquals(List.of(), sighting.visible());
    assertEquals(List.of(new TagSighting.Hidden(7, "cube")), sighting.hidden());
  }

  @Test
  void theRobotsOwnChassisNeverHidesATag() {
    double bumperHeight = 0.1;
    var low = List.of(new FieldTag(7, new Pose3d(0, 0, bumperHeight, Rotation3d.ZERO)));
    var world = world(CollisionModel.floor());
    world.resetPose(new Pose2d(1, 0, Rotation2d.ZERO));

    var sighting =
        world.sightTags(
            new CameraView(new Pose3d(2, 0, bumperHeight, new Rotation3d(0, 0, Math.PI)), FOV, FOV),
            low);

    assertEquals(List.of(7), sighting.visible());
    assertEquals(List.of(), sighting.hidden());
  }

  // Where PhotonLib's own sim sees tags 15 and 16 on the blue tower wall through the blue hub: the
  // robot a metre from centre facing blue, its camera 0.3 m forward, 0.5 m up and tilted up 0.2
  // rad, with the placeholder camera's 1280x800 at 70 degrees diagonal.
  @Test
  void tagsBehindTheHubAreHiddenByItsRearPanel() {
    var field =
        CollisionModelFile.read(Path.of("src/main/deploy").resolve(FieldConstants.COLLISION_MODEL));
    var camera =
        new Pose3d(-1.0, -0.18, 0, new Rotation3d(0, 0, Math.PI))
            .transformBy(new Transform3d(0.3, 0, 0.5, new Rotation3d(0, -0.2, 0)));

    var sighting =
        world(field)
            .sightTags(
                new CameraView(camera, Math.toRadians(61.40), Math.toRadians(40.72)),
                Field.loadField(Fields.FRC_2026_REBUILT_WELDED).getTags());

    assertEquals(List.of(3, 4, 13, 14), sighting.visible().stream().sorted().toList());
    var rearPanel = "GE-26306: Hub Rear Panel, Bottom_1";
    assertEquals(
        List.of(new TagSighting.Hidden(15, rearPanel), new TagSighting.Hidden(16, rearPanel)),
        sighting.hidden().stream().sorted(Comparator.comparing(TagSighting.Hidden::id)).toList());
  }
}
