// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.sim;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.lang.reflect.Modifier;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.List;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;

// The plant loads in plain JUnit and on the robot because of what it does not import, and stays
// replaceable because the engine never shows through the seam.
class SimPackageRuleTest {
  private static final Path SOURCES = Path.of("src/main/java/first/robot/sim");
  private static final List<String> ALLOWED =
      List.of("java.", "org.wpilib.", "com.github.stephengold.joltjni.", "first.robot.");
  private static final String ENGINE = "com.github.stephengold.";
  private static final List<Class<?>> PUBLIC_TYPES =
      List.of(
          SwerveDriveSim.class,
          SwerveSimConfig.class,
          SwerveSimConfig.Axis.class,
          SwerveSimConfig.Chassis.class,
          CameraView.class,
          CollisionModel.class,
          CollisionModel.Part.class,
          CollisionModel.Box.class,
          CollisionModel.Cylinder.class,
          CollisionModel.ConvexHull.class,
          SimModuleState.class,
          TagSighting.class,
          TagSighting.Hidden.class,
          OnboardLoopSim.class);

  @Test
  void thePackageImportsOnlyWhatLoadsWithoutARobot() throws IOException {
    for (var file : sourceFiles()) {
      for (var line : Files.readAllLines(file)) {
        if (!line.startsWith("import ")) {
          continue;
        }
        var imported = line.replaceFirst("^import (static )?", "");
        assertTrue(
            ALLOWED.stream().anyMatch(imported::startsWith),
            file.getFileName() + " imports " + imported);
      }
    }
  }

  @Test
  void noEngineTypeShowsInAPublicMember() {
    for (var type : PUBLIC_TYPES) {
      for (var method : type.getDeclaredMethods()) {
        if (Modifier.isPublic(method.getModifiers())) {
          assertNoEngineType(type, method.getReturnType());
          Arrays.stream(method.getParameterTypes()).forEach(p -> assertNoEngineType(type, p));
        }
      }
      for (var constructor : type.getDeclaredConstructors()) {
        if (Modifier.isPublic(constructor.getModifiers())) {
          Arrays.stream(constructor.getParameterTypes()).forEach(p -> assertNoEngineType(type, p));
        }
      }
      for (var field : type.getDeclaredFields()) {
        if (Modifier.isPublic(field.getModifiers())) {
          assertNoEngineType(type, field.getType());
        }
      }
    }
  }

  // The opmode scanner loads every class under first.robot, and a class that extends a missing
  // type takes the robot program down where one that only holds it is skipped.
  @Test
  void noClassExtendsOrImplementsAnEngineType() throws IOException, ClassNotFoundException {
    for (var file : sourceFiles()) {
      var name = file.getFileName().toString().replace(".java", "");
      var type = Class.forName("first.robot.sim." + name);
      assertNoEngineType(type, type.getSuperclass() == null ? Object.class : type.getSuperclass());
      Arrays.stream(type.getInterfaces()).forEach(parent -> assertNoEngineType(type, parent));
    }
  }

  private static void assertNoEngineType(Class<?> owner, Class<?> type) {
    assertFalse(
        type.getName().startsWith(ENGINE), owner.getSimpleName() + " exposes " + type.getName());
  }

  private static List<Path> sourceFiles() throws IOException {
    try (Stream<Path> files = Files.list(SOURCES)) {
      return files.filter(file -> file.toString().endsWith(".java")).toList();
    }
  }
}
