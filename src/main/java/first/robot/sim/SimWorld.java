// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.sim;

import org.dyn4j.dynamics.Body;
import org.dyn4j.dynamics.BodyFixture;
import org.dyn4j.geometry.Geometry;
import org.dyn4j.geometry.MassType;
import org.dyn4j.world.World;

final class SimWorld {
  // Bumper fabric on a field wall, not a tyre. Both [unverified].
  static final double WALL_FRICTION = 0.3;
  static final double WALL_RESTITUTION = 0.1;

  // Outward from the field edge, so only the inner face is a field dimension.
  private static final double WALL_THICKNESS = 1.0;

  // A creep slower than this for this long is put to sleep and reads as exactly zero.
  private static final double AT_REST_SPEED = 0.01;
  private static final double AT_REST_TURN_RATE = Math.toRadians(2);
  private static final double AT_REST_SECONDS = 0.5;

  private final World<Body> world = new World<>();

  SimWorld() {
    // dyn4j defaults to earth gravity along -Y, which on a top-down field is a sideways pull.
    world.setGravity(0, 0);
    var settings = world.getSettings();
    settings.setAtRestDetectionEnabled(true);
    settings.setMaximumAtRestLinearVelocity(AT_REST_SPEED);
    settings.setMaximumAtRestAngularVelocity(AT_REST_TURN_RATE);
    settings.setMinimumAtRestTime(AT_REST_SECONDS);
  }

  void add(Body body) {
    world.addBody(body);
  }

  // Four walls around a rectangle centred on the origin.
  void addBoundary(double length, double width) {
    double offsetX = (length + WALL_THICKNESS) / 2;
    double offsetY = (width + WALL_THICKNESS) / 2;
    addWall(0, offsetY, length + 2 * WALL_THICKNESS, WALL_THICKNESS);
    addWall(0, -offsetY, length + 2 * WALL_THICKNESS, WALL_THICKNESS);
    addWall(offsetX, 0, WALL_THICKNESS, width + 2 * WALL_THICKNESS);
    addWall(-offsetX, 0, WALL_THICKNESS, width + 2 * WALL_THICKNESS);
  }

  // Not world.update(), which accumulates against a 1/60 s default and would step once every 17
  // calls at a 1 ms sub-step.
  void step(double dtSeconds) {
    world.step(1, dtSeconds);
  }

  static void setWallContact(BodyFixture fixture) {
    fixture.setFriction(WALL_FRICTION);
    fixture.setRestitution(WALL_RESTITUTION);
  }

  private void addWall(double x, double y, double sizeX, double sizeY) {
    var wall = new Body();
    setWallContact(wall.addFixture(Geometry.createRectangle(sizeX, sizeY)));
    wall.setMass(MassType.INFINITE);
    wall.translate(x, y);
    world.addBody(wall);
  }
}
