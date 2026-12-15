// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.sim;

import com.github.stephengold.joltjni.AnyHitCollideShapeCollector;
import com.github.stephengold.joltjni.BodyCreationSettings;
import com.github.stephengold.joltjni.BodyFilter;
import com.github.stephengold.joltjni.BodyInterface;
import com.github.stephengold.joltjni.BoxShapeSettings;
import com.github.stephengold.joltjni.BroadPhaseLayerInterfaceTable;
import com.github.stephengold.joltjni.ClosestHitCastShapeCollector;
import com.github.stephengold.joltjni.CollideShapeSettings;
import com.github.stephengold.joltjni.ConvexHullShapeSettings;
import com.github.stephengold.joltjni.CylinderShape;
import com.github.stephengold.joltjni.CylinderShapeSettings;
import com.github.stephengold.joltjni.JobSystem;
import com.github.stephengold.joltjni.JobSystemSingleThreaded;
import com.github.stephengold.joltjni.Jolt;
import com.github.stephengold.joltjni.MassProperties;
import com.github.stephengold.joltjni.Mat44;
import com.github.stephengold.joltjni.ObjectLayerPairFilterTable;
import com.github.stephengold.joltjni.ObjectVsBroadPhaseLayerFilterTable;
import com.github.stephengold.joltjni.OffsetCenterOfMassShapeSettings;
import com.github.stephengold.joltjni.PhysicsSystem;
import com.github.stephengold.joltjni.Quat;
import com.github.stephengold.joltjni.RMat44;
import com.github.stephengold.joltjni.RRayCast;
import com.github.stephengold.joltjni.RShapeCast;
import com.github.stephengold.joltjni.RVec3;
import com.github.stephengold.joltjni.RayCastResult;
import com.github.stephengold.joltjni.ShapeCastSettings;
import com.github.stephengold.joltjni.ShapeSettings;
import com.github.stephengold.joltjni.SpecifiedBroadPhaseLayerFilter;
import com.github.stephengold.joltjni.SpecifiedObjectLayerFilter;
import com.github.stephengold.joltjni.StaticCompoundShapeSettings;
import com.github.stephengold.joltjni.TempAllocator;
import com.github.stephengold.joltjni.TempAllocatorImpl;
import com.github.stephengold.joltjni.Vec3;
import com.github.stephengold.joltjni.enumerate.EActivation;
import com.github.stephengold.joltjni.enumerate.EMotionType;
import com.github.stephengold.joltjni.enumerate.EOverrideMassProperties;
import com.github.stephengold.joltjni.operator.Op;
import com.github.stephengold.joltjni.readonly.ConstNarrowPhaseQuery;
import com.github.stephengold.joltjni.readonly.ConstShape;
import java.io.IOException;
import java.io.InputStream;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.StandardCopyOption;
import java.util.List;
import java.util.Locale;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

// Everything Jolt, behind doubles, so nothing else in the package holds an engine type. Z is up
// and the floor's top is z = 0. One chassis and any number of static field shapes.
final class JoltWorld {
  static final double GRAVITY = 9.80665;

  private static final int STATIC = 0;
  private static final int MOVING = 1;
  private static final int SPARE_BODIES = 16;
  private static final int TEMP_BYTES = 4 << 20;
  // Jolt refuses a convex radius past half the shape's thinnest side; field sheet metal is 3 mm.
  private static final float MAX_CONVEX_RADIUS = 0.01f;
  private static final float HULL_CONVEX_RADIUS = 0.002f;
  // How near a field shape counts as touching the chassis.
  private static final float TOUCH_DISTANCE = 0.005f;

  private static boolean nativeLoaded;

  private final PhysicsSystem system;
  private final BodyInterface bodies;
  private final ConstNarrowPhaseQuery query;
  private final TempAllocator temp;
  private final JobSystem jobs;
  // The system holds these by address and does not own them, so they live as long as it does.
  private final BroadPhaseLayerInterfaceTable broadPhaseLayers;
  private final ObjectLayerPairFilterTable layerPairs;
  private final ObjectVsBroadPhaseLayerFilterTable layerVsBroadPhase;
  private final SpecifiedBroadPhaseLayerFilter staticBroadPhase;
  private final SpecifiedObjectLayerFilter staticLayer;
  private final BodyFilter anyBody;
  private final ShapeCastSettings castSettings;
  private final ClosestHitCastShapeCollector castHit;
  private final CollideShapeSettings touchSettings;
  private final AnyHitCollideShapeCollector touchHit;
  private final RVec3 origin = new RVec3();
  private final RVec3 position = new RVec3();
  private final Quat rotation = Quat.sIdentity();
  private final Vec3 linear = new Vec3();
  private final Vec3 angular = new Vec3();
  private final Vec3 unitScale = new Vec3(1, 1, 1);
  private final Quat castRotation = Quat.sIdentity();
  private final RVec3 castStart = new RVec3();
  private final Vec3 castDirection = new Vec3();

  private final int chassis;
  private final ConstShape wheel;
  // Indexed by each field body's user data.
  private final List<CollisionModel.Part> parts;

  // The field is static and the chassis is the one moving body. Friction and bounce are the
  // chassis's against any field part.
  JoltWorld(CollisionModel field, Chassis shape, double friction, double bounce) {
    // Before any Jolt object: every one of them is native.
    loadNative();
    temp = new TempAllocatorImpl(TEMP_BYTES);
    jobs = new JobSystemSingleThreaded(Jolt.cMaxPhysicsJobs);
    staticBroadPhase = new SpecifiedBroadPhaseLayerFilter(STATIC);
    staticLayer = new SpecifiedObjectLayerFilter(STATIC);
    anyBody = new BodyFilter();
    broadPhaseLayers =
        new BroadPhaseLayerInterfaceTable(2, 2)
            .mapObjectToBroadPhaseLayer(STATIC, STATIC)
            .mapObjectToBroadPhaseLayer(MOVING, MOVING);
    layerPairs = new ObjectLayerPairFilterTable(2).enableCollision(MOVING, STATIC);
    layerVsBroadPhase = new ObjectVsBroadPhaseLayerFilterTable(broadPhaseLayers, 2, layerPairs, 2);
    system = new PhysicsSystem();
    int maxBodies = field.parts().size() + SPARE_BODIES;
    system.init(maxBodies, 0, 1024, 1024, broadPhaseLayers, layerVsBroadPhase, layerPairs);
    system.setGravity(0, 0, (float) -GRAVITY);
    bodies = system.getBodyInterface();
    query = system.getNarrowPhaseQuery();
    castSettings = new ShapeCastSettings();
    castSettings.setReturnDeepestPoint(true);
    castHit = new ClosestHitCastShapeCollector();
    touchSettings = new CollideShapeSettings();
    touchSettings.setMaxSeparationDistance(TOUCH_DISTANCE);
    touchHit = new AnyHitCollideShapeCollector();

    parts = field.parts();
    addField(field, friction);
    chassis = addChassis(shape, friction, bounce);
    float halfWidth = (float) shape.wheelWidth() / 2;
    float radius = (float) shape.wheelRadius();
    wheel = new CylinderShape(halfWidth, radius, convexRadius(halfWidth, radius));
  }

  // The jars carry the library as a resource, and Jolt cannot load it from inside one.
  private static synchronized void loadNative() {
    if (nativeLoaded) {
      return;
    }
    String os = System.getProperty("os.name").toLowerCase(Locale.ROOT);
    String arch = System.getProperty("os.arch");
    String platform = os.contains("mac") ? "osx" : os.contains("win") ? "windows" : "linux";
    String cpu = "aarch64".equals(arch) || "arm64".equals(arch) ? "aarch64" : "x86-64";
    String file =
        switch (platform) {
          case "osx" -> "libjoltjni.dylib";
          case "windows" -> "joltjni.dll";
          default -> "libjoltjni.so";
        };
    String resource = "/" + platform + "/" + cpu + "/com/github/stephengold/" + file;
    try (InputStream in = JoltWorld.class.getResourceAsStream(resource)) {
      if (in == null) {
        throw new IllegalStateException("No Jolt native library on the classpath at " + resource);
      }
      var extracted = Files.createTempFile("joltjni", file);
      extracted.toFile().deleteOnExit();
      Files.copy(in, extracted, StandardCopyOption.REPLACE_EXISTING);
      System.load(extracted.toAbsolutePath().toString());
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
    Jolt.registerDefaultAllocator();
    Jolt.installDefaultAssertCallback();
    Jolt.installDefaultTraceCallback();
    Jolt.newFactory();
    Jolt.registerTypes();
    nativeLoaded = true;
  }

  private void addField(CollisionModel field, double friction) {
    var parts = field.parts();
    for (int i = 0; i < parts.size(); i++) {
      int body =
          switch (parts.get(i).shape()) {
            case CollisionModel.Box box -> addBox(box, friction);
            case CollisionModel.Cylinder cylinder -> addCylinder(cylinder, friction);
            case CollisionModel.ConvexHull hull -> addHull(hull, friction);
          };
      bodies.setUserData(body, i);
    }
    // One rebuild of the static tree once every static body is in, as Jolt asks.
    system.optimizeBroadPhase();
  }

  private int addBox(CollisionModel.Box box, double friction) {
    float halfX = (float) box.lengthMeters() / 2;
    float halfY = (float) box.widthMeters() / 2;
    float halfZ = (float) box.heightMeters() / 2;
    var settings = new BoxShapeSettings(halfX, halfY, halfZ, convexRadius(halfX, halfY, halfZ));
    var pose = box.pose();
    return addStatic(
        settings, pose.getX(), pose.getY(), pose.getZ(), quat(pose.getRotation()), friction);
  }

  // The model's cylinder axis is local Z and Jolt's is local Y.
  private int addCylinder(CollisionModel.Cylinder cylinder, double friction) {
    float half = (float) cylinder.lengthMeters() / 2;
    float radius = (float) cylinder.radiusMeters();
    var settings = new CylinderShapeSettings(half, radius, convexRadius(half, radius, radius));
    var yToZ = Quat.sRotation(new Vec3(1, 0, 0), (float) (Math.PI / 2));
    var pose = cylinder.pose();
    return addStatic(
        settings,
        pose.getX(),
        pose.getY(),
        pose.getZ(),
        Op.star(quat(pose.getRotation()), yToZ),
        friction);
  }

  private int addHull(CollisionModel.ConvexHull hull, double friction) {
    var points =
        hull.vertices().stream()
            .map(v -> new Vec3((float) v.getX(), (float) v.getY(), (float) v.getZ()))
            .toList();
    return addStatic(
        new ConvexHullShapeSettings(points, HULL_CONVEX_RADIUS),
        0,
        0,
        0,
        Quat.sIdentity(),
        friction);
  }

  private int addStatic(
      ShapeSettings shape, double x, double y, double z, Quat rotation, double friction) {
    var created = shape.create();
    if (created.hasError()) {
      throw new IllegalArgumentException("Jolt refused a field shape: " + created.getError());
    }
    var settings =
        new BodyCreationSettings(
            created.get(), new RVec3(x, y, z), rotation, EMotionType.Static, STATIC);
    settings.setFriction((float) friction);
    return bodies.createAndAddBody(settings, EActivation.DontActivate);
  }

  private static float convexRadius(float... halves) {
    float thinnest = Float.MAX_VALUE;
    for (float half : halves) {
      thinnest = Math.min(thinnest, half);
    }
    return Math.min(MAX_CONVEX_RADIUS, 0.5f * thinnest);
  }

  private static Quat quat(Rotation3d rotation) {
    var q = rotation.getQuaternion();
    return new Quat((float) q.getX(), (float) q.getY(), (float) q.getZ(), (float) q.getW());
  }

  // The body's origin is the floor under the chassis centre, so placing it at z = 0 sets it on
  // flat ground. The frame spans the clearance to the top; the bumpers wrap it.
  private int addChassis(Chassis shape, double friction, double bounce) {
    var compound = new StaticCompoundShapeSettings();
    double frameHeight = shape.height() - shape.clearance();
    compound.addShape(
        new Vec3(0, 0, (float) (shape.clearance() + frameHeight / 2)),
        Quat.sIdentity(),
        box(shape.frameLength() / 2, shape.frameWidth() / 2, frameHeight / 2));
    double t = shape.bumperThickness();
    float bumperZ = (float) (shape.bumperBottom() + shape.bumperHeight() / 2);
    double halfHeight = shape.bumperHeight() / 2;
    float endX = (float) (shape.frameLength() / 2 + t / 2);
    float sideY = (float) (shape.frameWidth() / 2 + t / 2);
    var ends = box(t / 2, shape.frameWidth() / 2 + t, halfHeight);
    var sides = box(shape.frameLength() / 2, t / 2, halfHeight);
    compound.addShape(new Vec3(endX, 0, bumperZ), Quat.sIdentity(), ends);
    compound.addShape(new Vec3(-endX, 0, bumperZ), Quat.sIdentity(), ends);
    compound.addShape(new Vec3(0, sideY, bumperZ), Quat.sIdentity(), sides);
    compound.addShape(new Vec3(0, -sideY, bumperZ), Quat.sIdentity(), sides);
    var created = compound.create();
    if (created.hasError()) {
      throw new IllegalArgumentException("Jolt refused the chassis: " + created.getError());
    }
    // The compound's own centre of mass is its volume's; the robot's is wherever its parts put it.
    var volumeCentre = created.get().getCenterOfMass();
    final var offset =
        new Vec3(
            -volumeCentre.getX(),
            -volumeCentre.getY(),
            (float) shape.centreOfMassHeight() - volumeCentre.getZ());

    var inertia = Mat44.sIdentity();
    inertia.setDiagonal3(
        new Vec3(
            (float) shape.rollInertia(), (float) shape.pitchInertia(), (float) shape.yawInertia()));
    var massProperties = new MassProperties();
    massProperties.setMass((float) shape.mass());
    massProperties.setInertia(inertia);

    var settings =
        new BodyCreationSettings(
            new OffsetCenterOfMassShapeSettings(offset, created.get()),
            new RVec3(),
            Quat.sIdentity(),
            EMotionType.Dynamic,
            MOVING);
    settings.setOverrideMassProperties(EOverrideMassProperties.MassAndInertiaProvided);
    settings.setMassPropertiesOverride(massProperties);
    settings.setFriction((float) friction);
    settings.setRestitution((float) bounce);
    settings.setLinearDamping(0);
    settings.setAngularDamping(0);
    // The wheels push it every sub-step, and Jolt does not see them.
    settings.setAllowSleeping(false);
    return bodies.createAndAddBody(settings, EActivation.Activate);
  }

  private static BoxShapeSettings box(double halfX, double halfY, double halfZ) {
    float x = (float) halfX;
    float y = (float) halfY;
    float z = (float) halfZ;
    return new BoxShapeSettings(new Vec3(x, y, z), convexRadius(x, y, z));
  }

  // {x, y, z of the body origin, qx, qy, qz, qw, vx, vy, vz, wx, wy, wz}, the velocities at the
  // centre of mass.
  void read(double[] out) {
    bodies.getPositionAndRotation(chassis, position, rotation);
    bodies.getLinearVelocity(chassis, linear);
    bodies.getAngularVelocity(chassis, angular);
    out[0] = position.xx();
    out[1] = position.yy();
    out[2] = position.zz();
    out[3] = rotation.getX();
    out[4] = rotation.getY();
    out[5] = rotation.getZ();
    out[6] = rotation.getW();
    out[7] = linear.getX();
    out[8] = linear.getY();
    out[9] = linear.getZ();
    out[10] = angular.getX();
    out[11] = angular.getY();
    out[12] = angular.getZ();
  }

  // Level, at rest, at this height.
  void place(double x, double y, double z, double heading) {
    bodies.setPositionAndRotation(
        chassis,
        x,
        y,
        z,
        0,
        0,
        (float) Math.sin(heading / 2),
        (float) Math.cos(heading / 2),
        EActivation.Activate);
    bodies.setLinearAndAngularVelocity(chassis, new Vec3(), new Vec3());
  }

  void push(double fx, double fy, double fz, double atX, double atY, double atZ) {
    bodies.addForce(chassis, (float) fx, (float) fy, (float) fz, atX, atY, atZ);
  }

  // Sweeps one wheel from (x, y, z) along (dx, dy, dz), turned by the quaternion, against the
  // field. Writes {fraction, normal x, y, z, contact x, y, z, depth} and returns whether it hit.
  // The normal points out of the field shape, toward the wheel.
  boolean castWheel(
      double x,
      double y,
      double z,
      double qx,
      double qy,
      double qz,
      double qw,
      double dx,
      double dy,
      double dz,
      double[] out) {
    castRotation.set((float) qx, (float) qy, (float) qz, (float) qw);
    castStart.set(x, y, z);
    castDirection.set((float) dx, (float) dy, (float) dz);
    try (var start = RMat44.sRotationTranslation(castRotation, castStart);
        var cast = RShapeCast.sFromWorldTransform(wheel, unitScale, start, castDirection)) {
      castHit.reset();
      query.castShape(cast, castSettings, origin, castHit, staticBroadPhase, staticLayer, anyBody);
      if (!castHit.hadHit()) {
        return false;
      }
      var hit = castHit.getHit();
      var axis = hit.getPenetrationAxis();
      double length = Math.sqrt(axis.lengthSq());
      final var contact = hit.getContactPointOn2();
      out[0] = hit.getFraction();
      out[1] = -axis.getX() / length;
      out[2] = -axis.getY() / length;
      out[3] = -axis.getZ() / length;
      out[4] = contact.getX();
      out[5] = contact.getY();
      out[6] = contact.getZ();
      out[7] = hit.getPenetrationDepth();
      return true;
    }
  }

  // The source name of the nearest field shape on the segment from one point to the other,
  // ignoring the last marginMeters of it, or null. The chassis is not on the field's layer.
  String firstFieldPart(Translation3d from, Translation3d to, double marginMeters) {
    var along = to.minus(from);
    var reach = along.times(Math.max(0, 1 - marginMeters / along.getNorm()));
    // The direction's length is the ray's.
    try (var ray =
            new RRayCast(
                from.getX(),
                from.getY(),
                from.getZ(),
                (float) reach.getX(),
                (float) reach.getY(),
                (float) reach.getZ());
        var hit = new RayCastResult()) {
      if (!query.castRay(ray, hit, staticBroadPhase, staticLayer, anyBody)) {
        return null;
      }
      return parts.get((int) bodies.getUserData(hit.getBodyId())).source();
    }
  }

  // Whether the chassis itself, not a wheel, is touching the field.
  boolean chassisTouchesField() {
    try (var transform = bodies.getCenterOfMassTransform(chassis)) {
      touchHit.reset();
      query.collideShape(
          bodies.getShape(chassis),
          unitScale,
          transform,
          touchSettings,
          origin,
          touchHit,
          staticBroadPhase,
          staticLayer,
          anyBody);
      return touchHit.hadHit();
    }
  }

  void step(double dtSeconds) {
    system.update((float) dtSeconds, 1, temp, jobs);
  }

  // In metres and kilogram square metres, about the centre of mass.
  record Chassis(
      double mass,
      double yawInertia,
      double frameLength,
      double frameWidth,
      double clearance,
      double bumperThickness,
      double bumperBottom,
      double bumperHeight,
      double height,
      double centreOfMassHeight,
      double rollInertia,
      double pitchInertia,
      double wheelRadius,
      double wheelWidth) {}
}
