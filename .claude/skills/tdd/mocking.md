# When to Mock

Mock at **system boundaries** only:

- Hardware (SPARKs, the gyro, cameras): in this repo the simulation is the stand-in, behind ADR 0010's vendor-free seam, so a Tier 1 test drives `first.robot.sim` rather than a fake motor
- Time: point `RobotController.setTimeSource` at a counter the test advances (nanoseconds, not microseconds)
- File system (sometimes): the deploy directory, a temporary log directory

There is no mocking library on the test classpath. A stand-in is a small hand-written class or lambda.

Don't mock:

- Your own classes/modules
- Internal collaborators
- Anything you control

## Designing for Mockability

At system boundaries, design interfaces that are easy to mock:

**1. Use dependency injection**

Pass external dependencies in rather than creating them internally:

```java
// Easy to mock: a test hands it a temporary directory
public TrajectoryLoader(Path deployDirectory) {
  // ...
}

// Hard to mock
public TrajectoryLoader() {
  Path deployDirectory = Filesystem.getDeployDirectory().toPath();
  // ...
}
```

**2. Prefer specific interfaces over generic ones**

Create a specific method for each external operation instead of one generic method with conditional logic:

```java
// GOOD: Each method is independently mockable
interface Gyro {
  Rotation2d yaw();
  AngularVelocity yawRate();
}

// BAD: Mocking requires conditional logic inside the mock
interface Gyro {
  double read(String signal);
}
```

The specific approach means:
- Each mock returns one specific shape
- No conditional logic in test setup
- Easier to see which signals a test exercises
- Type safety per signal
