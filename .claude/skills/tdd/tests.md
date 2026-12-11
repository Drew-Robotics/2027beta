# Good and Bad Tests

## Good Tests

**Integration-style**: Test through real interfaces, not mocks of internal parts.

```java
// GOOD: Tests observable behavior
@Test
void pureRotationTurnsTheRobotAndDoesNotMoveIt() {
  sim.drive(new ChassisVelocities(0, 0, 1));
  advance(Seconds.of(2));
  assertEquals(0, sim.truePose().getTranslation().getNorm(), 0.01);
}
```

Characteristics:

- Tests behavior users/callers care about
- Uses public API only
- Survives internal refactors
- Describes WHAT, not HOW
- One logical assertion per test

## Bad Tests

**Implementation-detail tests**: Coupled to internal structure.

```java
// BAD: Tests implementation details
@Test
void driveCallsKinematicsOncePerLoop() {
  var kinematics = new CountingKinematics(config.moduleLocations());
  var drive = new Drive(kinematics);
  drive.drive(new ChassisVelocities(1, 0, 0));
  assertEquals(1, kinematics.calls);
}
```

Red flags:

- Mocking internal collaborators
- Testing private methods
- Asserting on call counts/order
- Test breaks when refactoring without behavior change
- Test name describes HOW not WHAT
- Verifying through external means instead of interface

```java
// BAD: Bypasses interface to verify
@Test
void resetPoseWritesTheOdometryField() throws Exception {
  drive.resetPose(START);
  var field = Drive.class.getDeclaredField("odometry");
  field.setAccessible(true);
  assertNotNull(field.get(drive));
}

// GOOD: Verifies through interface
@Test
void resetPoseIsWhereTheRobotThinksItIs() {
  drive.resetPose(START);
  assertEquals(START, drive.getPose());
}
```

**Tautological tests**: Expected value restates the implementation, so the test passes by construction.

```java
// BAD: Expected value is recomputed the way the code computes it
@Test
void wheelSpeedIsMotorSpeedOverTheReduction() {
  double expected = MOTOR_RPM / DriveConstants.DRIVE_REDUCTION;
  assertEquals(expected, DriveConstants.wheelRpm(MOTOR_RPM), 1e-9);
}

// GOOD: Expected value is an independent, known literal
@Test
void wheelSpeedIsMotorSpeedOverTheReduction() {
  assertEquals(1000.0, DriveConstants.wheelRpm(6750.0), 1e-9);
}
```

Tolerances are part of the assertion: a Tier 1 test is deterministic given a fixed `dt`, so it can be tight. Derive the tolerance from the physics or the spec, not from whatever the first run printed.
