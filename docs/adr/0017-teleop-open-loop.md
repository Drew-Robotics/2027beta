# Teleop drives open loop

Teleop writes wheel speed as a voltage (the drive feedforward, kS plus kV × speed, clamped to 12 V), not a velocity setpoint, so the robot never fights a shove; auto closes the velocity loop (ADR 0008).

## Consequences

Teleop never exercises the drive velocity loop, so a wrong kV shows only in auto or characterisation. A wrong kS shows in teleop as a fixed speed lost, or gained, at every stick position.

The **heading hold** keeps to the same rule: its omega is added to the driver's before the wheels are desaturated, still open loop, and its target is clipped to within 0.1 rad of the measured heading so a hit drags the target rather than being fought back through.

A teleop binding that hands the drive to a controller, such as `Drive.holdPose` under `whileTrue`, closes the loop like auto: the controller is holding a pose, and a shove it answers is a disturbance it should reject.
