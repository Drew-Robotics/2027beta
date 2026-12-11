# Teleop drives open loop

Teleop writes wheel speed as a voltage (free-speed fraction × 12 V), not a velocity setpoint, so the robot never fights a shove; auto closes the velocity loop (ADR 0008).

## Consequences

Teleop never exercises the drive velocity loop, so a wrong kV shows only in auto or characterisation.
