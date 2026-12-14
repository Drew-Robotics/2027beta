# Paths planned against a motor model, in our Choreo fork

Stock Choreo gives every wheel full torque at any speed up to the maximum, so a path planned from nameplate limits asks for volts the battery does not have and the robot falls half a metre behind. Paths are therefore generated with our fork (`Drew-Robotics/Choreo`, branch `motor-curve-model`), whose solver also holds each wheel's winding drop and back-EMF under a rail that sags with the total draw, configured by an optional `motorModel` block in `2027beta.chor`. The follower then feeds forward the force the planner solved for each wheel, read from the `.traj`, and points the modules along the path's first motion before its clock starts (`docs/research/choreo.md`).

## Considered Options

- Derating the nameplate limits in stock Choreo: followable, but it caps top speed and throws away the low-speed acceleration the robot has; a 10 m sprint is 0.38 s slower.
- Upstreaming the model: it would also need the differential generator and a GUI editor. Kept as a fork that changes no schema version, so upstream rebases cleanly.
- One `kA` times acceleration as the feedforward: it assumes every wheel carries a quarter of the mass, which is wrong while the robot turns and translates together.
- Steer-rate feedforward on the SPARK: left out for a higher steer `kP`.

## Consequences

`vmax` and `tmax` in the project file stay nameplate values; derating either on top of the model counts the limit twice. `ChoreoProjectTest` holds every number the project file shares with `DriveConstants` to it.

Stock Choreo's GUI drops the `motorModel` block when it saves, so the project file is edited with the fork's build. The fork's GUI carries the block through and has no editor for it.

The model's losses and headroom were fitted to our own simulation, not to a robot. They are replaced by SysId's `kS` and `kA` and a logged battery resistance at bring-up.

A path is planned at the current limit with nothing in reserve, so a module that has to swing round as the path starts costs tracking for the first second. `/Telemetry/Drive/StartAlignment` shows the angles to set by hand before a match.
