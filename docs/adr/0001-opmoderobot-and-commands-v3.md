# One class per opmode on `OpModeRobot`

`Robot` extends `OpModeRobot`, and each selectable routine is its own `@Autonomous`, `@Teleop` or `@Utility` class, picked on the Driver Station and handed `Robot` in its constructor. We chose this over `TimedRobot` plus a chooser because each routine becomes one file with its own lifetime and teardown, and every upstream Commands v3 template is built this way.

## Considered Options

- `TimedRobot` with Commands v3 and a `Selectable<Command>` chooser. Since allwpilib #9271 it also gets per-mode binding cancellation, so scoping was not the reason we passed on it.

## Consequences

An opmode object is rebuilt on every reselect and on every disable, so state lives on `Robot`, and gamepad bindings go through `Bindings` so a disable does not leave the previous opmode's bindings live.
