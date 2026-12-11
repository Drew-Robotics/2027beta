# Mechanisms take their dependencies by constructor

Each mechanism is one class that owns both its real hardware and its simulation, and receives its config record, `TelemetryTable` and `Scheduler` through its constructor. There is no per-mechanism IO interface and no Epilogue `@Logged`: constructor injection gives tests the same seam (an independent scheduler, a mock telemetry backend, the sensor sims) without a second implementation of every mechanism.

## Considered Options

- An AdvantageKit-style IO interface per mechanism: one production implementation behind every interface.
- Epilogue: logs private fields unless opted out, and names signals after the code.
- Upstream's un-injected `Mechanism`, welded to `Scheduler.getDefault()`: tests could not run a scheduler of their own.
