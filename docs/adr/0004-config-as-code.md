# Device settings come from code, and the write is the check

Every device's settings come from code, applied once at construction with `kResetSafeParameters` and `kPersistParameters` through `Hardware`, so a pit-swapped or hand-edited controller returns to a known state. The write itself is the verification: success is no exception **and** `kOk`, only `kTimeout` is retried, and a failure raises an `Alert` but never blocks enabling, because per-parameter readback on eight SPARKs is hundreds of blocking CAN round-trips on the boot path.

## Considered Options

- Per-parameter readback after the write: a SPARK has no bulk read.
- A health flag that gates enabling: a robot that will not enable tells a student nothing, where an alert naming the device tells them where to look.
- A boot firmware-version check and a Pigeon2 `refresh()` readback: decided, never built, and dropped.
