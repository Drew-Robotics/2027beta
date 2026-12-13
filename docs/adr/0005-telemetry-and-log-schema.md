# Every signal reaches the log through our own backend

Every signal reaches the WPILOG through our own `DataLogTelemetryBackend`, fanned out beside a NetworkTables backend in one `MultiTelemetryBackend` registered at the root, with `DataLogManager.logNetworkTables(false)`. We have no replay, so the record on disk must not depend on an NT client being connected or on NT's dedup, and each signal appears once, under one name.

## Considered Options

- NetworkTables capture alone (`DataLogManager.start()`): one line, but it couples the record to NT.
- NT capture and our backend together: every signal written twice under two names.
- AdvantageKit: has replay, rejected for its weight.

## Consequences

Anything not routed through telemetry never reaches the file, except the `DS:*` entries and `systemTime`. `DataLogManager` also declares `console` and `messages`, and on SystemCore neither receives a record.
