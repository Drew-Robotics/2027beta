# One 5 ms loop

The robot runs one 5 ms (200 Hz) loop for everything, written once as `Constants.LOOP_PERIOD`, and every gain, filter, CAN frame period and log size is calibrated against it. On the SystemCore Pi the full swerve workload with logging measured about 65 µs per loop (1.3 %) on an untuned JVM, so the faster loop costs nothing we need (`docs/research/loop-rate.md`, `docs/research/jvm-tuning.md`).

## Considered Options

- 20 ms, the roboRIO default: saves nothing measurable here.
- 1 kHz: the fidelity it would buy is capped by CAN frame rates.
- Split rates, sampling some signals slower: needs a second periodic callback and saves nothing measurable.

## Consequences

Changing the period silently rescales every count-based API and every gain tuned at the old period.
