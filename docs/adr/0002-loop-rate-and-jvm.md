# One 5 ms loop

The robot runs one 5 ms (200 Hz) loop for everything, written once as `Constants.LOOP_PERIOD`, and every gain, filter, CAN frame period and log size is calibrated against it. On the SystemCore Pi the full swerve workload with logging measured about 65 µs per loop (1.3 %) on an untuned JVM, so the faster loop costs nothing we need (`docs/research/loop-rate.md`, `docs/research/jvm-tuning.md`).

## Considered Options

- 20 ms, the roboRIO default: saves nothing measurable here.
- 1 kHz: the fidelity it would buy is capped by CAN frame rates.
- Split rates, sampling some signals slower: needs a second periodic callback and saves nothing measurable.
- Pinning a garbage collector: GradleRIO's default, ZGC, stays unset in `build.gradle`, because six collectors, one of which never collects, were indistinguishable at the program's 1.05 MB/s. Reopen for a configuration, not a dependency: one that allocates several times that rate in a loop a match runs, such as more than a handful of awake dyn4j bodies in sustained mutual contact outside `isSimulation()`, or a `Measure` per logged sample, which at 4.17 MB/s took the worst wake-to-wake delta on the bench Pi from 5.2 ms to 7.6 ms. ZGC would still be the collector to keep, because its pauses do not grow with allocation rate (`docs/research/dyn4j-step-cost-pi.md` §5.2).

## Consequences

Changing the period silently rescales every count-based API and every gain tuned at the old period.

ZGC switches compressed oops off, so every reference field is 8 bytes on the robot and 4 under a bare `java`, which picks G1. An allocation rate measured without `-XX:+UseZGC`, telemetry's as much as a sim's, understates the deployed robot by 20–39 % on reference-heavy garbage; the 1.05 MB/s baseline is such a figure (`docs/research/dyn4j-step-cost-pi.md` §3.2).
