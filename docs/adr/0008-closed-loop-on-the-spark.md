# Module loops close on the SPARK

Both module loops close on the SPARK at 1 kHz, with kS and kV in `FeedForwardConfig` and nowhere else; drivebase-level `kA` goes in as `arbFeedforward` on the auto path only. Steer closes on the motor's own encoder, seeded from the analog absolute sensor with the module offset applied in the seed, and takes the short way round by writing an offset, accepting the reduction's backlash, because since REVLib alpha-7 the SPARK wraps over exactly one native unit and can no longer close on the analog (`docs/research/revlib-alpha7-units.md`).

## Considered Options

- Steer closed on the analog sensor with device position wrapping: what we did until #130, dropped when alpha-7 pinned the wrap range to one native unit.
- Either loop closed on SystemCore: 200 Hz instead of 1 kHz, with a CAN round trip per iteration.
