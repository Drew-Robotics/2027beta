# Module loops close on the SPARK

Both module loops close on the SPARK at 1 kHz, with kS and kV in `FeedForwardConfig` and nowhere else; drivebase-level `kA` goes in as `arbFeedforward` on the auto path only. Steer closes on the motor's own encoder, seeded from the analog absolute sensor with the module offset applied in the seed, and takes the short way round by writing an offset, accepting the reduction's backlash, because since REVLib alpha-7 the SPARK wraps over exactly one native unit and can no longer close on the analog (`docs/research/revlib-alpha7-units.md`).

## Considered Options

- Steer closed on the analog sensor with device position wrapping: what we did until #130, dropped when alpha-7 pinned the wrap range to one native unit.
- Either loop closed on SystemCore: 200 Hz instead of 1 kHz, with a CAN round trip per iteration.

## Consequences

Measurements and sources are in `docs/research/steer-encoder-2026.md`.

- The seed is only as good as `STEER_SENSOR_SPAN`. It is 5.15 V, the 2026 robot's measured slope, and unverified on any other. The earlier 5 V assumed the encoder and the SPARK's ADC share a rail so supply variation cancels; that is unverified too, and the Flex read no higher than about 5.0 V.
- Just past the wrap, readings from 0 to about 0.10 V match two angles about 10° apart, so a reading below `STEER_SEED_MIN_READING` never replaces a good seed. A module with no good seed uses it anyway, because about 10° off is better than an arbitrary count. A one-sample spike at the wrap can still seed up to half a turn off; that gate is #228.
- Leave the encoder's J2 jumper unsoldered. It shorts the board's 5 V rail to its 3.3 V rail, and Thrifty advises against powering a bridged board at 5 V. The risk is possible damage to the sensor; the output range does not change.
