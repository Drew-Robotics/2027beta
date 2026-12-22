# Module loops close on the SPARK

Both module loops close on the SPARK at 1 kHz, with kS and kV in `FeedForwardConfig` and nowhere else; drivebase-level `kA` goes in as `arbFeedforward` on the auto path only. Steer closes on the motor's own encoder, seeded from the analog absolute sensor with the module offset applied in the seed, and takes the short way round by writing an offset, accepting the reduction's backlash, because since REVLib alpha-7 the SPARK wraps over exactly one native unit and can no longer close on the analog (`docs/research/revlib-alpha7-units.md`).

## Considered Options

- Steer closed on the analog sensor with device position wrapping: what we did until #130, dropped when alpha-7 pinned the wrap range to one native unit.
- Either loop closed on SystemCore: 200 Hz instead of 1 kHz, with a CAN round trip per iteration.

## Consequences

All from the 2026 robot (`docs/research/steer-encoder-2026.md`); the code changes are #228.

- The seed is only as good as `STEER_SENSOR_SPAN`, and its 5 V is unverified. The claim behind it, that the encoder and the SPARK's ADC share a rail so supply variation cancels, is unverified too: one module turn measured about 5.15 V while the Flex read no higher than about 5.0 V.
- A seed can land about 10° off just past the wrap, where readings from 0 to about 0.10 V match two angles, and up to half a turn off on a one-sample spike at the wrap. Nothing gates either yet.
- Leave the encoder's J2 jumper unsoldered. It shorts the board's 5 V rail to its 3.3 V rail, and Thrifty advises against powering a bridged board at 5 V. The risk is damage to the sensor; the output range does not change.
