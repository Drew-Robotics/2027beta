# One CAN bus, and only odometry at the loop rate

All eight SPARKs and the Pigeon2 share one SystemCore bus, because a split drive base can fail half-working and still accept commands, which is worse than one that is plainly down; the cost is leaving CAN FD unused. Only odometry frames run at the loop rate, and everything else stays at diagnostic rates except the SPARK's setpoint readback (Status8), which is always on at 100 ms because it is the only way to tell a rebooted SPARK from an unreachable one.

## Considered Options

- Two buses, or the Pigeon2 alone on CAN FD.
- Closed-loop internals at the loop rate on all eight SPARKs: over the frame budget.
