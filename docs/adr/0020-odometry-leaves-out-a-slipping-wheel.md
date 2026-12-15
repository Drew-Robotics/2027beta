# The fused estimate leaves a slipping wheel out of the odometry twist

Each robot loop, `SlipRejectingKinematics` takes the gyro's yaw over the cycle, fits only the chassis translation to the four wheels, and scores each wheel by its distance from the fit of the other three, along the wheel, in m/s. The largest set of wheels that agree within `SLIP_RESIDUAL_LIMIT` is believed; a wheel outside it for `SLIP_ONSET_CYCLES` is flagged, held for `SLIP_HOLD_CYCLES`, and left out of that cycle's twist, keeping at least two wheels and using all four if fewer are left. It sits inside WPILib's own `PoseEstimator3d` as the `Kinematics` its `Odometry3d` calls, so replay, interpolation and the Kalman step stay WPILib's. Only the fused estimate uses it: the odometry-only estimate stays plain WPILib, the uncorrected wheel record the fused one is compared against. In simulation, a hard launch and stop and an off-centre hit on the hub at the 0.20 m centre of mass end 0.15 m from the true pose with it and 0.26 m without (`SlipDetectionSimTest`).

## Considered Options

- Inflating odometry's standard deviations while a wheel slips: `PoseEstimator3d`'s state deviations have no setter in the pinned wpimath.
- A plain four-wheel fit and its residuals: the slipping wheel shows only three quarters of its slip and every other wheel a quarter, so a large slip flags healthy wheels too.
- The residual as a 2D distance: a wheel's encoder measures nothing across it, and with the wheels straight the across-wheel part is only the gyro's rotation, so a hit that turned the robot split the wheels front from back and the fit believed the wrong pair.
- Breaking a two-against-two split by applied torque, as #211 proposed: the estimator has no torque. The pair whose fit is nearer the last cycle's believed translation wins instead, since a body cannot change speed by a slip's worth in 5 ms.
- The ticket's starting thresholds, 0.25 m/s and a four-cycle hold. The limit is three times the simulated FigureEight's no-slip p99.9 (0.040 m/s). The hold is one cycle because odometry reads the plant a loop late, and any longer flags a wheel more than two cycles after `Sim/ModuleSlip` cleared.

## Consequences

It cannot see what fits one rigid body: all four wheels spinning together against a wall, or a pure sideways shove. The simulated gyro is handed the true yaw rate, which flatters the metric.

The limit is `[unverified]` on carpet. Robot2026's match logs (`docs/research/robot2026-match-logs.md` §4.1) put a free-ω four-wheel residual at 0.28 m/s median while driving straight, from slip, scrub, compliance and steering transients mixed together, so bring-up must measure our residual (`Odometry/ModuleResidual`) on carpet before trusting 0.12 m/s. A limit set too low costs wheels, not the estimate: at least two always remain.
