# Characterise on the ground with WPILib's SysId

Drive, steer and whole-robot rotation are characterised with WPILib's SysId log and analyser, using upstream's Commands v3 `SysIdRoutine`, on the ground and under a held button whose release cancels the run, because kS and kV measured on blocks describe the motor, not the drive base. The voltage column is the SPARK's applied output × bus voltage, with Status0 raised to the loop rate on the one SPARK under test, because logging requested volts let a current-limited step inflate kA by 14 % in simulation.

## Considered Options

- A hand-rolled ramp: the analyser cannot open its log.
- REV's `.revlog` as the data path.
- A local Commands v3 port of `SysIdRoutine`: carried until commandsv3 shipped `org.wpilib.command3.sysid.SysIdRoutine` in alpha-8, then dropped for upstream's.
