# Drive-to-pose: two seeded profiles, a 5 mm feedforward fade and a quarter-mass wheel force

`DriveToPoseController` runs one `TrapezoidProfile` on the distance to the target and one on the heading error, each seeded from the measured velocity and each tracking its own setpoint, so a vision correction moves the error the feedback sees and not the plan (6328's form; 254 drops a velocity away from the target, and this keeps it). It finishes within 1 cm and 0.5°, held for 0.1 s, tighter than the path follower's 5 cm and 2°, because this is the command that puts the robot on a scoring pose.

## Considered Options

- The linear feedforward fading from 1 to 5 cm, as #210 and 6328 have it. At `SIM_GAINS`' drive kP the wheels brake on the acceleration feedforward, and faded from 5 cm the robot coasts 1.5 to 2 cm through the target, failing #210's 1 cm overshoot. It fades from 0 to 5 mm instead; widen it once a chassis has a stiffer velocity loop.
- No wheel force, as #210 says, since no planner ran. The drive feedforward then has only the reflected inertia's share of kA and the profile's acceleration goes mostly unfed, so each wheel is handed a quarter of the robot's mass times its acceleration (`Drive.quarterMassForce`), the one-kA-for-every-wheel model a trapezoid profile already assumes.
- A timeout fixed at the first plan's duration plus a margin. A vision jump past the reset error late in the plan re-seeds a profile that the old deadline then cuts short, so an estimate that jumps pushes the deadline to the new plan's end. A robot that has only fallen behind its own profile re-seeds too, and does not: that is what the timeout is for.
