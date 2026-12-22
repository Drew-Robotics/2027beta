# Scoring steers by a second pose estimate, fed only the target's tags

A structure can stand centimetres off the layout, and in a game like 2025 that is the whole allowance, so `Vision.poseAgainst(tags)` keeps a second `PoseEstimator` on the same wheels and gyro that hears only those tags: it moves with the structure, where the field's estimate averages it against everything else. In the match bench (branch `gtsam-robust`, six held-out seeds, simulation only) it took landings with the pose within 3 cm and 1° of a reef-like face from 159 to 215 of 324.

## Considered Options

- Two GTSAM graphs, one for the field and one for the target: 178 of 324 as tuned beforehand, and 211 with another outlier loss that was picked after seeing the score.
- Learning each structure's offset: it costs about eight times the solve and answers a question scoring does not ask.
- Falling back to the field pose after a hit, or when the two disagree by 0.5 m: on the practice seeds it cost landings (92 of 162 against 113), because docking is itself a hit.

## Consequences

It exists only while something asks for it every loop, and is the field's estimate until one of its tags is accepted, after 2.5 s without one, and after a `resetPose`. Each handover is a step, which `DriveToPoseController` already takes as a vision correction.

It is for close scoring, not for shooting on the move. A shove with none of its tags in view leaves it on sliding wheels for up to the 2.5 s: in the hub runs it put 91.5% of shots in against the field pose's 94.9%.

It cannot see a camera mount that is off, or a tag that is off its own structure.

A frame that also holds other tags is solved again on the robot from the target's corners, because the coprocessor's solve used them all. That needs OpenCV, which `Vision.nativesLoad` loads at startup.
