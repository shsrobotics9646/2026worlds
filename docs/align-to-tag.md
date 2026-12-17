# Align to tag 30

Hold the right bumper. The robot drives until it is about 5 feet in front of AprilTag 30, lined up with the tag, and facing it. Let go of the bumper and it stops.

The code is `AlignToTag.java`. The camera is `limelight-front`. This note is for branch `limelight-madan-poc`.

## What the command is doing

The Limelight tells us where the robot is compared with the tag. About 50 times a second the command asks three questions:

1. How far in front of the tag are we? We want 5 feet (1.52 meters).
2. Are we left or right of the tag? We want the middle.
3. Are we turned toward the tag? We want to be facing it (180 degrees in the tag's frame).

**Error** is the answer to each question: where we are, minus where we want to be.

- Too far: error is positive, so we drive forward.
- Too close: error is negative, so we back up.
- Off to the right: we slide left.
- Zero error means we are on the goal.

**K** (the numbers called `KP` in the code) turns that error into a speed:

```text
speed = K * error
```

A bigger K chases harder. A smaller K creeps. We also cap the speed at 0.5 meters per second so a big error cannot send the robot flying.

Example: we are 3.0 meters out. Error is `3.0 - 1.52 = 1.48` meters. `0.8 * 1.48` is about 1.2 m/s, and the cap cuts that to 0.5 m/s forward.

The command is done only when all three errors are small at the same time. Those "close enough" numbers are the tolerances: about 3 inches for distance, 2 inches for left/right, and 3 degrees for heading.

## This is the P in PID

A [PID controller](https://en.wikipedia.org/wiki/PID_controller) is a common way to drive a motor or a robot toward a goal. It adds three corrections:

- **P** is proportional. Speed depends on how far off you are right now. `speed = K * error`. This is the only part we use.
- **I** is integral. It adds up the error over time, so a small leftover error eventually gets fixed.
- **D** is derivative. It looks at how fast the error is changing and slows you down as you reach the goal. That part is what reduces wobble.

Our command is a P controller. It is simple, and it can wiggle, because it still has speed when the error hits zero and then overshoots.

## The minus sign

The Limelight number for "out from the tag" (`pose.getZ()`) came back **negative** while we were standing in front of the tag. We saw about `-1.05` when we were only a few feet away.

The first version treated that negative number as the distance. The goal is `+1.52`. The error was about `-1.05 - 1.52 = -2.6`, so the robot drove backward at full speed. Backing up made the reading more negative (`-1.05`, then `-3.65`), so it kept going. It never decided it was done. It stopped when the camera lost the tag or someone let go of the bumper, about 5 meters away on a tape measure.

The goal was never 5 meters. The sign was backward, so the robot drove away from 5 feet instead of toward it.

The fix already on this branch flips the sign:

```java
double metersInFront = -pose.getZ();
```

Now `-1.05` counts as `+1.05` meters (about 3.4 feet). From there the robot only backs up to 5 feet.

## Wiggle, not in the code yet

Near the center, the robot still slid left and right. The strafe speed was `0.8 * sideError` even when we were an inch off center, so it overshot and came back.

Making the "close enough" band wider does not stop that wiggle. It only lets the command quit while we are still off center.

Next try, after the sign fix is tested: if we are already within 4 inches of center, set the strafe speed to 0 and keep fixing distance and heading. The finish check for left/right has to be at least 4 inches too. If we stop sliding at 4 inches but still require 2 inches to finish, the command will never end. If it still hunts after that, lower `STRAFE_KP` from `0.8` to about `0.4`.
