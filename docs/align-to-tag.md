# Align to tag 30

Hold the right bumper. `AlignToTag` drives the robot until it is about 5 feet in front of AprilTag 30, centered on it, and facing it. Let go of the bumper and the command stops. The code is `src/main/java/frc/robot/commands/AlignToTag.java` on `limelight-madan-poc`. The camera is `limelight-front`.

The Limelight pose is measured from the tag. Each robot cycle (about 50 times a second) the command computes three errors and turns each one into a speed:

```text
forwardError = metersInFront - 1.524 m
sideError    = side - 0
headingError = heading - 180°

speed = K * error
```

`1.524` m is 5 feet (`Units.feetToMeters(5.0)`). Positive forward error means we are too far, so we drive forward. Positive side error means we are to the right of the tag, so we strafe left. This is the P in PID: speed is proportional to the error. There is no I term and no D term. K is the gain. It converts meters of mistake into meters per second, and it sets how hard we chase. Speeds are clamped so a huge error cannot exceed 0.5 m/s or 0.8 rad/s.

The command finishes only when all three errors are inside the tolerances at the same time. If the camera loses tag 30, speeds go to zero but the command keeps running until you release the bumper.

## Settings

| Name | Value | Meaning |
|---|---|---|
| Goal | 1.524 m | 5 feet out from the tag |
| `FORWARD_KP` | 0.8 | m/s of correction per meter of distance error |
| `STRAFE_KP` | 0.8 | m/s of correction per meter off center |
| `TURN_KP` | 1.2 | rad/s of correction per radian of heading error |
| Max drive | 0.5 m/s | Speed cap for forward and strafe |
| Max turn | 0.8 rad/s | Turn cap |
| Distance tolerance | 0.08 m | About 3 inches. Close enough to finish |
| Side tolerance | 0.05 m | About 2 inches |
| Heading tolerance | 3 degrees | Close enough to be square |

Example: 3.0 m in front gives `3.0 - 1.524 = +1.476` m of error. `0.8 * 1.476 = 1.18` m/s, which the cap cuts to 0.5 m/s forward. At 1.05 m the error is `-0.474` m, so the robot backs up at about 0.38 m/s.

## The minus sign

Limelight target-space Z points out of the tag. On our robot, `pose.getZ()` is **negative** while we are in front of the tag. The first version used that raw value as the distance:

```java
double metersInFront = pose.getZ(); // was about -1.05 while we were in front
```

The goal is `+1.524`. Error was then `-1.05 - 1.524 = -2.57`, so we commanded full reverse. Backing up made Z more negative (`-1.05` toward `-3.65`), so the error got worse and we kept backing up. `aligned` never became true, because that only happens within 8 cm of `+1.524`. The robot stopped when the tag left the camera or the bumper was released, about 5 m away on a tape measure. The last print of `-3.65` was not a 5-foot goal being treated as 5 meters. The goal in code was already 1.524 m. We were driving away from a target on the other side of zero.

The fix on this branch is:

```java
double metersInFront = -pose.getZ();
```

`-1.05` becomes `+1.05` m (about 3.4 ft). The robot then backs up only as far as 5 feet.

## Wiggle, not fixed yet

Once we reached the center line, strafe kept correcting by `0.8 * sideError`, including when we were an inch off. A P-only loop still has speed as the error crosses zero, so it overshoots and comes back. That is the wiggle. Widening the finish tolerance does not remove it. It only lets the command end while we are still farther off center.

The next change, not in the code yet: if the side error is inside 4 inches (0.102 m), set strafe speed to 0 and keep driving the other two axes. The side tolerance used to finish has to be at least 4 inches too. If we stop strafing at 4 inches but still require 2 inches to finish, `aligned` never becomes true. After a test with the distance sign fixed, lower `STRAFE_KP` toward `0.4` if it still hunts.
