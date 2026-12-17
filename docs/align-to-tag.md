# Lesson: line up 5 feet in front of an AprilTag

The code is `AlignToTag.java`. The camera is `limelight-front`. This note is for branch `limelight-madan-poc`. Hold the right bumper to run it. Let go and the robot stops.

## The goal

We wanted a simple command that parks the robot in front of AprilTag 30:

- about 5 feet out from the tag
- centered on the tag, not off to the side
- facing the tag

## What we did

We wrote that command ourselves instead of using a path library. The Limelight measures the robot from the tag. About 50 times a second the command asks three questions:

1. How far in front of the tag are we? We want 5 feet (1.52 meters).
2. Are we left or right of the tag? We want the middle.
3. Are we turned toward the tag? We want to be facing it.

Each answer is an **error**: where we are, minus where we want to be. A number in the code, **K** (called `KP`), turns that error into a speed:

```text
speed = K * error
```

Too far, and we drive forward. Too close, and we back up. Off to the right, and we slide left. Zero error means we are on the goal. A bigger K chases harder. A smaller K creeps. We cap the speed at 0.5 meters per second so a big error cannot send the robot flying.

Example: we are 3.0 meters out. Error is `3.0 - 1.52 = 1.48` meters. `0.8 * 1.48` is about 1.2 m/s, and the cap cuts that to 0.5 m/s forward.

The command is done only when all three errors are small at the same time. Those "close enough" numbers are the tolerances: about 3 inches for distance, 2 inches for left/right, and 3 degrees for heading.

This is the P in a [PID controller](https://en.wikipedia.org/wiki/PID_controller). PID is a common way to drive a robot toward a goal. It has three parts:

- **P** is proportional. Speed depends on how far off you are right now. `speed = K * error`. This is the only part we use.
- **I** is integral. It adds up the error over time, so a small leftover error eventually gets fixed.
- **D** is derivative. It looks at how fast the error is changing and slows you down as you reach the goal. That part reduces wobble.

Our command is a P controller. It is simple enough to read, and it can wiggle, because it still has speed when the error hits zero and then overshoots.

## What we ran into

The Limelight number for "out from the tag" (`pose.getZ()`) came back **negative** while we were standing in front of the tag. We saw about `-1.05` when we were only a few feet away.

The first version treated that negative number as the distance. The goal is `+1.52`. The error was about `-1.05 - 1.52 = -2.6`, so the robot drove backward at full speed. Backing up made the reading more negative (`-1.05`, then `-3.65`), so it kept going. It never decided it was done. It stopped when the camera lost the tag or someone let go of the bumper, about 5 meters away on a tape measure.

The goal was never 5 meters. The sign was backward, so the robot drove away from 5 feet instead of toward it.

The fix on this branch flips the sign:

```java
double metersInFront = -pose.getZ();
```

Now `-1.05` counts as `+1.05` meters (about 3.4 feet). From there the robot only backs up to 5 feet.

We also saw a wiggle once the robot reached the center line. Strafe kept correcting even when we were an inch off center, so it slid past the middle and came back. A wider "close enough" band does not stop that. It only lets the command quit while we are still off center. One fix to try on this command: if we are already within 4 inches of center, set the strafe speed to 0. The finish check for left/right has to be at least 4 inches too, or the command will never end.

## Next step: tools that come with WPILib

We do not have to keep writing `speed = K * error` by hand. WPILib already has the next version of this same idea.

`ProfiledPIDController` is still a P controller, with a speed limit and an acceleration limit added. The robot is told to approach gently instead of still moving when the error hits zero. Students can still see the error and the K. The camera still has to see tag 30 the whole time, and the minus sign is still ours to get right.

The step after that is to give WPILib one goal pose instead of three separate errors. A pose is x, y, and heading together: "1.52 m in front of the tag, centered, facing it." `HolonomicDriveController` is the swerve class for this. It runs PID on x, PID on y, and a profiled PID on heading, then outputs forward, strafe, and turn. This is the usual "drive to a pose" example in the WPILib docs. It drives straight at that pose. It will not steer around another robot.

## Next step after that: PathPlanner

PathPlanner is already set up on this drivetrain for autos. WPILib also ships the season's AprilTag map, so tag 30 has a known spot on the field. Five feet in front of that spot is a pose. PathPlanner can build a path to that pose on the fly and follow it with acceleration limits. If the camera loses the tag for a moment, the path can keep going from the robot's remembered position.

That only works if the robot's field position is actually right. Our align command trusts the live camera every cycle and does not update the swerve pose. A path planner will drive to the wrong place with confidence if that pose is wrong. The setup work is feeding the Limelight's pose into the drivetrain first.

For this lesson, stay with the command we wrote until the sign fix is tested on the robot. The WPILib controllers are the same math with less of it written by hand. PathPlanner is the library version, after the robot knows where it is on the field.
