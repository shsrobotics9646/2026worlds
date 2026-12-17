# Lesson: line up 5 feet in front of an AprilTag

New words are links. Open them when you want the longer explanation.

Hold the right [bumper](https://docs.wpilib.org/en/stable/docs/software/commandbased/binding-commands-to-triggers.html) to run this. The robot drives until it is about 5 feet in front of [AprilTag](https://docs.wpilib.org/en/stable/docs/software/vision-processing/apriltag/apriltag-intro.html) 30, lined up on the tag, and facing it. Let go of the bumper and it stops.

The code is the [command](https://docs.wpilib.org/en/stable/docs/software/commandbased/what-is-command-based.html) `AlignToTag.java`. The camera is a [Limelight](https://docs.limelightvision.io/docs/docs-limelight/getting-started/summary) named `limelight-front`. This note matches branch `limelight-madan-poc`.

## The goal

Park the robot in front of tag 30:

- about 5 feet out from the tag (1.52 meters)
- in the middle, not off to the left or right
- turned to face the tag

## What we did

We wrote the command ourselves so we could see the math. The Limelight measures where the robot is compared with the tag. About 50 times a second the command asks three questions:

1. How far in front of the tag are we? We want 5 feet.
2. Are we left or right of the tag? We want the middle.
3. Are we turned toward the tag? We want to be facing it.

**[Error](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/introduction-to-pid.html)** is the answer to each question. It is where we are, minus where we want to be.

- Too far: the error is a positive number, so we drive forward.
- Too close: the error is a negative number, so we back up.
- Off to the right: we slide left. Sliding sideways is called strafing. On our robot, left is the positive side of the [coordinate system](https://docs.wpilib.org/en/stable/docs/software/basic-programming/coordinate-system.html).
- An error of 0 means we are on the goal.

**K** is the number in the code named `KP`. It is the [proportional](https://en.wikipedia.org/wiki/PID_controller#Proportional_term) part of a controller. It turns an error into a speed:

```text
speed = K * error
```

In Java, `*` means multiply. A bigger K chases the goal harder. A smaller K creeps. We also refuse to go faster than 0.5 meters per second, so a huge error cannot send the robot flying. That limit is a cap, written in code with `MathUtil.clamp`.

Example: the robot is 3.0 meters out. The error is `3.0 - 1.52 = 1.48` meters. `0.8 * 1.48` is about 1.2 meters per second. The cap cuts that down to 0.5.

The command is finished only when all three errors are small at the same time. Those "close enough" numbers are the [tolerances](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/pidcontroller.html): about 3 inches for distance, 2 inches for left and right, and 3 degrees for which way we are facing.

## This is the P in PID

A [PID controller](https://en.wikipedia.org/wiki/PID_controller) is a standard way to move a robot toward a goal and then stop. [WPILib](https://docs.wpilib.org/en/stable/index.html), the library FIRST gives every team, has a [short intro](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/introduction-to-pid.html) and a [video](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/pid-video.html). PID has three parts:

- **P** means proportional. Speed depends on how far off you are right now. `speed = K * error`. This is the only part our command uses.
- **I** means [integral](https://en.wikipedia.org/wiki/PID_controller#Integral_term). It adds up the error over time. A small error that will not go away eventually gets a bigger push.
- **D** means [derivative](https://en.wikipedia.org/wiki/PID_controller#Derivative_term). It watches how fast the error is changing and slows the robot down as it reaches the goal. That is the part that cuts down wobble.

Our command is only a P controller. It is short enough to read. It can wiggle, because the robot is still moving when the error hits 0, so it rolls past the goal and has to come back.

## What we ran into

The Limelight reports a [pose](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/geometry/pose.html): one object that holds x, y, z, and which way the robot is turned. In Java, `pose.getZ()` means "ask that object for its z number." Limelight's [tag coordinates](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-coordinate-systems) call z the direction straight out of the tag.

On our robot that z number was **negative** while we were standing in front of the tag. We saw about `-1.05` when we were only a few feet away.

The first version used that negative number as the distance. The goal is `+1.52`. The error was about `-1.05 - 1.52 = -2.6`, so the command drove backward at full speed. Backing up made the reading more negative (`-1.05`, then `-3.65`), so it kept going. It never decided it was done. It stopped when the camera lost the tag, or when someone let go of the bumper. A tape measure said we were about 5 meters away.

The goal in the code was never 5 meters. The sign was backward, so the robot drove away from 5 feet instead of toward it.

The fix on this branch flips the sign. The minus in front of `pose.getZ()` turns a negative reading into a positive distance:

```java
double metersInFront = -pose.getZ();
```

Now `-1.05` counts as `+1.05` meters, about 3.4 feet. From there the robot only backs up to 5 feet.

We also saw a wiggle at the center line. The sideways speed was still `0.8 * sideError` when we were an inch off center, so the robot slid past the middle and came back. Making the tolerance wider does not stop that wiggle. It only lets the command quit while we are still off center. One change to try later: if we are already within 4 inches of center, set the sideways speed to 0. The "close enough" check for left and right has to be at least 4 inches too. If we stop sliding at 4 inches but still require 2 inches to finish, the command never ends.

## Next step: tools that come with WPILib

We do not have to keep writing `speed = K * error` by hand. WPILib already has the next version of this same idea.

[`ProfiledPIDController`](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/profiled-pidcontroller.html) is still a P controller. It adds a speed limit and an acceleration limit, so the robot speeds up and slows down gently instead of still moving when the error hits 0. You can still see the error and the K. The camera still has to see tag 30 the whole time, and the minus sign is still ours to get right.

The step after that is to hand WPILib one goal pose instead of three separate errors. The goal pose means "1.52 meters in front of the tag, in the middle, facing the tag." [`HolonomicDriveController`](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/trajectories/holonomic.html) is the WPILib class for a [swerve](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/swerve-drive-odometry.html) drive. It runs a PID on x, a PID on y, and a profiled PID on heading, then tells the wheels to drive forward, slide sideways, and turn. This is the usual "drive to a pose" example in the WPILib docs. It drives straight at that pose. It will not steer around another robot.

## Next step after that: PathPlanner

[PathPlanner](https://pathplanner.dev/) is already set up on this robot for autonomous paths. WPILib also ships a map of the season's AprilTags, so tag 30 has a known spot on the field. Five feet in front of that spot is a pose. PathPlanner can build a path to that pose while the match is running and follow it with acceleration limits. If the camera loses the tag for a moment, the path can keep going from the position the robot remembers. That remembered position is [odometry](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/intro-and-chassis-speeds.html).

That only works if the remembered position is actually right. Our align command trusts the live camera every cycle. It does not update the swerve pose. A path planner will drive to the wrong place, confidently, if that pose is wrong. The setup work is feeding the Limelight pose into the drivetrain first.

For this lesson, stay with the command we wrote until the sign fix is tested on the robot. The WPILib controllers are the same math with less of it written by us. PathPlanner is the library version, after the robot knows where it is on the field.

## Words from this lesson

- [AprilTag](https://docs.wpilib.org/en/stable/docs/software/vision-processing/apriltag/apriltag-intro.html). A printed square code the camera can identify. Tag 30 is one specific tag on the field. The original project page is [here](https://april.eecs.umich.edu/software/apriltag).
- [Command](https://docs.wpilib.org/en/stable/docs/software/commandbased/what-is-command-based.html). A piece of robot behavior with a start, a repeat, and an end. `AlignToTag` is one command. The right bumper [starts and stops](https://docs.wpilib.org/en/stable/docs/software/commandbased/binding-commands-to-triggers.html) it.
- [Limelight](https://docs.limelightvision.io/docs/docs-limelight/getting-started/summary). The camera on the robot. Its [coordinate page](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-coordinate-systems) is the one that explains x, y, and z.
- [Pose](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/geometry/pose.html). Where something is and which way it faces. `pose.getZ()` is the z part of that measurement. The Java class is [`Pose3d`](https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/math/geometry/Pose3d.html).
- [Error](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/introduction-to-pid.html). Where you are minus where you want to be.
- [K, or KP](https://en.wikipedia.org/wiki/PID_controller#Proportional_term). How strongly the error becomes a speed. `speed = K * error`.
- [PID](https://en.wikipedia.org/wiki/PID_controller). Proportional, integral, and derivative. WPILib's page is [PID Control in WPILib](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/pidcontroller.html).
- [Tolerance](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/pidcontroller.html). How close counts as done.
- [ProfiledPIDController](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/profiled-pidcontroller.html). A PID that also limits speed and acceleration.
- [HolonomicDriveController](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/trajectories/holonomic.html). WPILib's helper for driving a swerve robot to a pose.
- [PathPlanner](https://pathplanner.dev/). The path library already installed on this robot.
- [Odometry](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/intro-and-chassis-speeds.html). The robot's running estimate of where it is on the field.
