# Lesson: line up 5 feet in front of an AprilTag

New words are links. Open them when you want the longer explanation.

Hold the right [bumper](https://docs.wpilib.org/en/stable/docs/software/commandbased/binding-commands-to-triggers.html) to run this. The robot drives until it is about 5 feet in front of [AprilTag](https://docs.wpilib.org/en/stable/docs/software/vision-processing/apriltag/apriltag-intro.html) 30, lined up on the tag, and facing it. Let go of the bumper and it stops.

The code is the [command](https://docs.wpilib.org/en/stable/docs/software/commandbased/what-is-command-based.html) `AlignToTag.java`. The camera is a [Limelight](https://docs.limelightvision.io/docs/docs-limelight/getting-started/summary) named `limelight-front`. This note matches branch `limelight-madan-poc`.

## Files to open

Check out branch `limelight-madan-poc`. These are the files this work changed. Read them in this order.

1. [AlignToTag.java](https://github.com/shsrobotics9646/2026worlds/blob/limelight-madan-poc/src/main/java/frc/robot/commands/AlignToTag.java). This is the new command. Start at `execute()`. That method runs about 50 times a second while the bumper is held. The distance line is `double metersInFront = -pose.getZ();`. The three speed lines are near the bottom of `execute()`, and `setControl` sends them to the wheels.
2. [RobotContainer.java](https://github.com/shsrobotics9646/2026worlds/blob/limelight-madan-poc/src/main/java/frc/robot/RobotContainer.java). This file connects the Xbox controller to commands. Find `driveController.rightBumper().whileTrue(new AlignToTag(drivetrain));`. `whileTrue` means "run while the bumper is held, stop when it is released." The same file creates the camera object: `new VisionSubsystem(drivetrain, "limelight-front")`. The joystick drive in this file is field-centric. The align command uses its own robot-centric speeds inside `AlignToTag`.
3. [VisionSubsystem.java](https://github.com/shsrobotics9646/2026worlds/blob/limelight-madan-poc/src/main/java/frc/robot/subsystems/VisionSubsystem.java). This is the camera subsystem. The constructor takes the Limelight name. The old pose print in `periodic()` is commented out, so it does not flood the console. `AlignToTag` does not call this subsystem. It reads the camera through `LimelightHelpers` itself.

An older command, `AlignToAprilTag.java`, was removed on this branch. The right bumper used to start that command. It now starts `AlignToTag`. If you cannot find `AlignToAprilTag`, that is expected.

PathPlanner is already configured in [CommandSwerveDrivetrain.java](https://github.com/shsrobotics9646/2026worlds/blob/limelight-madan-poc/src/main/java/frc/robot/subsystems/CommandSwerveDrivetrain.java), in `configureAutoBuilder()`. This branch did not change that file. The PathPlanner section at the bottom is a plan for later, not code that is already in the align command.

## The goal

Park the robot in front of tag 30:

- about 5 feet out from the tag (1.52 meters)
- in the middle, not off to the left or right
- turned to face the tag

## What we did

We wrote one new class, `AlignToTag`, and we hooked it up in `RobotContainer`. A class is a Java file that describes an object. `AlignToTag` [extends](https://docs.wpilib.org/en/stable/docs/software/commandbased/what-is-command-based.html) `Command`, which means it is a command. WPILib already knows how to run a command. We filled in the methods it calls.

### The command class

Open [AlignToTag.java](https://github.com/shsrobotics9646/2026worlds/blob/limelight-madan-poc/src/main/java/frc/robot/commands/AlignToTag.java). The top of the class holds the numbers we tune, the drivetrain, and the constructor. A constructor is the method that runs when someone writes `new AlignToTag(...)`.

`addRequirements(drivetrain)` tells WPILib "this command needs the drivetrain." The joystick command also needs the drivetrain. Only one of them can have it at a time, so the joystick pauses while we are aligning.

```java
public class AlignToTag extends Command {
    private static final String LIMELIGHT = "limelight-front";
    private static final int TAG_ID = 30;
    private static final double GOAL_METERS = Units.feetToMeters(5.0);

    private final CommandSwerveDrivetrain drivetrain;
    private final SwerveRequest.RobotCentric drive =
        new SwerveRequest.RobotCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private boolean aligned = false;

    public AlignToTag(CommandSwerveDrivetrain drivetrain) {
        addRequirements(drivetrain);
        this.drivetrain = drivetrain;
    }
}
```

`GOAL_METERS` is 5 feet, converted to meters. `aligned` starts false. We set it to true later, only when all three errors are small. `drive` is the speed request we send to the swerve wheels. It is robot-centric: forward, left, and turn are measured from the robot, not from the field.

### Methods a command has to fill in

`Command` has four methods we override. `@Override` means "replace the empty version that came with the parent class." WPILib calls them. We do not call them ourselves.

| Method | When WPILib calls it | What ours does |
|---|---|---|
| `initialize()` | Once, when the command starts | Ask the camera to prefer tag 30. Set `aligned` back to false. |
| `execute()` | About 50 times a second, until the command stops | Read the tag, compute three errors, drive. |
| `isFinished()` | After every `execute()` | Return `aligned`. `true` ends the command. |
| `end(boolean interrupted)` | Once, when the command stops | Set the wheel speeds to 0. |

`interrupted` is true when the command was canceled, for example when the driver lets go of the bumper. It is false when `isFinished()` returned true. Either way, we stop the wheels.

`initialize()` from the file:

```java
@Override
public void initialize() {
    LimelightHelpers.setPriorityTagID(LIMELIGHT, TAG_ID);
    aligned = false;
}
```

`isFinished()` from the file. This is the whole method. It does not drive. It only answers yes or no.

```java
@Override
public boolean isFinished() {
    return aligned;
}
```

`end()` calls our own helper, `stop()`. `stop()` is not one of the four WPILib methods. We wrote it so both `end()` and `execute()` can zero the wheels without copying that code.

```java
private void stop() {
    drivetrain.setControl(drive
        .withVelocityX(0)
        .withVelocityY(0)
        .withRotationalRate(0));
}

@Override
public void end(boolean interrupted) {
    stop();
}
```

`execute()` is the long one. Read it in three pieces. First, if the camera does not see tag 30, stop and leave the method. `return` means "do nothing else this cycle."

```java
@Override
public void execute() {
    if (!LimelightHelpers.getTV(LIMELIGHT)
        || (int) LimelightHelpers.getFiducialID(LIMELIGHT) != TAG_ID) {
        aligned = false;
        stop();
        return;
    }
```

Second, turn the camera pose into three errors. The minus on `pose.getZ()` is the sign fix from the test day. The file also prints these numbers with `System.out.println` so we can watch them while we drive. A print inside `execute()` repeats about 50 times a second. That is expected. It is not a one-time message.

```java
    Pose3d pose = LimelightHelpers.getBotPose3d_TargetSpace(LIMELIGHT);

    double metersInFront = -pose.getZ();
    double side = pose.getX();
    double heading = Math.PI - pose.getRotation().getY();

    double forwardError = metersInFront - GOAL_METERS;
    double sideError = side;
    double headingError = MathUtil.angleModulus(heading - Math.PI);

    aligned = Math.abs(forwardError) < DISTANCE_TOLERANCE_METERS
        && Math.abs(sideError) < SIDE_TOLERANCE_METERS
        && Math.abs(headingError) < HEADING_TOLERANCE_RADIANS;
```

Third, turn the errors into speeds and send them to the drivetrain. `&&` means "and." All three `aligned` checks have to be true together.

```java
    double forwardSpeed = MathUtil.clamp(
        FORWARD_KP * forwardError, -MAX_METERS_PER_SECOND, MAX_METERS_PER_SECOND);
    double strafeSpeed = MathUtil.clamp(
        STRAFE_KP * sideError, -MAX_METERS_PER_SECOND, MAX_METERS_PER_SECOND);
    double turnSpeed = MathUtil.clamp(
        -TURN_KP * headingError, -MAX_RADIANS_PER_SECOND, MAX_RADIANS_PER_SECOND);

    drivetrain.setControl(
        drive.withVelocityX(forwardSpeed)
            .withVelocityY(strafeSpeed)
            .withRotationalRate(turnSpeed));
}
```

### RobotContainer starts the command

Nothing runs `AlignToTag` until [RobotContainer.java](https://github.com/shsrobotics9646/2026worlds/blob/limelight-madan-poc/src/main/java/frc/robot/RobotContainer.java) says so. `RobotContainer` is the class that connects buttons to commands. Inside `configureBindings()`:

```java
driveController.rightBumper().whileTrue(new AlignToTag(drivetrain));
```

Read that line from left to right.

- `driveController` is the driver's Xbox controller.
- `rightBumper()` is the right bumper button.
- `whileTrue` starts the command when the bumper is pressed and cancels it when the bumper is released. Canceling still calls `end()`, so the wheels stop. We tried `onTrue` first. `onTrue` starts the command and then leaves it running until `isFinished()` is true. During the first tests `aligned` stayed false, so the command never ended. `whileTrue` fixed that.
- `new AlignToTag(drivetrain)` builds the command and hands it our drivetrain. That calls the constructor above.

The same file creates the camera. The string has to match the Limelight name in `AlignToTag`:

```java
private final VisionSubsystem visionSubsystem =
    new VisionSubsystem(drivetrain, "limelight-front");
```

The Limelight measures where the robot is compared with the tag. About 50 times a second, `execute()` asks three questions:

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

The fix on this branch flips the sign. The minus in front of `pose.getZ()` turns a negative reading into a positive distance. Open `AlignToTag.java` and find `execute()`. This line is already in the file:

```java
double metersInFront = -pose.getZ();
```

The old line, which we do not want, was `double metersInFront = pose.getZ();` with no minus. Now `-1.05` counts as `+1.05` meters, about 3.4 feet. From there the robot only backs up to 5 feet.

We also saw a wiggle at the center line. The sideways speed was still `0.8 * sideError` when we were an inch off center, so the robot slid past the middle and came back. Making the tolerance wider does not stop that wiggle. It only lets the command quit while we are still off center.

## Code we might change next

The rest of the code blocks in this lesson are a plan. They are not in the robot yet. Only the minus sign above is already in `AlignToTag.java`. Read them in class. Do not paste them in until we test the sign fix on the real robot.

### Stop sliding when we are close enough

Inside 4 inches of center, we want the sideways speed to be 0. Forward and turn keep going. Four inches is about 0.10 meters. `Units.inchesToMeters(4.0)` does that conversion so we do not have to remember 0.102.

In `AlignToTag.java`, find this line near the top:

```java
private static final double SIDE_TOLERANCE_METERS = 0.05;
```

Change it to the same 4 inches. If we stop sliding at 4 inches but still require 2 inches (`0.05`) to finish, the command never ends.

```java
private static final double SIDE_TOLERANCE_METERS = Units.inchesToMeters(4.0);
```

Then find the sideways speed line inside `execute()`:

```java
double strafeSpeed = MathUtil.clamp(STRAFE_KP * sideError, -MAX_METERS_PER_SECOND, MAX_METERS_PER_SECOND);
```

Replace that one line with an `if`. `Math.abs` throws away the minus sign, so both "4 inches left" and "4 inches right" count as close.

```java
double strafeSpeed = 0.0;
if (Math.abs(sideError) > Units.inchesToMeters(4.0)) {
    strafeSpeed = MathUtil.clamp(
        STRAFE_KP * sideError, -MAX_METERS_PER_SECOND, MAX_METERS_PER_SECOND);
}
```

Leave the `forwardSpeed` and `turnSpeed` lines alone. The `setControl(...)` call at the bottom of `execute()` stays the same. It already sends `strafeSpeed` to the wheels.

## Next step: tools that come with WPILib

We do not have to keep writing `speed = K * error` by hand. WPILib already has the next version of this same idea.

[`ProfiledPIDController`](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/profiled-pidcontroller.html) is still a P controller. It adds a speed limit and an acceleration limit, so the robot speeds up and slows down gently instead of still moving when the error hits 0. You can still see the error and the K. The camera still has to see tag 30 the whole time, and the minus sign is still ours to get right.

Today those three speeds are written by hand:

```java
double forwardSpeed = MathUtil.clamp(FORWARD_KP * forwardError, -MAX_METERS_PER_SECOND, MAX_METERS_PER_SECOND);
double strafeSpeed = MathUtil.clamp(STRAFE_KP * sideError, -MAX_METERS_PER_SECOND, MAX_METERS_PER_SECOND);
double turnSpeed = MathUtil.clamp(-TURN_KP * headingError, -MAX_RADIANS_PER_SECOND, MAX_RADIANS_PER_SECOND);
```

A profiled controller replaces the `K * error` math. You create it once, next to the other fields at the top of the class. The `0.8` is still K. `0.5` is the fastest speed, in meters per second. `1.0` is the fastest change in speed, in meters per second squared. That second number is what makes the start and stop gentle.

```java
private final ProfiledPIDController distanceController =
    new ProfiledPIDController(
        0.8, 0.0, 0.0,
        new TrapezoidProfile.Constraints(0.5, 1.0));
```

Inside `execute()`, after `metersInFront` is computed, ask the controller for a speed. `calculate` wants the measurement first and the goal second.

```java
double forwardSpeed = -distanceController.calculate(metersInFront, GOAL_METERS);
```

The minus sign here is a different one from `pose.getZ()`. WPILib's answer is positive when the measured distance is smaller than the goal. On our robot, a distance that is too big means "drive forward," which is also positive. The two positives mean opposite things, so this line flips WPILib's answer. Sideways and turn would each get their own controller, with the same kind of sign check on the practice field before anyone trusts it.

The step after that is to hand WPILib one goal [pose](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/geometry/pose.html) instead of three separate errors. The goal pose means "1.52 meters in front of the tag, in the middle, facing the tag." [`HolonomicDriveController`](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/trajectories/holonomic.html) is the WPILib class for a [swerve](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/swerve-drive-odometry.html) drive. It runs a PID on x, a PID on y, and a profiled PID on heading. The object you create once looks like this. The first two PIDs are left/right and forward. The third is turning, and it is the profiled one.

```java
private final HolonomicDriveController driveController =
    new HolonomicDriveController(
        new PIDController(1.0, 0.0, 0.0),
        new PIDController(1.0, 0.0, 0.0),
        new ProfiledPIDController(
            1.0, 0.0, 0.0,
            new TrapezoidProfile.Constraints(Math.PI, Math.PI)));
```

Inside `execute()` you build two poses from numbers you already have. `new Pose2d(x, y, rotation)` packs them into one object. `Rotation2d` is a heading. `Math.PI` radians is 180 degrees, which is "facing the tag" in our command.

```java
Pose2d whereWeAre = new Pose2d(metersInFront, side, new Rotation2d(heading));
Pose2d whereWeWant = new Pose2d(GOAL_METERS, 0.0, new Rotation2d(Math.PI));

ChassisSpeeds speeds = driveController.calculate(
    whereWeAre, whereWeWant, 0.0, whereWeWant.getRotation());
```

`ChassisSpeeds` is forward speed, sideways speed, and turn speed. Those three numbers replace `forwardSpeed`, `strafeSpeed`, and `turnSpeed` in the `setControl(...)` call:

```java
drivetrain.setControl(
    drive.withVelocityX(speeds.vxMetersPerSecond)
        .withVelocityY(speeds.vyMetersPerSecond)
        .withRotationalRate(speeds.omegaRadiansPerSecond));
```

This still drives in a straight line at the pose. It will not steer around another robot. The x and y in `whereWeAre` have to use the same directions as `whereWeWant`. If those directions disagree, the robot drives away again, the same way the missing minus sign did.

## Next step after that: PathPlanner

[PathPlanner](https://pathplanner.dev/) is already set up on this robot for autonomous paths. WPILib also ships a map of the season's AprilTags, so tag 30 has a known spot on the field. Five feet in front of that spot is a pose. PathPlanner can build a path to that pose while the match is running and follow it with acceleration limits. If the camera loses the tag for a moment, the path can keep going from the position the robot remembers. That remembered position is [odometry](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/intro-and-chassis-speeds.html).

That only works if the remembered position is actually right. Our align command trusts the live camera every cycle. It does not update the swerve pose. A path planner will drive to the wrong place, confidently, if that pose is wrong. The setup work is feeding the Limelight pose into the drivetrain first.

When that pose is trustworthy, the align command can become a PathPlanner command. [`AutoBuilder`](https://pathplanner.dev/) is already configured on our drivetrain. `pathfindToPose` builds a path to one pose and follows it. The button binding in `RobotContainer.java` would point at that command instead of `new AlignToTag(drivetrain)`.

First find tag 30 on the season map and stand 5 feet in front of it. `transformBy` moves a pose by a fixed step. Five feet straight out from the tag, then a 180 degree turn so the robot faces the tag:

```java
AprilTagFieldLayout tags = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
Pose2d tagOnField = tags.getTagPose(30).orElseThrow().toPose2d();

Transform2d fiveFeetInFront = new Transform2d(
    new Translation2d(Units.feetToMeters(5.0), 0.0),
    Rotation2d.k180deg);
Pose2d goal = tagOnField.transformBy(fiveFeetInFront);
```

`kDefaultField` means "this season's field." The name of that constant can change. Check the [WPILib field page](https://docs.wpilib.org/en/stable/docs/software/vision-processing/apriltag/apriltag-intro.html) for the current season before you type it. `orElseThrow()` means "stop if tag 30 is missing from the map," instead of driving to an empty pose.

Then build the command. The four numbers in `PathConstraints` are top speed (meters per second), how fast speed may change, top turn speed (radians per second), and how fast turn speed may change. `0.0` at the end means "be stopped when you arrive."

```java
Command driveToTag = AutoBuilder.pathfindToPose(
    goal,
    new PathConstraints(1.0, 1.0, Math.PI, Math.PI),
    0.0);
```

In `configureBindings()` the bumper line would change from `new AlignToTag(drivetrain)` to `driveToTag`. Hold the bumper, the path runs. Let go, it cancels, the same way our command does today.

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
- [`ChassisSpeeds`](https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/math/kinematics/ChassisSpeeds.html). One object holding forward speed, sideways speed, and turn speed.
- [`AprilTagFieldLayout`](https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/apriltag/AprilTagFieldLayout.html). WPILib's map of where every AprilTag sits on the field.
