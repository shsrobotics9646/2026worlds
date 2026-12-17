# Who's driving? A FIRST robotics lesson with AprilTag 30

<details>
<summary>New to Java? Open this 30-second guide. Otherwise, skip to the challenge.</summary>

A [class](https://dev.java/learn/classes-objects/) is a blueprint. `AlignToTag` describes how to line up. `new AlignToTag(drivetrain)` uses that blueprint to create one **object**: the command WPILib can run. A **method** is a named action. WPILib calls `execute()` to do one step of the job.

```java
double forwardError = metersInFront - GOAL_METERS;
```

Read it right to left: “Subtract the goal from our distance, then save the answer as `forwardError`.” The `=` stores the result. `double` tells Java the number can have a decimal point.

Other [types of values](https://docs.oracle.com/javase/tutorial/java/nutsandbolts/datatypes.html) you'll see: `int` for a whole number (`30`), `boolean` for a yes/no answer (`true` or `false`), and `String` for text (`"limelight-front"`).

</details>

**The challenge:** The driver holds the right bumper. Can we get the robot to park **5 feet from AprilTag 30**, centered on the tag and facing it? We want the driver to be able to take control back at any time.

We wrote a command called `AlignToTag`. In our first test, the robot backed away until it was roughly **5 meters** from the tag. It also wiggled near the center. The code already converted feet to meters correctly. One clue was a camera reading of `-1.05`. We'll work out what that minus sign did.

**Start with a prediction.** Imagine you're holding the bumper and the camera stops seeing the tag. The wheels stop. If you move the joystick now, who controls the robot? Keep your answer in mind as we follow one button press.

You can do this lesson with the code open and the robot turned off. Read sections 1–5 together, try the [class exercise](#6-be-the-scheduler), then pick a [next experiment](#7-what-could-we-try-next). The code excerpts come from branch `limelight-madan-poc`. The experiments are proposals.

## 1. Meet the parts of a FIRST robot

In the [FIRST Robotics Competition (FRC)](https://www.firstinspires.org/programs/frc/), teams build the robot and decide how it should behave. [WPILib](https://docs.wpilib.org/en/stable/docs/software/what-is-wpilib.html) gives teams reusable code for common jobs, like reading buttons and deciding when to run a command. We chose what the bumper means and how to respond to the camera.

Follow the information from the driver's hand to the wheels:

1. **Driver's laptop.** The Xbox controller plugs into the laptop. The [Driver Station](https://docs.wpilib.org/en/stable/docs/software/driverstation/driver-station.html) sends button and joystick values to the robot. It also tells the robot whether it is enabled and which mode it's in. Our example is during **Teleop**, the driver-controlled part of a match.
2. **Robot computer.** The [roboRIO](https://docs.wpilib.org/en/stable/docs/controls-overviews/control-system-hardware.html) runs our Java program. WPILib checks the buttons there. The laptop doesn't calculate the alignment speeds.
3. **Camera.** An [AprilTag](https://docs.wpilib.org/en/stable/docs/software/vision-processing/apriltag/apriltag-intro.html) is a printed pattern with a number. The [Limelight](https://docs.limelightvision.io/docs/docs-limelight/getting-started/summary) camera recognizes the pattern and estimates where the robot is relative to it. It shares those numbers through [NetworkTables](https://docs.wpilib.org/en/stable/docs/software/networktables/networktables-intro.html). Think of a shared list of names and values that different devices can read and update.
4. **Wheels.** The **drivetrain** is the part of the robot that moves it around. Our [swerve drive](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/swerve-drive-kinematics.html) has wheels that can steer independently. It can slide sideways without turning its front away from the tag. Our command requests a motion for the whole robot. [CTRE's drive software](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/mechanisms/swerve/swerve-requests.html) works out what each wheel should do.

**Why do we need three measurements?** Stand off to one side of a classroom door and turn to look at its center. You're looking right at the door, but you're not standing in the middle of the doorway. Facing, centering and distance are three different jobs.

## 2. Find the code that does each job

Our project uses WPILib's [command-based design](https://docs.wpilib.org/en/stable/docs/software/commandbased/what-is-command-based.html). A **subsystem** represents a part of the robot, like the drivetrain. A **command** is a job, like driving with the joystick or lining up on a tag. The **scheduler** is the part of WPILib that starts, runs and ends those jobs.

Open [the robot source folder](../src/main/java/frc/robot/). Use the links below to jump to the code. You don't need to read every line.

**Start with the files we changed:**

- [RobotContainer.java](../src/main/java/frc/robot/RobotContainer.java#L55-L89) connects the driver controls to the robot's jobs. Search for `rightBumper()`. We replaced the old `AlignToAprilTag` command with `AlignToTag`. The old file was removed on this branch.
- [commands/AlignToTag.java](../src/main/java/frc/robot/commands/AlignToTag.java) is the new job. Start with `TAG_ID` and `GOAL_METERS`, then find `execute()`. This is where we decide how to move.
- [subsystems/VisionSubsystem.java](../src/main/java/frc/robot/subsystems/VisionSubsystem.java) used to print camera data repeatedly. Its `periodic()` code is now commented out. **So how does alignment still see the tag?** `AlignToTag` reads `limelight-front` directly through [LimelightHelpers.java](../src/main/java/frc/robot/LimelightHelpers.java#L1458-L1461). It doesn't ask `VisionSubsystem` for the numbers.

**Two existing files make those changes work:** [Robot.java](../src/main/java/frc/robot/Robot.java#L23-L31) gives the scheduler a turn every time the robot program repeats. [CommandSwerveDrivetrain.java](../src/main/java/frc/robot/subsystems/CommandSwerveDrivetrain.java#L40-L42) makes the drive system a WPILib subsystem that commands can share.

Further reading: [How WPILib organizes a command-based project](https://docs.wpilib.org/en/stable/docs/software/commandbased/structuring-command-based-project.html).

## 3. Follow one bumper press

### At startup: connect the button once

[Main.java](../src/main/java/frc/robot/Main.java#L12-L14) starts the robot program. `Robot` creates a `RobotContainer`, which calls `configureBindings()`. A [binding](https://docs.wpilib.org/en/stable/docs/software/commandbased/binding-commands-to-triggers.html) connects something the driver does to a job the robot should run.

Find [this line in RobotContainer](../src/main/java/frc/robot/RobotContainer.java#L115-L116):

```java
driveController.rightBumper().whileTrue(new AlignToTag(drivetrain));
```

Read it aloud: “When the driver presses the right bumper, start aligning. If they release it while we're still aligning, cancel the job.”

`new AlignToTag(drivetrain)` creates the command **during setup**. It doesn't move the robot. The [constructor](../src/main/java/frc/robot/commands/AlignToTag.java#L41-L44), the setup code for that command, says what it needs:

```java
public AlignToTag(CommandSwerveDrivetrain drivetrain) {
    addRequirements(drivetrain);
    this.drivetrain = drivetrain;
}
```

`addRequirements` tells the scheduler that this job needs exclusive use of the drivetrain **while it runs**. The second line saves the same drivetrain that the joystick uses. We're giving two jobs access to one set of wheels.

**Does the whole robot have to wait?** No. The scheduler can run several jobs at once if they need different [subsystems](https://docs.wpilib.org/en/stable/docs/software/commandbased/subsystems.html). The joystick loses control of the wheels during alignment because both commands require the drivetrain. A command that only needs a different subsystem can keep running.

### During the match: check the buttons again and again

In [`Robot.robotPeriodic()`](../src/main/java/frc/robot/Robot.java#L27-L31), this line runs about once every 20 milliseconds, or 50 times per second:

```java
CommandScheduler.getInstance().run();
```

One pass is called a **cycle**. The [scheduler](https://docs.wpilib.org/en/stable/docs/software/commandbased/command-scheduler.html) calls subsystem `periodic()` methods, checks the buttons, runs scheduled commands and checks whether they're done. It also finds jobs for idle subsystems.

- **Before the press:** The [default command](../src/main/java/frc/robot/RobotContainer.java#L82-L89) reads the joystick. “Default” means the job WPILib schedules when nothing else needs that subsystem.
- **On the press:** The scheduler sees the bumper change from released to pressed. It interrupts the joystick command and starts `AlignToTag`. Both require the drivetrain, so they can't drive at the same time.
- **While aligning:** The scheduler asks `AlignToTag` what to do each cycle. The button doesn't contain a loop. `robotPeriodic()` keeps the scheduler running.
- **When alignment ends:** The drivetrain becomes available again. WPILib can schedule the joystick command again. If the stick is pushed forward, the robot can move as soon as the driver gets control back.

We tried `onTrue` first. It starts a job on the press, but releasing the button doesn't cancel it. `whileTrue` adds that cancellation. Neither one restarts a job that finishes while the button stays down. Release and press again for another attempt.

### If the robot moves by itself, is that Autonomous?

The driver can ask for help during Teleop without changing match modes. The bumper starts one job. **Autonomous** is a separate part of the match when the robot follows a routine without driver input.

Look at [`autonomousInit()` and `teleopInit()`](../src/main/java/frc/robot/Robot.java#L43-L64). Our robot schedules the selected routine when Autonomous begins and cancels it if it's still running when Teleop begins. Both modes use the same scheduler. That's why `teleopPeriodic()` can be empty even though the driver has working buttons.

## 4. Read the four methods WPILib calls

Open [AlignToTag.java](../src/main/java/frc/robot/commands/AlignToTag.java#L17-L44). `extends Command` makes this a WPILib [command](https://docs.wpilib.org/en/stable/docs/software/commandbased/commands.html). WPILib provides default behavior. We wrote our own versions of four methods, marked `@Override`. Follow the order the scheduler calls them, even though the file lists them in a different order.

### `initialize()` — What should happen once per attempt?

```java
@Override
public void initialize() {
    LimelightHelpers.setPriorityTagID(LIMELIGHT, TAG_ID);
    aligned = false;
}
```

We ask the camera to prefer tag 30 and clear the previous result. Imagine finishing one attempt and pressing the bumper again. The command created at startup is being reused. We don't want it to remember “I'm done.”

### `execute()` — What should happen this cycle?

**First, check the camera.** Read [the first decision](../src/main/java/frc/robot/commands/AlignToTag.java#L64-L71) before reading any math:

```java
if (!LimelightHelpers.getTV(LIMELIGHT)
    || (int) LimelightHelpers.getFiducialID(LIMELIGHT) != TAG_ID) {
    aligned = false;
    stop();
    return;
}
```

Read the `if` as “no valid target **or** the selected tag isn't 30.” The [camera values](https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api) are `tv` for target valid and `tid` for tag number. We ask for zero motion and skip the rest of `execute()` **for this cycle**. `return` doesn't end the command. If tag 30 comes back while the job is still running, the next cycle can use it.

**Next, measure.** A [pose](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/geometry/pose.html) tells us where something is and which way it's facing. `TargetSpace` means we're describing the robot's position from the tag, not from a corner of the field.

```java
Pose3d pose = LimelightHelpers.getBotPose3d_TargetSpace(LIMELIGHT);

double metersInFront = -pose.getZ();
double side = pose.getX();
double heading = Math.PI - pose.getRotation().getY();
```

These are [Limelight's tag coordinates](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-coordinate-systems). We use Z for distance out from the tag, X for distance to the side, and rotation around Y for the turn. **Heading** means which way the robot points. In our calculation, facing the tag is `Math.PI` [radians](https://en.wikipedia.org/wiki/Radian), another way to write 180°.

**Then, compare with the goal.** We call the difference an **error**. It tells us how far off we are and in which direction.

```java
double forwardError = metersInFront - GOAL_METERS;
double sideError = side;
double headingError = MathUtil.angleModulus(heading - Math.PI);
```

We want 1.524 meters of distance, zero sideways offset and a heading of 180°. [`angleModulus`](https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/math/MathUtil.html) keeps the turn short. If you're facing −179°, you're only 1° from 180°, not 359° away.

**Decide whether we're close enough.** A [tolerance](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/pidcontroller.html) is the amount of error we'll accept. `Math.abs` measures the size of the error, so 2 cm left and 2 cm right count the same. `&&` means **all three** checks must pass in the same cycle.

```java
aligned = Math.abs(forwardError) < DISTANCE_TOLERANCE_METERS
    && Math.abs(sideError) < SIDE_TOLERANCE_METERS
    && Math.abs(headingError) < HEADING_TOLERANCE_RADIANS;
```

Find the [three limits](../src/main/java/frc/robot/commands/AlignToTag.java#L32-L34): less than 8 cm (about 3 inches) from the target distance, 5 cm (about 2 inches) from center, and 3° from facing the tag. Passing just the side check doesn't turn sideways corrections off. `aligned` answers one question about the **whole job**.

**Finally, request movement.** [The speed calculations](../src/main/java/frc/robot/commands/AlignToTag.java#L98-L108) turn each error into a speed. This is where those three speeds go:

```java
drivetrain.setControl(
    drive.withVelocityX(forwardSpeed)
        .withVelocityY(strafeSpeed)
        .withRotationalRate(turnSpeed)
);
```

Here X and Y describe motion **from the robot's point of view**. Positive X is forward, positive Y is left and positive turn is counterclockwise. Sliding sideways is called **strafing**. The joystick normally uses field directions instead. [WPILib's diagrams](https://docs.wpilib.org/en/stable/docs/software/basic-programming/coordinate-system.html) show why those directions differ when the robot turns.

### `isFinished()` — Should the scheduler end this job?

```java
@Override
public boolean isFinished() {
    return aligned;
}
```

After `execute()`, the scheduler asks for a yes or no. `true` means the robot met all three tolerances. `false` means keep the command scheduled unless something cancels it.

### `end()` — What do we leave the drivetrain doing?

```java
@Override
public void end(boolean interrupted) {
    stop();
}
```

The scheduler calls `end(false)` for a normal finish and `end(true)` for an interruption, such as releasing the bumper early. Both call [`stop()`](../src/main/java/frc/robot/commands/AlignToTag.java#L46-L51), a helper our team wrote that requests zero forward, sideways and turn speeds.

**Answer to the opening question:** If the camera reports no tag, `AlignToTag` still owns the drivetrain. The joystick won't take over just because the wheels stopped. Releasing the bumper cancels the job and frees the drivetrain. **Stopping motion and ending a command are different actions.**

## 5. Solve the five-meter mystery

We wrote a [feedback loop](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/introduction-to-pid.html): measure, compare, move a little, then measure again. The next reading should bring the error closer to zero. Let's trace just the distance.

```java
private static final double GOAL_METERS = Units.feetToMeters(5.0);
private static final double FORWARD_KP = 0.8;
```

`GOAL_METERS` sets **where** we want to stop. The [unit conversion](https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/math/util/Units.html) gives exactly 1.524 m. `FORWARD_KP` is the **gain**: how strongly we react. For every meter of error we ask for 0.8 meters per second of correction, before applying the speed limit.

```java
double forwardSpeed = MathUtil.clamp(
    FORWARD_KP * forwardError, -MAX_METERS_PER_SECOND, MAX_METERS_PER_SECOND);
```

`clamp` keeps the answer between two limits. Forward and sideways speeds are each limited to ±0.5 m/s. Turning uses a gain of 1.2 and a separate limit of ±0.8 radians per second. These are requests, not measurements of how fast the wheels actually moved.

### Try the same camera reading twice

1. **Before the change:** We used `pose.getZ()` directly. At `-1.05`, the error was `-1.05 − 1.524 = -2.574 m`. Multiplying by 0.8 gives about `-2.06 m/s`. The limit cuts that to `-0.5 m/s`: back up. As we backed up, the reading became more negative, reaching `-3.65`. The error grew instead of shrinking.
2. **On this branch:** We [changed one sign](https://github.com/shsrobotics9646/2026worlds/commit/6d9d15968ad614c696c8668794dcc7cd5db80de0). Now `-pose.getZ()` gives `+1.05 m`. The error is `1.05 − 1.524 = -0.474 m`, so the request is about `-0.38 m/s`. We're too close and should back up.

**Wait, both versions back up! How can we tell which is right?** Try a reading of `-2.00` instead. The old code still backs up. The new code sees `2.00 − 1.524 = +0.476 m` and requests about `+0.38 m/s` **forward**. The correction now changes direction on opposite sides of the goal.

What we know: the old reading of `-3.65` couldn't pass the distance check. What we don't know: why the robot stopped, or why the last reading and the tape measure differed. A final print isn't proof of a normal finish. The sign change is in the code. We still need to check it against the real robot.

### Is this PID?

Our alignment math uses only the **P** in a [PID controller](https://en.wikipedia.org/wiki/PID_controller). P asks “How far off am I **now**?” I (integral) adds up past errors to help with a persistent miss. D (derivative) asks “How fast is the error changing?” It can help reduce overshoot. [Watch WPILib's PID introduction](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/pid-video.html).

At zero sideways error the P calculation requests zero sideways speed. The real robot might still be moving, or the camera reading might jump from one side of zero to the other. We saw a wiggle, but we haven't isolated its cause.

## 6. Be the scheduler

Work in groups of three. One person is the driver, one reads the camera values, and one plays WPILib. For each step, say **who owns the drivetrain**, **what motion is requested** and **whether `end()` runs**. Assume the robot is in Teleop and the stick is centered.

1. The driver hasn't pressed the bumper.
2. The driver presses it. The camera reports tag **29**.
3. The driver keeps holding it. Now it's tag **30**, 2.00 m out, centered and facing it.
4. The camera reports no target for one cycle. The driver keeps holding.
5. Tag 30 comes back. We're 1.55 m out, 3 cm right of center and 2° off. The bumper is still down.
6. The driver keeps holding for another second. Does alignment start again?

<details>
<summary>Compare answers after everyone has made a prediction</summary>

1. The default joystick command owns the drivetrain and requests no motion.
2. `AlignToTag` takes over. Wrong tag: request zero, stay scheduled. No `end()` for alignment.
3. `AlignToTag` requests about 0.38 m/s forward. No `end()` yet.
4. It requests zero but keeps the drivetrain. It can resume when tag 30 returns.
5. The errors are 2.6 cm, 3 cm and 2°. All pass. `execute()` sends its last correction, then `isFinished()` returns true and `end(false)` requests zero. The default command can take over.
6. No. `whileTrue` waits for a new press. If the driver had released during step 3, WPILib would have called `end(true)` instead.

</details>

### Check our predictions at the robot

- **Disabled, with a mentor:** Mark 5 feet straight out from the tag on the floor. Measure to the robot center used by the camera setup, not the bumper. Look at `limelight-front` in [NetworkTables](https://docs.wpilib.org/en/stable/docs/software/networktables/networktables-intro.html). Check `tv`, `tid` and the third number (Z) in `botpose_targetspace`. Our command doesn't run while disabled, so don't expect its print statements.
- **Before driving:** Compare a closer mark, the 5-foot mark and a farther mark. Does `-Z` increase with distance and read near 1.524 at the middle mark? If not, check the camera setup and measurements before changing gains.
- **Enabled test:** Use a clear practice area with a mentor at the Driver Station ready to disable. Keep sticks centered. Check release first, then test from either side of the distance goal. Disable if motion is unexpected. A missing target report and a frozen camera feed are different: this command checks the tag ID and validity, not the age of the reading.

For debugging, open [the console prints](../src/main/java/frc/robot/commands/AlignToTag.java#L83-L90). They repeat because they're in `execute()`. The two heading labels say “Meters” by mistake. `Math.toDegrees` means those values are **degrees**. [How to view robot output](https://docs.wpilib.org/en/stable/docs/software/vscode-overview/viewing-console-output.html).

## 7. What could we try next?

### Why did we do the math by hand if WPILib can do it?

We wrote the steps ourselves so we could see how a camera reading becomes a request to move. We calculated three errors, multiplied each by a gain, limited the speeds and checked whether we were close enough to stop. That's how we could follow `-1.05` through the code and explain why the robot backed up.

For a competition robot, **look for a tool other people have already built and tested before writing your own.** A [library](https://docs.wpilib.org/en/stable/docs/software/what-is-wpilib.html) is a collection of code we can reuse. If we build our own controller, our team has to test and maintain every part of it. Using WPILib gives us more practice time to solve problems specific to our robot.

We've already done this once. We told WPILib `whileTrue` instead of writing code to watch for a button press, remember whether the command was running and cancel it on release. We can make the same choice with the math:

- **WPILib can handle** calculating the error and turning it into a correction. See [PIDController](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/pidcontroller.html) in Experiment B.
- **Our team still decides** which tag to follow, what 5 feet means, how fast to move and what to do if the tag disappears. WPILib can't tell us whether our camera reading has the right sign.

Here's a test for the library version: at 2 meters out, does it ask for the same **0.38 m/s forward** we calculated by hand? Now we have a reason to trust the answer beyond “the library said so.”

These are **separate experiments**, not changes already on the robot. Test one idea at a time. Start by checking the sign. Don't change the speed and the finish distance at the same time.

### Experiment A: Can we stop sliding without ending the command?

The current side tolerance helps decide when to **finish**. A [deadband](https://en.wikipedia.org/wiki/Deadband) would tell just the sideways part to **request zero** near the center. We'd accept up to 4 inches of sideways error instead of about 2. Is that accurate enough for our task?

In `AlignToTag.java`, replace the `SIDE_TOLERANCE_METERS` value, then replace only the line that calculates `strafeSpeed` inside `execute()`:

```java
private static final double SIDE_TOLERANCE_METERS = Units.inchesToMeters(4.0);
```

```java
double strafeSpeed = 0.0;
if (Math.abs(sideError) >= SIDE_TOLERANCE_METERS) {
    strafeSpeed = MathUtil.clamp(
        STRAFE_KP * sideError, -MAX_METERS_PER_SECOND, MAX_METERS_PER_SECOND);
}
```

The existing finish check uses `<`. This example uses `>=` for movement so there is no gap at exactly 4 inches. Predict the sideways request at 3 inches and at 5 inches. Forward and turn still work in both cases.

<details>
<summary>Experiment B: What can WPILib do for us?</summary>

Try one direction first. WPILib's [PIDController](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/pidcontroller.html) can do the error calculation for us. In `AlignToTag.java`, import `edu.wpi.first.math.controller.PIDController`. Create one controller beside the other command fields:

```java
private final PIDController distance = new PIDController(FORWARD_KP, 0.0, 0.0);
```

Call `distance.reset();` in `initialize()`. Replace the `forwardSpeed` calculation in `execute()` with:

```java
double forwardSpeed = MathUtil.clamp(
    -distance.calculate(metersInFront, GOAL_METERS),
    -MAX_METERS_PER_SECOND, MAX_METERS_PER_SECOND);
```

The two zeros leave I and D off. WPILib subtracts **measurement from goal**. Our forward calculation subtracts **goal from measurement**. The minus here switches that order. It serves a different purpose from the camera's minus sign. Check the 2.00 m example: both controllers should give the same +0.38 m/s.

For a gentler approach, [ProfiledPIDController](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/profiled-pidcontroller.html) moves an intermediate goal toward the final goal with limits on speed and acceleration. Start that profile at the first valid measurement, and restart it after losing the tag. Keep the output cap: the profile limits the **planned motion**, not the actual speed request.

To combine distance, sideways position and heading, study [HolonomicDriveController](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/trajectories/holonomic.html). It can follow a series of planned poses. For a single stationary goal, the key call looks like this:

```java
ChassisSpeeds speeds = controller.calculate(
    currentFieldPose, goalFieldPose, 0.0, goalFieldPose.getRotation());
```

Both poses must use the **same field map**. The zero says the planned motion at the goal is stationary; the controller can still ask for corrections. [`ChassisSpeeds`](https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/math/kinematics/ChassisSpeeds.html) holds forward, sideways and turn speeds. This sketch assumes we've already created the controller and poses. It doesn't plan a route around obstacles.

</details>

<details>
<summary>Experiment C: How could PathPlanner drive to the same spot?</summary>

Today's question is “Where am I compared with this tag?” [PathPlanner](https://pathplanner.dev/) asks “Where am I on the field, and how do I get to another spot on that field?”

Read [`configureAutoBuilder()`](../src/main/java/frc/robot/subsystems/CommandSwerveDrivetrain.java#L205-L232). The team already connected PathPlanner to `getState().Pose`. [Odometry](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/swerve-drive-odometry.html) estimates how the robot moves using wheel measurements and a turning sensor. That estimate can drift. Today's command doesn't update it. A later project could [combine camera and drive measurements](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose-estimators.html).

First, verify the robot's field position at known spots. Then use the [season's AprilTag map](https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/apriltag/AprilTagFieldLayout.html) to look up tag 30. Assuming `tagOnField` is its flat field pose, this sketch puts the goal 5 feet out along the tag's forward direction, facing back at it:

```java
Pose2d goal = tagOnField.transformBy(new Transform2d(
    new Translation2d(Units.feetToMeters(5.0), 0.0),
    Rotation2d.k180deg));
Command driveToTag = AutoBuilder.pathfindToPose(goal, constraints, 0.0);
```

Here `constraints` holds the speed and acceleration limits we choose. The last zero requests a stop at the destination. See [PathPlanner's pathfinding example](https://pathplanner.dev/pplib-pathfinding.html). This would be a different command for the bumper in `RobotContainer`, not a line to run 50 times a second inside `execute()`.

**Final question:** If the tag disappears for a moment, why might this version keep driving while today's command requests zero? What measurement would you check before trusting it?

</details>
