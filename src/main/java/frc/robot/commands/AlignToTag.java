package frc.robot.commands;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.VisionSubsystem;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.util.Units;
import frc.robot.LimelightHelpers;
import frc.robot.subsystems.CommandSwerveDrivetrain;


public class AlignToTag extends Command{

    VisionSubsystem visionSubsystem;
    private static final String LIMELIGHT = "limelight-front";
    private static final int TAG_ID = 30;

    private static final double GOAL_METERS = Units.feetToMeters(2.5);

    private static final double FORWARD_KP = 0.8;
    private static final double STRAFE_KP = 0.8;
    private static final double TURN_KP = 1.2;

    private static final double MAX_METERS_PER_SECOND = 0.5;
    private static final double MAX_RADIANS_PER_SECOND = 0.8;
    
    private static final double DISTANCE_TOLERANCE_METERS = 0.08;
    private static final double SIDE_TOLERANCE_METERS = 0.05;
    private static final double HEADING_TOLERANCE_RADIANS = Math.toRadians(3.0);

    private final CommandSwerveDrivetrain drivetrain;
    private final SwerveRequest.RobotCentric drive =
        new SwerveRequest.RobotCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private boolean aligned = false;

    public AlignToTag(CommandSwerveDrivetrain drivetrain) {
        addRequirements(drivetrain);
        this.drivetrain = drivetrain;
    }

    private void stop() {
        drivetrain.setControl(drive
        .withVelocityX(0)
        .withVelocityY(0)
        .withRotationalRate(0));
    }

    // Called when the command is initially scheduled. Set the rollers to the
    // appropriate values for intaking
    @Override
    public void initialize() {
        LimelightHelpers.setPriorityTagID(LIMELIGHT, TAG_ID);
        aligned = false;
    }

    // Called every time the scheduler runs while the command is scheduled. This
    // command doesn't require updating any values while running
    @Override
    public void execute() {
        // if you hold down button and cam off or dont see tag, STOP
        if (!LimelightHelpers.getTV(LIMELIGHT)
            || (int) LimelightHelpers.getFiducialID(LIMELIGHT) != TAG_ID) {
            aligned = false;
            stop();
            return;
        }

        Pose3d pose = LimelightHelpers.getBotPose3d_TargetSpace(LIMELIGHT);

        double metersInFront = -pose.getZ();
        double side = pose.getX();
        double heading = Math.PI - pose.getRotation().getY();

        double forwardError = metersInFront - GOAL_METERS;
        double sideError = side;
        double headingError = MathUtil.angleModulus(heading - Math.PI);

        // System.out.println("--------------");
        // System.out.println("Meters in front: " + metersInFront);
        // System.out.println("Meters off to side: " + side);
        // System.out.println("Meters in heading: " + Math.toDegrees(heading));
        // System.out.println("Meters in forwardError: " + forwardError);
        // System.out.println("Meters in sideError: " + sideError);
        // System.out.println("Meters in headingError: " + Math.toDegrees(headingError));
        // System.out.println("--------------");

        aligned = Math.abs(forwardError) < DISTANCE_TOLERANCE_METERS
        && Math.abs(sideError) < SIDE_TOLERANCE_METERS
        && Math.abs(headingError) < HEADING_TOLERANCE_RADIANS;

        // stop();

        double forwardSpeed = MathUtil.clamp(FORWARD_KP * forwardError, -MAX_METERS_PER_SECOND, MAX_METERS_PER_SECOND);
        double strafeSpeed = MathUtil.clamp(STRAFE_KP * sideError, -MAX_METERS_PER_SECOND, MAX_METERS_PER_SECOND);
        double turnSpeed = MathUtil.clamp(-TURN_KP * headingError, -MAX_RADIANS_PER_SECOND, MAX_RADIANS_PER_SECOND);

        // System.out.println("Forward speed: " + forwardSpeed);

        drivetrain.setControl(
            drive.withVelocityX(forwardSpeed)
                .withVelocityY(strafeSpeed)
                .withRotationalRate(turnSpeed)
        );
    }

    // Called once the command ends or is interrupted.
    @Override
    public void end(boolean interrupted) {
        stop();
    }

    // Returns true when the command should end.
    @Override
    public boolean isFinished() {

        return aligned;
    }
}
