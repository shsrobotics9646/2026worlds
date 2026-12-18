package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.LimelightHelpers;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class PIDControllerAlign extends Command {
    private static final String LIMELIGHT = "limelight-front";
    private final int TAG_ID;
    private final double GOAL_METERS;

    private static final double MAX_SPEED_MPS = 1.5;
    private static final double MAX_TURN_RAD_PER_SEC = 1.5;

    private final CommandSwerveDrivetrain drivetrain;
    private final SwerveRequest.RobotCentric drive =
        new SwerveRequest.RobotCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private final PIDController forwardPid = new PIDController(1.5, 0, 0);
    private final PIDController strafePid = new PIDController(1.5, 0, 0);
    private final PIDController turnPid = new PIDController(3, 0, 0);

    private final Timer settleTimer = new Timer();

    public PIDControllerAlign(CommandSwerveDrivetrain drivetrain, int TAG_ID, double GOAL_METERS) {
        this.drivetrain = drivetrain;
        this.TAG_ID = TAG_ID;
        this.GOAL_METERS = GOAL_METERS;
        addRequirements(drivetrain);

        forwardPid.setTolerance(0.02);
        strafePid.setTolerance(0.02);
        turnPid.setTolerance(Math.toRadians(1));
        turnPid.enableContinuousInput(-Math.PI, Math.PI);
    }

    @Override
    public void initialize() {
        LimelightHelpers.setPriorityTagID(LIMELIGHT, TAG_ID);
        forwardPid.reset();
        strafePid.reset();
        turnPid.reset();
        settleTimer.restart();
    }

    @Override
    public void execute() {
        if (!LimelightHelpers.getTV(LIMELIGHT)
        || (int) LimelightHelpers.getFiducialID(LIMELIGHT) != TAG_ID) {
            settleTimer.restart();
            stop();
            return;
        }

        Pose3d pose = LimelightHelpers.getBotPose3d_TargetSpace(LIMELIGHT);
        double metersInFront = -pose.getZ();
        double side = pose.getX();
        double yaw = pose.getRotation().getY();

        double rawFwd = -forwardPid.calculate(metersInFront, GOAL_METERS);
        double forwardSpeed = forwardPid.atSetpoint() ? 0 : MathUtil.clamp(rawFwd, -MAX_SPEED_MPS, MAX_SPEED_MPS);

        double rawStrafe = -strafePid.calculate(side, 0.0);
        double strafeSpeed = strafePid.atSetpoint() ? 0 : MathUtil.clamp(rawStrafe, -MAX_SPEED_MPS, MAX_SPEED_MPS);

        double rawTurn = -turnPid.calculate(yaw, 0.0);
        double turnSpeed = turnPid.atSetpoint() ? 0 : MathUtil.clamp(rawTurn, -MAX_TURN_RAD_PER_SEC, MAX_TURN_RAD_PER_SEC);

        if (!(forwardPid.atSetpoint() && strafePid.atSetpoint() && turnPid.atSetpoint())) {
            settleTimer.restart();
        }
        
        // System.out.println("-------------");
        // System.out.println("tv=" + LimelightHelpers.getTV(LIMELIGHT)
        //     + " id=" + (int) LimelightHelpers.getFiducialID(LIMELIGHT)
        //     + " z=" + String.format("%.2f", metersInFront)
        //     + " x=" + String.format("%.2f", side)
        //     + " fwd=" + String.format("%.2f", forwardSpeed)
        //     + " str=" + String.format("%.2f", strafeSpeed)
        //     + " trn=" + String.format("%.2f", turnSpeed)
        // );
        // System.out.println("metersinfront=" + String.format("%.2f", metersInFront));
        // System.out.println("-------------");

        drivetrain.setControl(
            drive.withVelocityX(forwardSpeed)
                .withVelocityY(strafeSpeed)
                .withRotationalRate(turnSpeed)
        );
    }

    @Override
    public void end(boolean interrupted) {
        stop();
    }

    @Override
    public boolean isFinished() {
        return settleTimer.hasElapsed(0.25);
    }

    private void stop() {
        drivetrain.setControl(drive
        .withVelocityX(0)
        .withVelocityY(0)
        .withRotationalRate(0));
    }
}
