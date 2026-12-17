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
    private static final int TAG_ID = 30;
    private static final double GOAL_METERS = Units.feetToMeters(5);

    private static final double MAX_SPEED_MPS = 1.5;
    private static final double MAX_TURN_RAD_PER_SEC = 1.5;

    private final CommandSwerveDrivetrain drivetrain;
    private final SwerveRequest.RobotCentric drive =
        new SwerveRequest.RobotCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private final PIDController forwardPid = new PIDController(1, 0.01, 0.01);
    private final PIDController strafePid = new PIDController(1, 0.01, 0.01);
    private final PIDController turnPid = new PIDController(1, 0.01, 0.01);

    private final Timer settleTimer = new Timer();

    public PIDControllerAlign(CommandSwerveDrivetrain drivetrain) {
        this.drivetrain = drivetrain;
        addRequirements(drivetrain);

        forwardPid.setTolerance(0.02);
        strafePid.setTolerance(0.02);
        turnPid.setTolerance(Math.toRadians(3));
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

        double forwardSpeed = 0;
        double strafeSpeed;
        double turnSpeed;
        if (forwardPid.atSetpoint()){
            forwardSpeed = 0;
        } else {
            forwardSpeed = MathUtil.clamp(
            -forwardPid.calculate(metersInFront, GOAL_METERS), -MAX_SPEED_MPS, MAX_SPEED_MPS);   
        }

        if (strafePid.atSetpoint()){
            strafeSpeed = 0;
        } else {
            strafeSpeed = MathUtil.clamp(
                -strafePid.calculate(side, 0.0), -MAX_SPEED_MPS, MAX_SPEED_MPS);    
        }

        if (turnPid.atSetpoint()){
            turnSpeed = 0;
        } else {
            turnSpeed = MathUtil.clamp(
            -turnPid.calculate(yaw, 0.0), -MAX_TURN_RAD_PER_SEC, MAX_TURN_RAD_PER_SEC);   
        }

        if (!(forwardPid.atSetpoint() && strafePid.atSetpoint() && turnPid.atSetpoint())) {
            settleTimer.restart();
        }
        
        System.out.println("-------------");
        // System.out.println("tv=" + LimelightHelpers.getTV(LIMELIGHT)
        //     + " id=" + (int) LimelightHelpers.getFiducialID(LIMELIGHT)
        //     + " z=" + String.format("%.2f", metersInFront)
        //     + " x=" + String.format("%.2f", side)
        //     + " fwd=" + String.format("%.2f", forwardSpeed)
        //     + " str=" + String.format("%.2f", strafeSpeed)
        //     + " trn=" + String.format("%.2f", turnSpeed)
        // );
        System.out.println("metersinfront=" + String.format("%.2f", metersInFront));
        System.out.println("-------------");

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
