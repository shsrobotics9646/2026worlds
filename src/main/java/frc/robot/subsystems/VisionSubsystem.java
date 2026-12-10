package frc.robot.subsystems;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;

public class VisionSubsystem extends SubsystemBase {
    private final CommandSwerveDrivetrain drivetrain;
    private final Timer timer = new Timer();
    private double lastTimeTargetSeen = 0.0;
    private final String limelightName;
    private String sdKey;

    public VisionSubsystem(CommandSwerveDrivetrain drivetrain, String limelightName) {
        this.drivetrain = drivetrain;
        this.limelightName = limelightName;
        timer.start();
        this.sdKey = "VisionDebug/LastSeen";
        SmartDashboard.putNumber(this.sdKey, -1);
    }

    @Override
    public void periodic() {
        // LimelightHelpers.PoseEstimate est = LimelightHelpers.getBotPoseEstimate_wpiBlue(limelightName);
        // if (est != null && est.tagCount > 0) {
        //     System.out.println("X,Y,Heading=" + est.pose.getX() + "," + est.pose.getY() + "," + est.pose.getRotation().getDegrees());
        // }
        // if (LimelightHelpers.getTV(limelightName)) {
        //     lastTimeTargetSeen = timer.get();
        // }
        // SmartDashboard.putNumber(this.sdKey, lastTimeTargetSeen);
    }
}
