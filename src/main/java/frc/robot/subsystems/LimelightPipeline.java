package frc.robot.subsystems;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers; // copied into your project from Limelight's release
import frc.robot.Util.AprilTagPipelineSettings;

/**
 * MegaTag2 version of AprilTagPipeline for LimelightHelpers (2026 WPILib).
 * The camera solves the pose; this class only decides whether to trust it.
 * Not compiled or tested on a robot.
 */
public class LimelightPipeline extends SubsystemBase {

    private static final double kFieldMargin = 0.5; // meters
    private static final double kMaxSpinDegPerSec = 360;

    private final CommandSwerveDrivetrain drive;
    private final AprilTagPipelineSettings settings;
    private final String cameraName; // the Limelight's name, e.g. "limelight-front"
    private final AprilTagFieldLayout field;

    private double lastTimestamp = 0;

    public LimelightPipeline(CommandSwerveDrivetrain drive, AprilTagPipelineSettings settings,
            String cameraName) {
        this.drive = drive;
        this.settings = settings;
        this.cameraName = cameraName;
        this.field = AprilTagFieldLayout.loadField(settings.field_layout);
    }

    @Override
    public void periodic() {
        
        double yaw = drive.getPose2d().getRotation().getDegrees();
        LimelightHelpers.SetRobotOrientation(cameraName, yaw, 0, 0, 0, 0, 0);

        var estimate = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(cameraName);
        if (estimate == null || estimate.tagCount == 0) return;

        
        if (estimate.timestampSeconds == lastTimestamp) return;
        lastTimestamp = estimate.timestampSeconds;

        // getState() is the CTRE swerve API; change this if your drivetrain differs.
        double spin = Math.toDegrees(drive.getState().Speeds.omegaRadiansPerSecond);
        if (Math.abs(spin) > kMaxSpinDegPerSec) return;
        if (estimate.avgTagDist > settings.max_dist) return;
        if (!isOnField(estimate.pose)) return;

        var base = estimate.tagCount > 1 ? settings.multi_tag_std : settings.single_tag_std;
        double scale = 1 + (estimate.avgTagDist * estimate.avgTagDist / 30);

        drive.addVisionMeasurement(
                estimate.pose,
                estimate.timestampSeconds,
                // Huge theta value: MegaTag2's heading is only our own heading echoed back.
                VecBuilder.fill(base.get(0, 0) * scale, base.get(1, 0) * scale, 20));
    }

    private boolean isOnField(Pose2d pose) {
        return pose.getX() >= -kFieldMargin
                && pose.getX() <= field.getFieldLength() + kFieldMargin
                && pose.getY() >= -kFieldMargin
                && pose.getY() <= field.getFieldWidth() + kFieldMargin;
    }
}
