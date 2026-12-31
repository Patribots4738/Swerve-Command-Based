package frc.robot.util.hardware.limelight;

import frc.robot.util.hardware.limelight.LimelightHelpers.PoseEstimate;
import frc.robot.util.hardware.limelight.LimelightHelpers.RawFiducial;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

public class Limelight {

	private final String name;
	private final boolean isLimelight4;
	private boolean useMT2 = false;

	private PoseEstimate latestPoseEstimate;

	public Limelight(String name, boolean isLimelight4) {
		this.name = name;
		this.isLimelight4 = isLimelight4;
	}

	public void setThrottle(int throttle) {
		LimelightHelpers.setThrottle(name, throttle);
	}

	public void setPipelineIndex(int newIndex) {
		LimelightHelpers.setPipelineIndex(name, newIndex);
	}

	public void setValidTags(int[] validTagIds) {
		LimelightHelpers.setFiducialIDFiltersOverride(name, validTagIds);
	}

	public void setPriorityTag(int tagId) {
		LimelightHelpers.setPriorityTagID(name, tagId);
	}

	public void setCropWindow(double xMin, double xMax, double yMin, double yMax) {
		LimelightHelpers.setCropWindow(name, xMin, xMax, yMin, yMax);
	}

	public void setRobotRelativeCameraOffset(Pose3d offset) {
		LimelightHelpers.setCameraPoseRobotSpace(
				name,
				offset.getX(),
				offset.getY(),
				offset.getZ(),
				offset.getRotation().getX(),
				offset.getRotation().getY(),
				offset.getRotation().getZ());
	}

	public void setRobotOrientation(Rotation3d angularVelocity, Rotation3d angle) {
		LimelightHelpers.setRobotOrientation(
				name,
				angle.getZ(),
				angularVelocity.getZ(),
				angle.getY(),
				angularVelocity.getY(),
				angle.getX(),
				angularVelocity.getX());
	}

	public void setRobotOrientation(double yaw) {
		LimelightHelpers.setRobotOrientation(name, yaw, 0, 0, 0, 0, 0);
	}

	public void setIMUMode(int mode) {
		LimelightHelpers.setIMUMode(this.name, mode);
	}

	public PoseEstimate refreshPoseEstimate() {
		latestPoseEstimate =
				useMT2
						? LimelightHelpers.getBotPoseEstimateWpiBlueMegaTag2(name)
						: LimelightHelpers.getBotPoseEstimateWpiBlue(name);
		return latestPoseEstimate;
	}

	public boolean hasValidPoseEstimate() {
		return LimelightHelpers.validPoseEstimate(latestPoseEstimate);
	}

	public Pose2d getRobotPose() {
		return latestPoseEstimate != null ? latestPoseEstimate.pose : Pose2d.ZERO;
	}

	public double getTimestamp() {
		return latestPoseEstimate != null ? latestPoseEstimate.timestampSeconds : 0;
	}

	public double getAverageTA() {
		return latestPoseEstimate != null ? latestPoseEstimate.avgTagArea : 0;
	}

	public double getAverageTD() {
		return latestPoseEstimate != null ? latestPoseEstimate.avgTagDist : 0;
	}

	public int getTagCount() {
		return latestPoseEstimate != null ? latestPoseEstimate.tagCount : 0;
	}

	public RawFiducial[] getRawFiducials() {
		return latestPoseEstimate != null ? latestPoseEstimate.rawFiducials : new RawFiducial[0];
	}

	public double getTX() {
		return LimelightHelpers.getTX(name);
	}

	public double getTY() {
		return LimelightHelpers.getTY(name);
	}

	public boolean getUseMT2() {
		return useMT2;
	}

	public boolean getIsLL4() {
		return isLimelight4;
	}

	public void setUseMT2(boolean megaTag2) {
		useMT2 = megaTag2;
	}

	public String getName() {
		return name;
	}
}
