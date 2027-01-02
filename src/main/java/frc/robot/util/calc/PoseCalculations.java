/**
 * Utility class containing static helper methods for performing geometric calculations and
 * field-relative transformations for robot positioning.
 *
 * <p>Includes translation flipping, pose mirroring, zone detection, proximity checks, and
 * field-element alignment helpers.
 */
package frc.robot.util.calc;

import frc.robot.Robot;
import frc.robot.util.Constants.AutoConstants;
import frc.robot.util.Constants.FieldConstants;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

import java.util.Collections;
import java.util.Comparator;
import java.util.List;

import static org.wpilib.math.util.MathUtil.isNear;

public class PoseCalculations {

	/**
	 * Flips a 2D translation across the field length (X-axis reflection).
	 *
	 * @param pos original translation
	 * @return flipped translation across field length
	 */
	public static Translation2d flipTranslationX(Translation2d pos) {
		return new Translation2d(FieldConstants.FIELD_LENGTH - pos.getX(), pos.getY());
	}

	/**
	 * Flips a 2D translation across the field width (Y-axis reflection).
	 *
	 * @param pos original translation
	 * @return flipped translation across field width
	 */
	public static Translation2d flipTranslationY(Translation2d pos) {
		return new Translation2d(pos.getX(), FieldConstants.FIELD_WIDTH - pos.getY());
	}

	/**
	 * Mirrors a translation across both field length and width.
	 *
	 * @param pos original translation
	 * @return mirrored translation
	 */
	public static Translation2d mirrorTranslation2d(Translation2d pos) {
		return new Translation2d(
				FieldConstants.FIELD_LENGTH - pos.getX(), FieldConstants.FIELD_WIDTH - pos.getY());
	}

	/**
	 * Flips a 2D translation across the field length and converts to 3D.
	 *
	 * @param pos original 2D translation
	 * @return flipped 3D translation (Z = 0)
	 */
	public static Translation3d flipTranslation3dX(Translation2d pos) {
		return new Translation3d(FieldConstants.FIELD_LENGTH - pos.getX(), pos.getY(), 0);
	}

	/**
	 * Flips a 3D translation across the field width.
	 *
	 * @param pos original 3D translation
	 * @return flipped 3D translation
	 */
	public static Translation3d flipTranslation3dY(Translation3d pos) {
		return new Translation3d(pos.getX(), FieldConstants.FIELD_WIDTH - pos.getY(), pos.getZ());
	}

	/**
	 * Mirrors a 3D translation across both field axes.
	 *
	 * @param pos original 3D translation
	 * @return mirrored 3D translation
	 */
	public static Translation3d mirrorTranslation3d(Translation3d pos) {
		return new Translation3d(
				FieldConstants.FIELD_LENGTH - pos.getX(),
				FieldConstants.FIELD_WIDTH - pos.getY(),
				pos.getZ());
	}

	/**
	 * Flips a rotation across the field (180 degrees - rotation).
	 *
	 * @param rotation original rotation
	 * @return flipped rotation
	 */
	public static Rotation2d flipFieldRotation(Rotation2d rotation) {
		return new Rotation2d(Math.PI).minus(rotation);
	}

	/**
	 * Mirrors a rotation across the field (180° + rotation).
	 *
	 * @param rotation original rotation
	 * @return mirrored rotation
	 */
	public static Rotation2d mirrorFieldRotation(Rotation2d rotation) {
		return new Rotation2d(Math.PI).plus(rotation);
	}

	/**
	 * Flips a Pose2d across the field length.
	 *
	 * @param pos original pose
	 * @return flipped pose
	 */
	public static Pose2d flipPoseX(Pose2d pos) {
		return new Pose2d(
				flipTranslationX(pos.getTranslation()), flipFieldRotation(pos.getRotation()));
	}

	/**
	 * Flips a Pose2d across the field width.
	 *
	 * @param pos original pose
	 * @return flipped pose
	 */
	public static Pose2d flipPoseY(Pose2d pos) {
		return new Pose2d(flipTranslationY(pos.getTranslation()), pos.getRotation().unaryMinus());
	}

	/**
	 * Mirrors a Pose2d across both field axes.
	 *
	 * @param pos original pose
	 * @return mirrored pose
	 */
	public static Pose2d mirrorPose(Pose2d pos) {
		return new Pose2d(
				mirrorTranslation2d(pos.getTranslation()), mirrorFieldRotation(pos.getRotation()));
	}

	/**
	 * Flips a 3D pose across the field length.
	 *
	 * @param pos original 3D pose
	 * @return flipped 3D pose
	 */
	public static Pose3d flipPose3dX(Pose3d pos) {
		Translation2d trans = ((pos.getTranslation()).toTranslation2d());
		Rotation2d rotaZ = flipFieldRotation(pos.getRotation().toRotation2d());
		Rotation3d rota =
				new Rotation3d(
						pos.getRotation().getX(), pos.getRotation().getY(), rotaZ.getRadians());
		return new Pose3d(flipTranslationX(trans).getX(), pos.getY(), pos.getZ(), rota);
	}

	/**
	 * Flips a 3D pose across the field width.
	 *
	 * @param pos original 3D pose
	 * @return flipped 3D pose
	 */
	public static Pose3d flipPose3dY(Pose3d pos) {
		Translation2d trans = ((pos.getTranslation()).toTranslation2d());
		Rotation2d rotaZ = pos.getRotation().toRotation2d().unaryMinus();
		Rotation3d rota =
				new Rotation3d(
						pos.getRotation().getX(), pos.getRotation().getY(), rotaZ.getRadians());
		return new Pose3d(pos.getX(), flipTranslationY(trans).getY(), pos.getZ(), rota);
	}

	/**
	 * Mirrors a 3D pose across both field axes.
	 *
	 * @param pos original 3D pose
	 * @return mirrored 3D pose
	 */
	public static Pose3d mirrorPose3d(Pose3d pos) {
		Rotation2d rotaZ = mirrorFieldRotation(pos.getRotation().toRotation2d());
		Rotation3d rota =
				new Rotation3d(
						pos.getRotation().getX(), pos.getRotation().getY(), rotaZ.getRadians());
		return new Pose3d(mirrorTranslation3d(pos.getTranslation()), rota);
	}

	/*
	 * Lists representing field zones
	 */
	public enum ZONE {
		/** Robot is in alliance zone */
		ALLIANCE_ZONE,
		/** Robot is in neutral zone */
		NEUTRAL_ZONE,
		/** Robot is in opponent zone */
		OPP_ZONE
	}

	/**
	 * Determines which field zone the pose is in.
	 *
	 * @param pos robot pose
	 * @return current zone
	 */
	public static ZONE getZone(Pose2d pos) {
		ZONE currentZone = ZONE.ALLIANCE_ZONE;
		if (pos.getX() > FieldConstants.ALLIANCE_LINE_RED) {
			currentZone = Robot.isRedAlliance() ? ZONE.ALLIANCE_ZONE : ZONE.OPP_ZONE;
		} else if (pos.getX() < FieldConstants.ALLIANCE_LINE_RED
				&& pos.getX() > FieldConstants.ALLIANCE_LINE_BLUE) {
			currentZone = ZONE.NEUTRAL_ZONE;
		} else if (pos.getX() < FieldConstants.ALLIANCE_LINE_BLUE) {
			currentZone = Robot.isBlueAlliance() ? ZONE.ALLIANCE_ZONE : ZONE.OPP_ZONE;
		}
		return currentZone;
	}

	/**
	 * Returns whether or not we are in an area that we can shoot at the hub which is an area
	 * slightly bigger than the alliance zone since the robot needs to be partially in the alliance
	 * zone to score
	 *
	 * @param pos of the robot
	 * @return if we are in a shooting zone
	 */
	public static boolean inShootingZone(Pose2d pos) {
		return (Robot.isRedAlliance()
						&& pos.getX()
								> FieldConstants.ALLIANCE_LINE_RED
										- FieldConstants.ALLIANCE_SHOT_TOLERANCE)
				|| (!Robot.isRedAlliance()
						&& pos.getX()
								< FieldConstants.ALLIANCE_LINE_BLUE
										+ FieldConstants.ALLIANCE_SHOT_TOLERANCE);
	}

	/**
	 * Returns a new pose translated forward along its rotation.
	 *
	 * @param pos original pose
	 * @param distance forward distance in meters
	 * @return new pose with applied offset
	 */
	public static Pose2d getPoseWithDistance(Pose2d pos, double distance) {
		return new Pose2d(
				pos.getX() + distance * pos.getRotation().getCos(),
				pos.getY() + distance * pos.getRotation().getSin(),
				pos.getRotation());
	}

	/**
	 * Determines whether two poses are within configured position and rotation tolerances.
	 *
	 * @param pos1 first pose
	 * @param pos2 second pose
	 * @return true if poses are near each other
	 */
	public static boolean isPoseNear(Pose2d pos1, Pose2d pos2) {
		double angleDiff = pos1.getRotation().minus(pos2.getRotation()).getRadians();
		double distance = pos1.relativeTo(pos2).getTranslation().getNorm();
		return isNear(0, distance, AutoConstants.HDC_POSITION_TOLERANCE_METERS)
				&& isNear(0, angleDiff, AutoConstants.HDC_ROTATION_TOLERANCE_RADIANS);
	}

	/**
	 * Checks whether pos1 lies on the rotational axis of pos2.
	 *
	 * @param pos1 first pose
	 * @param pos2 reference pose
	 * @return true if pos1 is aligned on pos2 axis
	 */
	public static boolean isPoseOnAxis(Pose2d pos1, Pose2d pos2) {
		double distance = pos1.getTranslation().getDistance(pos2.getTranslation());
		Pose2d addedAxisPose =
				getPoseWithDistance(
						new Pose2d(
								pos1.getX(),
								pos1.getY(),
								pos2.getRotation().minus(Rotation2d.fromRadians(Math.PI))),
						distance);
		addedAxisPose = new Pose2d(addedAxisPose.getX(), addedAxisPose.getY(), pos2.getRotation());
		return isPoseNear(addedAxisPose, pos2);
	}

	/**
	 * Returns the nearest pose from a list based on translation distance and rotation difference.
	 *
	 * @param pos reference pose
	 * @param poses list of candidate poses
	 * @return closest pose
	 */
	public static Pose2d nearest(Pose2d pos, List<Pose2d> poses) {
		return Collections.min(
				poses,
				Comparator.comparing((Pose2d other) ->
								pos.getTranslation().getDistance(other.getTranslation()))
						.thenComparing((Pose2d other) ->
								Math.abs(
										pos.getRotation()
												.minus(other.getRotation())
												.getRadians())));
	}

	/**
	 * Returns the nearest rotation from a list.
	 *
	 * @param pos reference rotation
	 * @param poses list of candidate rotations
	 * @return closest rotation
	 */
	public static Rotation2d nearestRotation(Rotation2d pos, List<Rotation2d> poses) {
		return Collections.min(
				poses,
				Comparator.comparing(
						(Rotation2d other) -> Math.abs(pos.minus(other).getRadians())));
	}

	/**
	 * Returns the nearest 3D pose from a list.
	 *
	 * @param pos reference pose
	 * @param poses list of candidate 3D poses
	 * @return closest 3D pose
	 */
	public static Pose3d nearestPose3d(Pose3d pos, List<Pose3d> poses) {
		return Collections.min(
				poses,
				Comparator.comparing((Pose3d other) ->
								pos.getTranslation().getDistance(other.getTranslation()))
						.thenComparing((Pose3d other) ->
								Math.abs(
										pos.getRotation()
												.toRotation2d()
												.minus(other.getRotation().toRotation2d())
												.getRadians())));
	}

	public static boolean fieldHalf(Pose2d pos) {
		return pos.getY() < (FieldConstants.FIELD_WIDTH / 2);
	}
}
