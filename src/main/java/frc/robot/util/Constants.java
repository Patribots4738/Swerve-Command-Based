// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.util;

import com.ctre.phoenix6.CANBus;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import frc.robot.util.calc.PatrinomicDriveController;
import frc.robot.util.custom.GainConstants;
import frc.robot.util.hardware.phoenix.Kraken;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.UnitConversions;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
	private Constants() {
		/* This utility class should not be instantiated */
	}

	public static final class LoggingConstants {
		private static RobotType robotType = RobotType.DEVBOT;

		public static RobotType getRobot() {
			if (!FieldConstants.IS_SIMULATION && robotType == RobotType.SIMBOT) {
				System.out.println("Incorrect robot type selected, changing to real robot");
				robotType = RobotType.COMPBOT;
			}
			return robotType;
		}

		public static Mode getMode() {
			return switch (getRobot()) {
				case DEVBOT -> FieldConstants.IS_SIMULATION ? Mode.SIM : Mode.REAL;
				case COMPBOT -> FieldConstants.IS_SIMULATION ? Mode.REPLAY : Mode.REAL;
				case SIMBOT -> Mode.SIM;
			};
		}

		public enum Mode {
			/** Running on a real robot. */
			REAL,
			/** Running a physics simulator. */
			SIM,
			/** Replaying from a logValues file. */
			REPLAY
		}

		public enum RobotType {
			DEVBOT,
			COMPBOT,
			SIMBOT
		}
	}

	public static final class DriveConstants {
		private DriveConstants() {
			/* This utility class should not be instantiated */
		}

		// Driving Parameters - Note that these are not the maximum capable speeds of
		// the robot, rather the allowed maximum speeds

		// Was set in Robot.java, moved here
		public static double MAX_SPEED_METERS_PER_SECOND =
				AutoConstants.MAX_SPEED_METERS_PER_SECOND;

		public static final double MAX_ANGULAR_SPEED_RADS_PER_SECOND =
				UnitConversions.degreesToRadians(1137.21); // radians per second

		public static final double ODOMETRY_FREQUENCY = 250.0;

		// Chassis configuration
		// Distance between centers of right and left wheels on robot
		public static final double TRACK_WIDTH = UnitConversions.inchesToMeters(23.0);
		// Distance between front and back wheels on robot
		// Easiest measured from the center of the bore of the vortex
		public static final double WHEEL_BASE = UnitConversions.inchesToMeters(23.0);

		public static final double ROBOT_LENGTH_METERS = UnitConversions.inchesToMeters(28.5);
		public static final double BUMPER_LENGTH_METERS = UnitConversions.inchesToMeters(2.75);

		// Front positive, left positive
		public static final Translation2d FRONT_LEFT_WHEEL_POSITION =
				new Translation2d(WHEEL_BASE / 2, TRACK_WIDTH / 2);
		public static final Translation2d FRONT_RIGHT_WHEEL_POSITION =
				new Translation2d(WHEEL_BASE / 2, -TRACK_WIDTH / 2);
		public static final Translation2d REAR_LEFT_WHEEL_POSITION =
				new Translation2d(-WHEEL_BASE / 2, TRACK_WIDTH / 2);
		public static final Translation2d REAR_RIGHT_WHEEL_POSITION =
				new Translation2d(-WHEEL_BASE / 2, -TRACK_WIDTH / 2);

		public static final Translation2d[] WHEEL_POSITION_ARRAY = {
			FRONT_LEFT_WHEEL_POSITION,
			FRONT_RIGHT_WHEEL_POSITION,
			REAR_LEFT_WHEEL_POSITION,
			REAR_RIGHT_WHEEL_POSITION
		};

		public static final SwerveModuleVelocity[] X_WHEEL_STATES = {
			new SwerveModuleVelocity(0, Rotation2d.fromDegrees(45)),
			new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-45)),
			new SwerveModuleVelocity(0, Rotation2d.fromDegrees(135)),
			new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-135))
		};

		public static final SwerveModuleVelocity[] O_WHEEL_STATES = {
			new SwerveModuleVelocity(0, Rotation2d.fromDegrees(135)),
			new SwerveModuleVelocity(0, Rotation2d.fromDegrees(45)),
			new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-135)),
			new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-45))
		};

		public static final ChassisVelocities ZEROED_SPEEDS = new ChassisVelocities();
		public static final ChassisVelocities MAX_SPEEDS =
				new ChassisVelocities(
						DriveConstants.MAX_SPEED_METERS_PER_SECOND,
						DriveConstants.MAX_SPEED_METERS_PER_SECOND,
						DriveConstants.MAX_ANGULAR_SPEED_RADS_PER_SECOND);

		public static final SwerveDriveKinematics DRIVE_KINEMATICS =
				new SwerveDriveKinematics(WHEEL_POSITION_ARRAY);

		// Angular offsets of the modules relative to the chassis in radians
		// add 90 degrees to change the X and Y axis
		public static final double FRONT_LEFT_CHASSIS_ANGULAR_OFFSET =
				Math.toRadians((double) 180 + 90);
		public static final double FRONT_RIGHT_CHASSIS_ANGULAR_OFFSET =
				Math.toRadians((double) -90 + 90);
		public static final double BACK_LEFT_CHASSIS_ANGULAR_OFFSET =
				Math.toRadians((double) 90 + 90);
		public static final double BACK_RIGHT_CHASSIS_ANGULAR_OFFSET =
				Math.toRadians((double) 0 + 90);

		public static final int GYRO_CAN_ID = 29;
		public static final boolean GYRO_REVERSED = true;

		public static final int FRONT_LEFT_INDEX = 0;
		public static final int FRONT_RIGHT_INDEX = 1;
		public static final int REAR_LEFT_INDEX = 2;
		public static final int REAR_RIGHT_INDEX = 3;
	}

	public static final class AutoConstants {
		private AutoConstants() {
			/* This utility class should not be instantiated */
		}

		// The below values need to be tuned for each new robot.
		// They are currently set to the values suggested by Choreo
		public static final double MAX_SPEED_METERS_PER_SECOND = 5;
		public static final double MAX_ACCELERATION_METERS_PER_SECOND_SQUARED = 5;
		// Below is gotten from choreo
		public static final double MAX_ANGULAR_SPEED_RADIANS_PER_SECOND =
				UnitConversions.degreesToRadians(1137.21);
		public static final double MAX_ANGULAR_SPEED_RADIANS_PER_SECOND_SQUARED =
				UnitConversions.degreesToRadians(792.90);

		public static final double AUTO_POSITION_TOLERANCE_METERS =
				UnitConversions.inchesToMeters(1);
		public static final double AUTO_ROTATION_TOLERANCE_RADIANS =
				UnitConversions.degreesToRadians(2);
		public static final double PASS_ROTATION_TOLERANCE_RADIANS =
				UnitConversions.degreesToRadians(10);

		public static final double AUTO_ALIGNMENT_DEADBAND = UnitConversions.inchesToMeters(3);

		/*
		 * XY:
		 *  P: 5.2
		 *  I: 0.125
		 *  D: 0.0125
		 *
		 * Theta:
		 *   P: 1.3325
		 *   I: 1 (izone on 20 degrees)
		 *   D: 0.0375
		 */

		public static final double XY_CORRECTION_P = 4;
		public static final double XY_CORRECTION_I = 0.0125;
		public static final double XY_CORRECTION_D = 0.0125;

		public static final GainConstants XY_GAINS =
				new GainConstants(
						AutoConstants.XY_CORRECTION_P,
						AutoConstants.XY_CORRECTION_I,
						AutoConstants.XY_CORRECTION_D);

		public static final PIDController X_PID =
				new PIDController(AutoConstants.XY_GAINS.getP(), 0, AutoConstants.XY_GAINS.getD());
		public static final PIDController Y_PID =
				new PIDController(AutoConstants.XY_GAINS.getP(), 0, AutoConstants.XY_GAINS.getD());

		public static final double ROTATION_CORRECTION_P = 3.725;
		public static final double ROTATION_CORRECTION_I = 0;
		public static final double ROTATION_CORRECTION_D = 0;

		public static final GainConstants THETA_GAINS =
				new GainConstants(
						AutoConstants.ROTATION_CORRECTION_P,
						AutoConstants.ROTATION_CORRECTION_I,
						AutoConstants.ROTATION_CORRECTION_D);

		public static final ProfiledPIDController THETA_PID =
				new ProfiledPIDController(
						AutoConstants.THETA_GAINS.getP(),
						AutoConstants.THETA_GAINS.getI(),
						AutoConstants.THETA_GAINS.getD(),
						new TrapezoidProfile.Constraints(
								AutoConstants.MAX_ANGULAR_SPEED_RADIANS_PER_SECOND,
								AutoConstants.MAX_ANGULAR_SPEED_RADIANS_PER_SECOND_SQUARED));

		static {
			THETA_PID.setIZone(UnitConversions.degreesToRadians(45));
		}

		// Constraint for the motion-profiled robot angle controller
		public static final TrapezoidProfile.Constraints THETA_CONTROLLER_CONSTRAINTS =
				new TrapezoidProfile.Constraints(
						MAX_ANGULAR_SPEED_RADIANS_PER_SECOND,
						MAX_ANGULAR_SPEED_RADIANS_PER_SECOND_SQUARED);

		public static PatrinomicDriveController HDC =
				new PatrinomicDriveController(X_PID, Y_PID, THETA_PID);

		public static PPHolonomicDriveController PPHDC =
				new PPHolonomicDriveController(
						new PIDConstants(
								AutoConstants.XY_GAINS.getP(),
								AutoConstants.XY_GAINS.getI(),
								AutoConstants.XY_GAINS.getD()),
						new PIDConstants(
								AutoConstants.THETA_GAINS.getP(),
								AutoConstants.THETA_GAINS.getI(),
								AutoConstants.THETA_GAINS.getD(),
								UnitConversions.degreesToRadians(45)));

		public static final String[] AUTO_NAMES = {};

		public static final double HDC_POSITION_TOLERANCE_METERS =
				UnitConversions.inchesToMeters(2);
		public static final double HDC_ROTATION_TOLERANCE_RADIANS =
				UnitConversions.degreesToRadians(2);
	}

	public static final class MK5nSwerveModuleConstants {
		// Driving motors CAN IDs
		public static final int FRONT_LEFT_DRIVING_CAN_ID = 3;
		public static final int REAR_LEFT_DRIVING_CAN_ID = 5;
		public static final int FRONT_RIGHT_DRIVING_CAN_ID = 1;
		public static final int REAR_RIGHT_DRIVING_CAN_ID = 7;

		// Turning motors CAN IDs
		public static final int FRONT_LEFT_TURNING_CAN_ID = 4;
		public static final int REAR_LEFT_TURNING_CAN_ID = 6;
		public static final int FRONT_RIGHT_TURNING_CAN_ID = 2;
		public static final int REAR_RIGHT_TURNING_CAN_ID = 8;

		// CANcoders CAN IDs
		public static final int FRONT_LEFT_CANCODER_CAN_ID = 0;
		public static final int REAR_LEFT_CANCODER_CAN_ID = 0;
		public static final int FRONT_RIGHT_CANCODER_CAN_ID = 0;
		public static final int REAR_RIGHT_CANCODER_CAN_ID = 0;

		public enum SwerveGearing {
			R1(7.03),
			R2(6.03),
			R3(5.27);

			private final double gearRatio;

			SwerveGearing(double gearRatio) {
				this.gearRatio = gearRatio;
			}
		}

		public static final SwerveGearing CURRENT_GEARING = SwerveGearing.R2;

		public static final double FRONT_LEFT_TURN_ENCODER_OFFSET = 0;
		public static final double FRONT_RIGHT_TURN_ENCODER_OFFSET = 0;
		public static final double REAR_LEFT_TURN_ENCODER_OFFSET = 0;
		public static final double REAR_RIGHT_TURN_ENCODER_OFFSET = 0;

		public static final double TURNING_MOTOR_REDUCTION = 26.09;

		public static final boolean INVERT_TURNING_MOTOR = false;

		public static final double DRIVING_MOTOR_FREE_SPEED_RPS =
				KrakenMotorConstants.KRAKENX60_FREE_SPEED_RPM_FOC / 60;

		// **********************************************************************MK5n
		// SWERVE**********************
		public static final double WHEEL_DIAMETER_METERS =
				UnitConversions.inchesToMeters(
						(double) 0 * 2); // TODO: run wheel radius characterization
		// **********************************************************************MK5n
		// SWERVE**********************
		public static final double WHEEL_CIRCUMFERENCE_METERS = WHEEL_DIAMETER_METERS * Math.PI;

		public static final double DRIVE_GEAR_RATIO = CURRENT_GEARING.gearRatio;

		public static final double DRIVING_ENCODER_POSITION_FACTOR =
				(WHEEL_CIRCUMFERENCE_METERS) / CURRENT_GEARING.gearRatio; // meters
		public static final double DRIVING_ENCODER_VELOCITY_FACTOR =
				(WHEEL_CIRCUMFERENCE_METERS / CURRENT_GEARING.gearRatio); // meters per second

		public static final double TURNING_ENCODER_POSITION_FACTOR = (2 * Math.PI); // radians
		public static final double TURNING_ENCODER_VELOCITY_FACTOR =
				(2 * Math.PI); // radians per second

		public static final double DRIVING_MOTOR_STATOR_LIMIT_AMPS = 80.0;
		public static final double DRIVING_MOTOR_SUPPLY_LIMIT_AMPS = 80.0;
		public static final double TURNING_MOTOR_STATOR_LIMIT_AMPS = 40.0;
		public static final double TURNING_MOTOR_SUPPLY_LIMIT_AMPS = 40.0;
		public static final double DRIVING_MOTOR_TORQUE_LIMIT_AMPS = 80.0;
		public static final double TURNING_MOTOR_TORQUE_LIMIT_AMPS = 40.0;

		public static final double DRIVING_P = 0.0;
		public static final double DRIVING_I = 0.0;
		public static final double DRIVING_D = 0.0;
		public static final double DRIVING_S = 0.0;
		public static final double DRIVING_V = 0.0;

		public static final GainConstants DRIVING_GAINS =
				new GainConstants(DRIVING_P, DRIVING_I, DRIVING_D, DRIVING_S, DRIVING_V, 0.0);

		public static final double TURNING_P = 0.0;
		public static final double TURNING_I = 0.0;
		public static final double TURNING_D = 0.0;
		public static final double TURNING_S = 0.0;

		public static final GainConstants TURNING_GAINS =
				new GainConstants(TURNING_P, TURNING_I, TURNING_D, TURNING_S, 0.0, 0.0);
	}

	public static final class OIConstants {
		private OIConstants() {
			/* This utility class should not be instantiated */
		}

		public static final int DRIVER_CONTROLLER_PORT = 0;
		public static final int OPERATOR_CONTROLLER_PORT = 1;

		public static final double DRIVER_DEADBAND = 0.15;
		public static final double OPERATOR_DEADBAND = 0.15;

		// See https://www.desmos.com/calculator/e07raajzh5
		// And
		// https://docs.google.com/spreadsheets/d/1Lytrh6q9jkz4u1gmF1Sk8kTpj8DxW-uwRE_QMnTt8Lk
		public static final double CONTROLLER_CORNER_SLOPE_1 = 1 / 0.7;
		public static final double CONTROLLER_CORNER_SLOPE_2 = 0.7;

		public enum DriverMode {
			SINGLE,
			DEV,
			CALIBRATION,
			TUNING
		}

		public static final DriverMode DRIVER_MODE = DriverMode.SINGLE;
	}

	public static final class KrakenMotorConstants {
		private KrakenMotorConstants() {
			/* This utility class should not be instantiated */
		}

		public static final double KRAKENX60_FREE_SPEED_RPM = 6000;
		public static final double KRAKENX60_FREE_SPEED_RPM_FOC = 5800;

		public static final double KRAKENX44_FREE_SPEED_RPM = 7530;

		public static final double TALONFX_FAST_UPDATE_FREQ_HZ = 75;
		public static final double TALONFX_MID_UPDATE_FREQ_HZ = 50;
		public static final double TALONFX_SLOW_UPDATE_FREQ_HZ = 4;

		public static final Map<Integer, Kraken> KRAKEN_MOTOR_MAP = new HashMap<>();

		public static final Map<String, List<Kraken>> KRAKEN_MOTOR_GROUPS = new HashMap<>();

		public static Map<String, List<Kraken>> initializeMotorGroupMap() {
			ArrayList<Kraken> driveMotorList = new ArrayList<>();
			driveMotorList.add(
					KRAKEN_MOTOR_MAP.get(MK5nSwerveModuleConstants.FRONT_LEFT_DRIVING_CAN_ID));
			driveMotorList.add(
					KRAKEN_MOTOR_MAP.get(MK5nSwerveModuleConstants.FRONT_RIGHT_DRIVING_CAN_ID));
			driveMotorList.add(
					KRAKEN_MOTOR_MAP.get(MK5nSwerveModuleConstants.REAR_LEFT_DRIVING_CAN_ID));
			driveMotorList.add(
					KRAKEN_MOTOR_MAP.get(MK5nSwerveModuleConstants.REAR_RIGHT_DRIVING_CAN_ID));
			KRAKEN_MOTOR_GROUPS.put("Drive", driveMotorList);

			ArrayList<Kraken> turnMotorList = new ArrayList<>();
			turnMotorList.add(
					KRAKEN_MOTOR_MAP.get(MK5nSwerveModuleConstants.FRONT_LEFT_TURNING_CAN_ID));
			turnMotorList.add(
					KRAKEN_MOTOR_MAP.get(MK5nSwerveModuleConstants.FRONT_RIGHT_TURNING_CAN_ID));
			turnMotorList.add(
					KRAKEN_MOTOR_MAP.get(MK5nSwerveModuleConstants.REAR_LEFT_TURNING_CAN_ID));
			turnMotorList.add(
					KRAKEN_MOTOR_MAP.get(MK5nSwerveModuleConstants.REAR_RIGHT_TURNING_CAN_ID));
			KRAKEN_MOTOR_GROUPS.put("Turn", turnMotorList);

			return KRAKEN_MOTOR_GROUPS;
		}
	}

	public static final class CANConstants {
		private CANConstants() {
			/* This utility class should not be instantiated */
		}

		/** CANBus ID parameters outlined in {@link com.ctre.phoenix6.CANBus} */
		public static final String MAIN_BUS_ID = "can_s0";

		public static final String DRIVEBASE_BUS_ID = "can_s1";

		public static final CANBus MAIN_BUS = new CANBus(MAIN_BUS_ID);
		public static final CANBus DRIVEBASE_BUS = new CANBus(DRIVEBASE_BUS_ID);
	}

	public static final class CANCoderConstants {
		private CANCoderConstants() {
			/* This utility class should not be instantiated */
		}

		public static final double ENCODER_UPDATE_FREQ_HZ = 100;
	}

	public static final class CANRangeConstants {
		private CANRangeConstants() {
			/* This utility class should not be instantiated */
		}

		public static final double UPDATE_FREQUENCY = 33;
	}

	public static final class PigeonConstants {
		private PigeonConstants() {
			/* This utility class should not be instantiated */
		}

		public static final double PIGEON_FAST_UPDATE_FREQ_HZ = 250;
	}

	public static final class GeneralHardwareConstants {
		private GeneralHardwareConstants() {
			/* This utility class should not be instantiated */
		}

		public static final boolean SAFE_HARDWARE_MODE = false;
		public static final double TIMEOUT_SECONDS = 1.0;
	}

	public static final class FieldConstants {
		private FieldConstants() {
			/* This utility class should not be instantiated */
		}

		public static boolean IS_SIMULATION = RobotBase.isSimulation();
		public static boolean IS_REAL = !IS_SIMULATION;

		public static final double FIELD_LENGTH = 16.5890;
		public static final double FIELD_WIDTH = 8.0756;

		public static final double ALLIANCE_SHOT_TOLERANCE = 0.85;
		public static final double ALLIANCE_LINE_BLUE = 4.0271;
		public static final double ALLIANCE_LINE_RED = 12.5488;
	}
}
