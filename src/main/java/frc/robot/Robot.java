package frc.robot;

import frc.robot.util.Constants.KrakenMotorConstants;
import frc.robot.util.Constants.LoggingConstants;
import frc.robot.util.hardware.phoenix.Kraken;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.system.Timer;

import java.util.Optional;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 */
public class Robot extends LoggedRobot {

	private static Alliance alliance;
	private boolean isFirstPrint = true;
	public static GameMode gameMode = GameMode.DISABLED;

	public enum GameMode {
		DISABLED,
		AUTONOMOUS,
		TELEOP,
		TEST
	}

	public static double currentTimestamp = 0;
	public static double previousTimestamp = 0;

	private Command autonomousCommand;

	private final RobotContainer robotContainer;

	public Robot() {
		// Git metadata for tracking version for AKit
		Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
		Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
		Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
		Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
		Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);

		switch (LoggingConstants.getMode()) {
			case REAL:
				Logger.addDataReceiver(new WPILOGWriter("/media/sda1/logs")); // Log to a USB stick
				Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
				break;
			case REPLAY:
				String logPath =
						LogFileUtil
								.findReplayLog(); // Pull the replay logValues from AdvantageScope
				// (or
				// prompt the user)
				Logger.setReplaySource(new WPILOGReader(logPath)); // Read replay logValues
				Logger.addDataReceiver(
						new WPILOGWriter(
								LogFileUtil.addPathSuffix(
										logPath, "_sim"))); // Save outputs to a new logValues
				break;
			case SIM:
				Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
				break;
		}

		Logger.start();

		robotContainer = new RobotContainer();
	}

	@Override
	public void driverStationConnected() {
		DriverStationBackend.silenceJoystickConnectionAlert(true);
	}

	/**
	 * This function is called every 20 ms, no matter the mode. Used for items like diagnostics ran
	 * during disabled, autonomous, teleoperated and test. :D
	 *
	 * <p>This runs after the mode specific periodic functions, but before LiveWindow and
	 * SmartDashboard integrated updating.
	 */
	@Override
	public void robotPeriodic() {
		updatePreviousTimestamp();
		updateCurrentTimestamp();
		CommandScheduler.getInstance().run();
	}

	@Override
	public void disabledStart() {
		setGameMode(GameMode.DISABLED);
		robotContainer.onDisabled();
		isFirstPrint = true;
	}

	@Override
	public void disabledPeriodic() {
		// Now while this may not necessarily be a constant...
		// it needs to be updated.
		DriverStationBackend.refreshData();
		refreshAlliance(isFirstPrint);
		isFirstPrint = false;
	}

	@Override
	public void disabledEnd() {
		setGameModeStartTimestamp();
	}

	@Override
	public void autonomousStart() {
		setGameMode(GameMode.AUTONOMOUS);
		robotContainer.onEnabled();
		// We only need to update alliance because
		// sim GUI starts the bot in a "disconnected"
		// state which won't update the alliance before
		// we enable...
		DriverStationBackend.refreshData();
		refreshAlliance(isFirstPrint);
		isFirstPrint = false;

		autonomousCommand = robotContainer.getAutonomousCommand();

		if (autonomousCommand != null) {
			CommandScheduler.getInstance().schedule(autonomousCommand);
		}
	}

	@Override
	public void autonomousPeriodic() {
		// We have nothing to run in this.
	}

	@Override
	public void autonomousEnd() {
		// Stop our autonomous command if it is still running.
		System.out.printf(
				"*** Auto finished in %.2f secs ***%n",
				Robot.currentTimestamp - RobotContainer.gameModeStart);
		if (autonomousCommand != null) {
			autonomousCommand.cancel();
		}
	}

	@Override
	public void teleopStart() {
		setGameMode(GameMode.TELEOP);
		robotContainer.onEnabled();
	}

	@Override
	public void teleopPeriodic() {
		// We have nothing to run in this.
	}

	@Override
	public void utilityStart() {
		// Cancels all running commands at the start of test mode.
		setGameMode(GameMode.TEST);
		CommandScheduler.getInstance().cancelAll();
		robotContainer.onEnabled();
	}

	@Override
	public void utilityPeriodic() {
		// We have nothing to run in this.
	}

	@Override
	public void utilityEnd() {
		// Switch back to the normal button loop!
		CommandScheduler.getInstance()
				.setActiveButtonLoop(CommandScheduler.getInstance().getDefaultButtonLoop());
	}

	@Override
	public void simulationPeriodic() {
		refreshAlliance(isFirstPrint);
		isFirstPrint = false;

		for (Kraken kraken : KrakenMotorConstants.KRAKEN_MOTOR_MAP.values()) {
			kraken.tick();
		}
	}

	private static void updatePreviousTimestamp() {
		Robot.previousTimestamp = Robot.currentTimestamp;
	}

	private static void updateCurrentTimestamp() {
		Robot.currentTimestamp = Timer.getTimestamp();
	}

	private static void setGameModeStartTimestamp() {
		RobotContainer.gameModeStart = Robot.currentTimestamp;
	}

	private static void setGameMode(GameMode gameMode) {
		Robot.gameMode = gameMode;
	}

	private static void refreshAlliance(boolean isFirstPrint) {
		Optional<Alliance> optionalAlliance = MatchState.getAlliance();
		optionalAlliance.ifPresent(value -> Robot.alliance = value);

		if (isFirstPrint && optionalAlliance.isEmpty()) {
			System.err.println("Alliance from DriverStationBackend is invalid!");
		}
	}

	public static boolean isRedAlliance() {
		return Robot.alliance == Alliance.RED;
	}

	public static boolean isBlueAlliance() {
		return Robot.alliance == Alliance.BLUE;
	}
}
