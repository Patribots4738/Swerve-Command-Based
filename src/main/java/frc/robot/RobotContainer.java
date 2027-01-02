package frc.robot;

import frc.robot.commands.characterization.FeedForwardCharacterization;
import frc.robot.commands.characterization.StaticCharacterization;
import frc.robot.commands.characterization.WheelRadiusCharacterization;
import frc.robot.commands.drive.Drive;
import frc.robot.commands.logging.NTGainTuner;
import frc.robot.commands.managers.HDCTuner;
import frc.robot.subsystems.drive.Swerve;
import frc.robot.util.Constants.AutoConstants;
import frc.robot.util.Constants.OIConstants;
import frc.robot.util.auto.PathPlannerStorage;
import frc.robot.util.custom.PatriBoxController;
import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.event.EventLoop;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.tunable.Tunables;

import java.util.function.BooleanSupplier;

public class RobotContainer {

	//	private PowerDistribution pdh;

	private final EventLoop testButtonBindingLoop = new EventLoop();

	private final PatriBoxController driver;

	@SuppressWarnings("unused")
	private final PatriBoxController operator;

	private boolean fieldRelativeToggle = true;
	private final BooleanSupplier robotRelativeSupplier;

	private final Swerve swerve;

	public static Field2d field2d = new Field2d();

	private final PathPlannerStorage pathPlannerStorage;
	private final HDCTuner hdcTuner;

	// Draggables
	@AutoLogOutput(key = "Draggables/FreshCode")
	public static boolean freshCode = true;

	@AutoLogOutput(key = "Draggables/RobotPose2d")
	public static Pose2d robotPose2d = new Pose2d();

	@AutoLogOutput(key = "Draggables/RobotPose3d")
	public static Pose3d robotPose3d = new Pose3d();

	@AutoLogOutput(key = "Draggables/SwerveMeasuredStates")
	public static SwerveModuleVelocity[] swerveMeasuredStates;

	@AutoLogOutput(key = "Draggables/SwerveDesiredStates")
	public static SwerveModuleVelocity[] swerveDesiredStates;

	@AutoLogOutput(key = "Draggables/GameModeStart")
	public static double gameModeStart = 0;

	@AutoLogOutput(key = "Draggables/AutoStartingPose")
	public static Pose2d autoStartingPose = Pose2d.ZERO;

	public RobotContainer() {

		System.out.println("Constructing Robot Container...");

		driver =
				new PatriBoxController(
						OIConstants.DRIVER_CONTROLLER_PORT, OIConstants.DRIVER_DEADBAND);
		operator =
				new PatriBoxController(
						OIConstants.OPERATOR_CONTROLLER_PORT, OIConstants.OPERATOR_DEADBAND);

		//        pdh = new PowerDistribution(30);
		//        pdh.setSwitchableChannel(false);

		swerve = new Swerve();
		Tunables.publish("Field", field2d);

		driver.back()
				.toggleOnTrue(Commands.runOnce(() -> fieldRelativeToggle = !fieldRelativeToggle));
		robotRelativeSupplier = () -> fieldRelativeToggle;

		swerve.setDefaultCommand(
				new Drive(
						swerve,
						driver::getLeftY,
						driver::getLeftX,
						() -> -driver.getRightX() / 1.6,
						robotRelativeSupplier,
						() -> (robotRelativeSupplier.getAsBoolean() && Robot.isRedAlliance())));

		hdcTuner =
				new HDCTuner(
						AutoConstants.HDC.getXController(),
						AutoConstants.HDC.getYController(),
						AutoConstants.HDC.getThetaController());

		configureButtonBindings();
		configureTimedEvents();

		pathPlannerStorage = new PathPlannerStorage();

		pathPlannerStorage.configureAutoChooser();
		pathPlannerStorage
				.getAutoChooser()
				.add(
						"WheelRadiusCharacterization",
						swerve.setWheelsOCommand()
								.andThen(Commands.waitSeconds(0.5))
								.andThen(new WheelRadiusCharacterization(swerve)));
		pathPlannerStorage
				.getAutoChooser()
				.add(
						"DriveFeedForwardCharacterization",
						new FeedForwardCharacterization(
								swerve,
								swerve::runDriveCharacterization,
								swerve::getDriveCharacterizationVelocity));
		pathPlannerStorage
				.getAutoChooser()
				.add(
						"TurnStaticCharacterization",
						new StaticCharacterization(
								swerve,
								swerve::runTurnCharacterization,
								swerve::getTurnCharacterizationVelocity));

		CommandScheduler.getInstance().schedule(new NTGainTuner());

		prepareNamedCommands();
	}

	private void configureButtonBindings() {
		configureDriverBindings(driver);
		configureOperatorBindings(operator);
	}

	private void configureTimedEvents() {
		// Reserved for future timed events.
	}

	private void configureDriverBindings(PatriBoxController controller) {

		controller
				.start()
				.onTrue(
						Commands.runOnce(
								() ->
										swerve.resetOdometry(
												new Pose2d(
														swerve.getPose().getTranslation(),
														Rotation2d.fromDegrees(
																Robot.isRedAlliance() ? 0 : 180))),
								swerve));

		controller.leftBumper().whileTrue(swerve.getSetWheelsX());
		controller.rightBumper().whileTrue(swerve.getSetWheelsO());
		controller.button(Gamepad.Button.FACE_RIGHT).whileTrue(swerve.driveCharacterization());
		controller.button(Gamepad.Button.FACE_UP).whileTrue(swerve.getSetWheelsZero());
	}

	@SuppressWarnings("UnusedParameters")
	private void configureOperatorBindings(PatriBoxController controller) {

		// controller.povUp()
		//     .whileTrue(krakenTest.setPosition(() -> krakenTest.getPosition() + 0.2));
		// controller.povDown()
		//     .whileTrue(krakenTest.setPosition(() -> krakenTest.getPosition() - 0.2));
		// controller.a()
		//     .onTrue(krakenTest.setPosition(() -> 0));
		// controller.b()
		//     .whileTrue(krakenTest.setVelocity(() -> 500)
		//         .finallyDo(() -> krakenTest.setVelocity(() -> 0)));
		// controller.x()
		//     .whileTrue(krakenTest.setVelocity(() -> -500)
		//         .finallyDo(() -> krakenTest.setVelocity(() -> 0)));
		// controller.rightTrigger()
		//     .whileTrue(krakenTest.setPercent(controller::getRightY)
		//         .finallyDo(() -> krakenTest.setPercent(() -> 0)));
	}

	public Command getAutonomousCommand() {
		return pathPlannerStorage.getSelectedAuto();
	}

	@SuppressWarnings("unused")
	private void configureHDCBindings(PatriBoxController controller) {
		controller
				.button(Gamepad.Button.DPAD_LEFT, testButtonBindingLoop)
				.onTrue(hdcTuner.controllerDecrementCommand());

		controller
				.button(Gamepad.Button.DPAD_RIGHT, testButtonBindingLoop)
				.onTrue(hdcTuner.controllerIncrementCommand());

		controller
				.button(Gamepad.Button.DPAD_UP, testButtonBindingLoop)
				.onTrue(hdcTuner.increaseCurrentConstantCommand(.1));

		controller
				.button(Gamepad.Button.DPAD_DOWN, testButtonBindingLoop)
				.onTrue(hdcTuner.increaseCurrentConstantCommand(-.1));

		controller.rightBumper(testButtonBindingLoop).onTrue(hdcTuner.constantIncrementCommand());

		controller.leftBumper(testButtonBindingLoop).onTrue(hdcTuner.constantDecrementCommand());

		controller
				.button(Gamepad.Button.FACE_DOWN, testButtonBindingLoop)
				.onTrue(hdcTuner.logCommand());

		controller
				.button(Gamepad.Button.FACE_LEFT, testButtonBindingLoop)
				.onTrue(hdcTuner.multiplyPIDCommand(2));

		controller
				.button(Gamepad.Button.FACE_RIGHT, testButtonBindingLoop)
				.onTrue(hdcTuner.multiplyPIDCommand(.5));
	}

	public void onDisabled() {
		swerve.stopDriving();
		CommandScheduler.getInstance().schedule(pathPlannerStorage.updatePathViewerCommand());
	}

	public void onEnabled() {
		CommandScheduler.getInstance().schedule(pathPlannerStorage.updatePathViewerCommand());
		updateEnabledData();
	}

	private static void updateEnabledData() {
		gameModeStart = Robot.currentTimestamp;
		freshCode = false;
	}

	private void prepareNamedCommands() {
		// Reserved for future use.
	}
}
