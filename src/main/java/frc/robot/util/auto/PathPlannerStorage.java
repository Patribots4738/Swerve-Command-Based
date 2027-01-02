package frc.robot.util.auto;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;
import frc.robot.Robot;
import frc.robot.Robot.GameMode;
import frc.robot.RobotContainer;
import frc.robot.util.Constants.AutoConstants;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.BiConsumer;

/**
 * This file represents all of the auto paths that we will have They will be primarily compiled
 * through PathPlannerTrajectory.importChoreoPaths, with each segment having its own method to make
 * sure that the modularity stays clean
 */
public class PathPlannerStorage {

	private final Selectable<Command> autoChooser;

	private static final Map<String, List<PathPlannerPath>> AUTO_PATHS = new HashMap<>();

	/** Creates a new AutoPathStorage object. */
	public PathPlannerStorage() {
		String defaultAuto = AutoConstants.AUTO_NAMES.length > 0 ? AutoConstants.AUTO_NAMES[0] : "";
		autoChooser = AutoBuilder.buildAutoChooser(defaultAuto);
		Tunables.publish("Auto Routine", autoChooser);
	}

	public void configureAutoChooser() {
		// AutoBuilder::buildAutoChooser will load all autos in the `deploy` directory. Since the
		// `deploy` process does not automatically clear the `deploy` directory, old auto files
		// that have since been deleted from the project could remain on the RIO, therefore being
		// added to the auto chooser.
		//
		// To remove old options, the `deploy` directory will need to be cleared manually via SSH,
		// WinSCP, re-imaging the RIO, etc.

		// Cache the paths for every available auto for trajectory visualization.
		Set<String> autoNames = new LinkedHashSet<>(AutoBuilder.getAllAutoNames());
		autoNames.addAll(Arrays.asList(AutoConstants.AUTO_NAMES));

		for (String autoName : autoNames) {
			if (AUTO_PATHS.containsKey(autoName)) {
				continue;
			}

			try {
				List<PathPlannerPath> paths = PathPlannerAuto.getPathGroupFromAutoFile(autoName);
				if (!paths.isEmpty()) {
					AUTO_PATHS.put(autoName, paths);
				}
			} catch (Exception e) {
				System.err.println("Failed to load paths for auto: " + autoName);
				e.printStackTrace();
			}
		}

		bindListener(getUpdatePathViewerCommand());
	}

	public Command getSelectedAuto() {
		return autoChooser.getSelected();
	}

	public String getSelectedAutoName() {
		String selectedName = autoChooser.getSelectedName();
		return selectedName == null ? "None" : selectedName;
	}

	public void bindListener(BiConsumer<String, Command> consumer) {
		autoChooser.onChange(consumer);
	}

	public Selectable<Command> getAutoChooser() {
		return this.autoChooser;
	}

	public Command updatePathViewerCommand() {
		return Commands.either(
						Commands.runOnce(() -> {
							List<Pose2d> autoPoses = getAutoPoses(getSelectedAutoName());
							RobotContainer.field2d.getObject("path").setPoses(autoPoses);
							updateContainerStartingPose(
									autoPoses.isEmpty() ? Pose2d.ZERO : autoPoses.getFirst());
						}),
						Commands.runOnce(() ->
								RobotContainer.field2d
										.getObject("path")
										.setPoses(new ArrayList<>())),
						() -> Robot.gameMode == GameMode.DISABLED)
				.ignoringDisable(true);
	}

	private static void updateContainerStartingPose(Pose2d startingPose) {
		RobotContainer.autoStartingPose = startingPose;
	}

	private BiConsumer<String, Command> getUpdatePathViewerCommand() {
		return (_, _) -> CommandScheduler.getInstance().schedule(updatePathViewerCommand());
	}

	public List<Pose2d> getAutoPoses(String name) {
		List<PathPlannerPath> paths = PathPlannerStorage.AUTO_PATHS.get(name);
		List<Pose2d> autoPoses = new ArrayList<>();
		if (paths == null) return autoPoses;
		// Flip for red alliance
		// and add all the poses to the list
		for (PathPlannerPath path : paths) {
			List<Pose2d> pathPoses =
					Robot.isRedAlliance() ? path.flipPath().getPathPoses() : path.getPathPoses();
			autoPoses.addAll(pathPoses);
		}

		return autoPoses;
	}
}
