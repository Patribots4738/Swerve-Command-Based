package frc.robot.commands.managers;

import frc.robot.util.Constants.AutoConstants;
import frc.robot.util.calc.PatrinomicDriveController;
import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;

public class HDCTuner extends SubsystemBase {

	@AutoLogOutput(key = "Managers//HDCTuner/PIDControllerIndex")
	public int pidControllerIndex = 0;

	@AutoLogOutput(key = "Managers//HDCTuner/PIDIndex")
	public int pidIndex = 0;

	public PIDController xController;
	public PIDController yController;
	public ProfiledPIDController thetaController;

	public HDCTuner(
			PIDController xController,
			PIDController yController,
			ProfiledPIDController thetaController) {
		this.xController = xController;
		this.yController = yController;
		this.thetaController = thetaController;
	}

	public static void updateValues(
			PIDController xController,
			PIDController yController,
			ProfiledPIDController thetaController) {
		AutoConstants.HDC =
				new PatrinomicDriveController(xController, yController, thetaController);
	}

	public void logValues() {
		updateValues(xController, yController, thetaController);
		System.out.printf(
				"XY P: %.4f | I: %.4f | D: %.4f | Theta P: %.4f | I: %.4f | D: %.4f%n",
				xController.getP(),
				xController.getI(),
				xController.getD(),
				thetaController.getP(),
				thetaController.getI(),
				thetaController.getD());
	}

	private void logPidChange() {
		String currentlyEditing;
		switch (pidIndex) {
			case 0 -> currentlyEditing = "P";
			case 1 -> currentlyEditing = "D";
			default -> currentlyEditing = "I";
		}
		System.out.println("Currently editing: " + currentlyEditing);
	}

	public void pidIncrement() {
		if (pidIndex < 3) {
			this.pidIndex++;
			logPidChange();
		}
	}

	public void pidDecrement() {
		if (pidIndex > 0) {
			this.pidIndex--;
			logPidChange();
		}
	}

	private void logControllerChange() {
		System.out.println("Currently editing: " + (pidControllerIndex == 0 ? "XY" : "Theta"));
	}

	public void controllerIncrement() {
		if (pidControllerIndex < 1) {
			this.pidControllerIndex++;
			logControllerChange();
		}
	}

	public void controllerDecrement() {
		if (pidControllerIndex > 0) {
			this.pidControllerIndex--;
			logControllerChange();
		}
	}

	public void increasePID(double value) {
		if (pidControllerIndex == 0) {
			switch (this.pidIndex) {
				case 0:
					xController.setP(xController.getP() + value);
					yController.setP(yController.getP() + value);
					break;
				case 1:
					xController.setD(xController.getD() + value * 0.1);
					yController.setD(yController.getD() + value * 0.1);
					break;
				case 2:
					xController.setI(xController.getI() + value);
					yController.setI(yController.getI() + value);
					break;
				default:
					break;
			}
		} else {
			switch (this.pidIndex) {
				case 0:
					thetaController.setP(thetaController.getP() + value);
					break;
				case 1:
					thetaController.setD(thetaController.getD() + value);
					break;
				case 2:
					thetaController.setI(thetaController.getI() + value);
					break;
				default:
					break;
			}
		}
		logValues();
	}

	public void multiplyPID(double value) {
		if (pidControllerIndex == 0) {
			switch (this.pidIndex) {
				case 0:
					xController.setP(xController.getP() * value);
					yController.setP(yController.getP() * value);
					break;
				case 1:
					xController.setD(xController.getD() * value);
					yController.setD(yController.getD() * value);
					break;
				case 2:
					xController.setI(xController.getI() * value);
					yController.setI(yController.getI() * value);
					break;
			}
		} else {
			switch (this.pidIndex) {
				case 0:
					thetaController.setP(thetaController.getP() * value);
					break;
				case 1:
					thetaController.setD(thetaController.getD() * value);
					break;
				case 2:
					thetaController.setI(thetaController.getI() * value);
					break;
			}
		}
		logValues();
	}

	public Command logCommand() {
		return Commands.runOnce(this::logValues);
	}

	public Command multiplyPIDCommand(double d) {
		return Commands.runOnce(() -> this.multiplyPID(d));
	}

	public Command constantIncrementCommand() {
		return Commands.runOnce(this::pidIncrement);
	}

	public Command constantDecrementCommand() {
		return Commands.runOnce(this::pidDecrement);
	}

	public Command controllerIncrementCommand() {
		return Commands.runOnce(this::controllerIncrement);
	}

	public Command controllerDecrementCommand() {
		return Commands.runOnce(this::controllerDecrement);
	}

	public Command increaseCurrentConstantCommand(double value) {
		return Commands.runOnce(() -> this.increasePID(value));
	}

	public Command decreaseCurrentConstantCommand(double value) {
		return Commands.runOnce(() -> this.increasePID(-value));
	}
}
