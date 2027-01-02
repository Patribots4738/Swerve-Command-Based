package frc.robot.util.custom;

import org.wpilib.command2.Command;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

public class ExtendedTunableDouble {

	private final TunableDouble tunableDouble;

	public ExtendedTunableDouble(String key, double defaultValue) {
		this.tunableDouble = Tunables.addDouble(key, defaultValue);
	}

	public ExtendedTunableDouble(String key) {
		this(key, 0.0);
	}

	public boolean hasChanged() {
		return tunableDouble.hasChanged() && !RobotState.isFMSAttached();
	}

	public Trigger onChanged() {
		return new Trigger(this::hasChanged);
	}

	public Trigger onChanged(Command command) {
		return onChanged().onTrue(command);
	}

	public double get() {
		return tunableDouble.get();
	}

	public void set(double value) {
		tunableDouble.set(value);
	}
}
