package frc.robot.commands.logging;

import com.ctre.phoenix6.StatusCode;
import frc.robot.util.Constants.KrakenMotorConstants;
import frc.robot.util.custom.LoggedTunableNumber;
import frc.robot.util.hardware.phoenix.Kraken;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;

import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.function.BiFunction;
import java.util.function.Function;

public class NTGainTuner extends Command {

	private enum Gain {
		P("0-P", Kraken::getP, Kraken::setP),
		I("1-I", Kraken::getI, Kraken::setI),
		D("2-D", Kraken::getD, Kraken::setD),
		S("3-S", Kraken::getS, Kraken::setS),
		V("4-V", Kraken::getV, Kraken::setV),
		G("5-G", Kraken::getG, Kraken::setG);

		private final String networkTableKey;
		private final Function<Kraken, Double> getter;
		private final BiFunction<Kraken, Double, StatusCode> setter;

		Gain(
				String networkTableKey,
				Function<Kraken, Double> getter,
				BiFunction<Kraken, Double, StatusCode> setter) {
			this.networkTableKey = networkTableKey;
			this.getter = getter;
			this.setter = setter;
		}
	}

	public NTGainTuner() {
		for (Map.Entry<String, List<Kraken>> motorGroup :
				KrakenMotorConstants.initializeMotorGroupMap().entrySet()) {
			Kraken leadMotor = motorGroup.getValue().getFirst();
			EnumMap<Gain, LoggedTunableNumber> entries = new EnumMap<>(Gain.class);

			for (Gain gain : Gain.values()) {
				LoggedTunableNumber entry =
						new LoggedTunableNumber(
								"Calibration/" + motorGroup.getKey() + "/" + gain.networkTableKey);
				double currentMotorValue = gain.getter.apply(leadMotor);
				entry.set(currentMotorValue);

				entries.put(gain, entry);
			}

			for (Gain gain : Gain.values()) {
				LoggedTunableNumber entry = entries.get(gain);
				bindUpdateToTrigger(motorGroup.getKey(), motorGroup.getValue(), entry, gain);
			}
		}
	}

	@Override
	public boolean runsWhenDisabled() {
		return true;
	}

	private void bindUpdateToTrigger(
			String groupName, List<Kraken> motorGroup, LoggedTunableNumber tunable, Gain gain) {
		tunable.onChanged(
				Commands.runOnce(
						() -> applyGainToGroup(groupName, motorGroup, gain, tunable.get())));
	}

	private void applyGainToGroup(
			String groupName, List<Kraken> motorGroup, Gain gain, double value) {
		for (Kraken kraken : motorGroup) {
			StatusCode code = gain.setter.apply(kraken, value);

			if (code.isError()) {
				System.err.println(
						"Motor "
								+ kraken.getDeviceID()
								+ " failed to apply gain! Error code "
								+ code.value);
			}
		}

		System.out.println("Updated " + groupName + "'s " + gain + " to " + value);
	}
}
