package frc.robot.commands.logging;

import frc.robot.util.Constants.KrakenMotorConstants;
import frc.robot.util.hardware.phoenix.Kraken;
import org.wpilib.command2.Command;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.networktables.NetworkTableInstance;

import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Map.Entry;
import java.util.Objects;

public class NTGainTuner extends Command {

	NetworkTable table = NetworkTableInstance.getDefault().getTable("Calibration");
	Map<List<Kraken>, Map<NetworkTableEntry, Double>> krakenEntries = new HashMap<>();

	public NTGainTuner() {
		// Initialize the motor group map
		Map<String, List<Kraken>> krakenMotorGroups =
				KrakenMotorConstants.initializeMotorGroupMap();

		// Initialize the NetworkTableEntries for the PID values of the motor group
		initializeMotorEntries(krakenMotorGroups);
	}

	@Override
	public boolean runsWhenDisabled() {
		return true;
	}

	private void initializeMotorEntries(Map<String, List<Kraken>> krakenMotorGroups) {
		// Loop through the motor group
		for (int i = 0; i < krakenMotorGroups.size(); i++) {

			// Get the name of the current motor group
			String groupName = krakenMotorGroups.keySet().toArray()[i].toString();

			// Get the NetworkTableEntries for the gain values of the current motor group
			NetworkTableEntry pEntry = table.getEntry(groupName + "/0-P");
			NetworkTableEntry iEntry = table.getEntry(groupName + "/1-I");
			NetworkTableEntry dEntry = table.getEntry(groupName + "/2-D");
			NetworkTableEntry sEntry = table.getEntry(groupName + "/3-S");
			NetworkTableEntry vEntry = table.getEntry(groupName + "/4-V");
			NetworkTableEntry gEntry = table.getEntry(groupName + "/5-G");

			// Get the first motor of the current motor group
			List<Kraken> motorGroup = krakenMotorGroups.get(groupName);
			Kraken motor = motorGroup.getFirst();

			// Get the gain values of the first motor
			double pValue = motor.getP();
			double iValue = motor.getI();
			double dValue = motor.getD();
			double sValue = motor.getS();
			double vValue = motor.getV();
			double gValue = motor.getG();

			// Set the gain values in the NetworkTableEntries
			pEntry.setDouble(pValue);
			iEntry.setDouble(iValue);
			dEntry.setDouble(dValue);
			sEntry.setDouble(sValue);
			vEntry.setDouble(vValue);
			gEntry.setDouble(gValue);

			// Create a map of NetworkTableEntries and their corresponding gain values
			Map<NetworkTableEntry, Double> motorEntries = new HashMap<>();
			motorEntries.put(pEntry, pValue);
			motorEntries.put(iEntry, iValue);
			motorEntries.put(dEntry, dValue);
			motorEntries.put(sEntry, sValue);
			motorEntries.put(vEntry, vValue);
			motorEntries.put(gEntry, gValue);

			// Add the motor group and its corresponding NetworkTableEntries to the entries map
			krakenEntries.put(motorGroup, motorEntries);
		}
	}

	@Override
	public void execute() {
		// Loop through all of the entries and update the values
		for (Map.Entry<List<Kraken>, Map<NetworkTableEntry, Double>> entry :
				krakenEntries.entrySet()) {
			updateKrakenValues(entry);
		}
	}

	private void updateKrakenValues(Map.Entry<List<Kraken>, Map<NetworkTableEntry, Double>> entry) {
		for (Map.Entry<NetworkTableEntry, Double> entry2 : entry.getValue().entrySet()) {
			double NTValue = entry2.getKey().getDouble(entry2.getValue());
			if (NTValue != entry2.getValue()) {
				String entryPath = entry2.getKey().getName();
				// We are given a full path like "/Calibration/FrontLeftTurn/3-FF"
				// We just want that "FF" part
				String lastPart = entryPath.substring(entryPath.lastIndexOf("-") + 1);

				// Update the last known value for future comparisons
				entry2.setValue(NTValue);
				updateTalon(entry.getKey(), lastPart, NTValue);
				System.out.println("*************************************");
			}
		}
	}

	private void updateTalon(List<Kraken> motorList, String name, double NTValue) {
		for (Kraken motor : motorList) {
			switch (name) {
				case "P":
					motor.setP(NTValue);
					break;
				case "I":
					motor.setI(NTValue);
					break;
				case "D":
					motor.setD(NTValue);
					break;
				case "S":
					motor.setS(NTValue);
					break;
				case "V":
					motor.setV(NTValue);
					break;
				case "G":
					motor.setG(NTValue);
					break;
			}
		}
		System.err.println(
				"Updated "
						+ getKeyByValue(KrakenMotorConstants.KRAKEN_MOTOR_GROUPS, motorList)
						+ "'s "
						+ name
						+ " to "
						+ NTValue);
	}

	/**
	 * Retrieves the key associated with a given value in a map.
	 *
	 * @param map   the map to search in
	 * @param value the value to search for
	 * @return the key associated with the given value, or null if not found
	 */
	private <T, E> T getKeyByValue(Map<T, E> map, E value) {
		for (Entry<T, E> entry : map.entrySet()) {
			if (Objects.equals(value, entry.getValue())) {
				return entry.getKey();
			}
		}
		return null;
	}

	// Called once the command ends or is interrupted.
	@Override
	public void end(boolean interrupted) {}

	// Returns true when the command should end.
	@Override
	public boolean isFinished() {
		return false;
	}
}
