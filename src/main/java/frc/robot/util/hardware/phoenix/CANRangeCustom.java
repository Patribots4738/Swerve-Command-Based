package frc.robot.util.hardware.phoenix;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.CANrangeConfigurator;
import com.ctre.phoenix6.configs.FovParamsConfigs;
import com.ctre.phoenix6.configs.ProximityParamsConfigs;
import com.ctre.phoenix6.configs.ToFParamsConfigs;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.signals.UpdateModeValue;
import frc.robot.util.Constants.CANConstants;
import frc.robot.util.Constants.CANRangeConstants;
import frc.robot.util.Constants.FieldConstants;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.Distance;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import static frc.robot.util.Constants.GeneralHardwareConstants.TIMEOUT_SECONDS;

public class CANRangeCustom extends CANrange {

	private final ProximityParamsConfigs proxParamsConfigs = new ProximityParamsConfigs();
	private final FovParamsConfigs fovParamsConfigs = new FovParamsConfigs();
	private final ToFParamsConfigs tofParamsConfigs = new ToFParamsConfigs();

	private final CANrangeConfigurator configurator = getConfigurator();

	private final StatusSignal<Distance> distance;
	private final StatusSignal<Boolean> isDetected;

	private static final double FP_IMPRECISION_TOLERANCE = 1e-9;

	/**
	 * Represents a custom CANRange with additional functionality. Extends the base CANrange class.
	 *
	 * @param id the unique identifier for the CANRange
	 */
	public CANRangeCustom(int id) {
		super(id, CANConstants.MAIN_BUS);

		if (FieldConstants.IS_REAL) {
			restoreFactoryDefaults();
		}

		distance = getDistance();
		isDetected = getIsDetected();
		// Only update the canrange in specific game modes because it might only be useful in auton
		if (FieldConstants.IS_REAL) {
			applySignalFrequency(CANRangeConstants.UPDATE_FREQUENCY, distance, isDetected);
			applyParameter(
					() -> optimizeBusUtilization(0, TIMEOUT_SECONDS), "Optimize Bus Utilization");
		}
	}

	/**
	 * Returns the distance as a double value
	 *
	 * @return the distance away from the object as a double
	 */
	public double getDistanceAsDouble() {
		return distance.getValueAsDouble();
	}

	/**
	 * Returns whether the object is detected as a boolean
	 *
	 * @return whether the object is detected as a boolean
	 */
	public boolean getIsDetectedAsBoolean() {
		return isDetected.getValue();
	}

	/**
	 * Restores the factory defaults of the CANRange.
	 *
	 * @return The status code indicating the result of the operation.
	 */
	public StatusCode restoreFactoryDefaults() {
		return applyParameter(
				() -> configurator.apply(new CANrangeConfiguration(), TIMEOUT_SECONDS),
				"Factory Defaults");
	}

	/**
	 * Applies a parameter to the CANRange device and returns the status code.
	 *
	 * @param configApplication the supplier function that applies the parameter configuration
	 * @param name the name of the parameter
	 * @return the status code indicating the result of applying the parameter
	 */
	public StatusCode applyParameter(
			Supplier<StatusCode> configApplication,
			Supplier<StatusCode> refreshConfig,
			BooleanSupplier parameterCheckSupplier,
			String name) {
		return DeviceUtil.applyParameter(
				configApplication, refreshConfig, parameterCheckSupplier, name, getDeviceID());
	}

	/**
	 * Applies a parameter to the device configuration without checking the parameter.
	 *
	 * @param configApplication the supplier that applies the configuration parameter
	 * @param configName the name of the configuration parameter
	 * @return the status code indicating the success or failure of the configuration application
	 */
	public StatusCode applyParameter(Supplier<StatusCode> configApplication, String configName) {
		return DeviceUtil.applyParameter(configApplication, configName, getDeviceID());
	}

	/**
	 * Applies the specified signal frequency to the given status signals for the CANRange device.
	 *
	 * @param frequency The signal frequency to be applied.
	 * @param signals The status signals to which the frequency should be applied.
	 * @return The status code indicating the success or failure of applying the signal frequency.
	 */
	public StatusCode applySignalFrequency(double frequency, BaseStatusSignal... signals) {
		return DeviceUtil.applySignalFrequency(frequency, getDeviceID(), signals);
	}

	/**
	 * Refreshes the signals of the CANRange and returns the status code.
	 *
	 * @return The status code indicating the success or failure of the signal refresh.
	 */
	public StatusCode refreshSignals() {
		return BaseStatusSignal.refreshAll(distance, isDetected);
	}

	/**
	 * Configures the parameters of the FOV in which things are detected.
	 *
	 * @param centerX The center of the FOV on the x plane.
	 * @param centerY The center of the FOV on the y plane.
	 * @param rangeX The range at which the FOV spans on the x plane.
	 * @param rangeY The range at which the FOV spans on the y plane.
	 */
	public StatusCode configFOVParams(
			double centerX, double centerY, double rangeX, double rangeY) {
		fovParamsConfigs.FOVCenterX = centerX;
		fovParamsConfigs.FOVCenterY = centerY;
		fovParamsConfigs.FOVRangeX = rangeX;
		fovParamsConfigs.FOVRangeY = rangeY;
		// Should fix the previous issues with floating point imprecision.
		// Also uses provided then received to follow MathUtil.isNear()
		// wanted parameters of expected then actual.
		return applyParameter(
				() -> configurator.apply(fovParamsConfigs, TIMEOUT_SECONDS),
				() -> configurator.refresh(fovParamsConfigs, TIMEOUT_SECONDS),
				() ->
						MathUtil.isNear(
										centerX,
										fovParamsConfigs.FOVCenterX,
										FP_IMPRECISION_TOLERANCE)
								&& MathUtil.isNear(
										centerY,
										fovParamsConfigs.FOVCenterY,
										FP_IMPRECISION_TOLERANCE)
								&& MathUtil.isNear(
										rangeX,
										fovParamsConfigs.FOVRangeX,
										FP_IMPRECISION_TOLERANCE)
								&& MathUtil.isNear(
										rangeY,
										fovParamsConfigs.FOVRangeY,
										FP_IMPRECISION_TOLERANCE),
				"Fov Params");
	}

	/**
	 * Configures the paramaters of the proximity at which things are detected.
	 *
	 * @param minValid The minimum signal strength for a valid measurement.
	 * @param hysteresis Used to account for dips above and below the set threshold.
	 * @param threshold Threshold at which an object will be detected.
	 */
	public StatusCode configProxParams(double minValid, double hysteresis, double threshold) {
		proxParamsConfigs.MinSignalStrengthForValidMeasurement = minValid;
		proxParamsConfigs.ProximityHysteresis = hysteresis;
		proxParamsConfigs.ProximityThreshold = threshold;
		return applyParameter(
				() -> configurator.apply(proxParamsConfigs, TIMEOUT_SECONDS),
				() -> configurator.refresh(proxParamsConfigs, TIMEOUT_SECONDS),
				// see comment in configFOVParams()
				() ->
						MathUtil.isNear(
										minValid,
										proxParamsConfigs.MinSignalStrengthForValidMeasurement,
										FP_IMPRECISION_TOLERANCE)
								&& MathUtil.isNear(
										proxParamsConfigs.ProximityHysteresis,
										hysteresis,
										FP_IMPRECISION_TOLERANCE)
								&& MathUtil.isNear(
										proxParamsConfigs.ProximityThreshold,
										threshold,
										FP_IMPRECISION_TOLERANCE),
				"Proximity Params");
	}

	/**
	 * Time of Flight paramaters.
	 *
	 * @param frequency The update frequency.
	 * @param updateModeValue The set update mode either LongRangeUserFreq, ShortRange100Hz, or
	 *     ShortRangeUserFreq.
	 */
	public StatusCode configToFParams(double frequency, UpdateModeValue updateModeValue) {
		tofParamsConfigs.UpdateFrequency = frequency;
		tofParamsConfigs.UpdateMode = updateModeValue;
		return applyParameter(
				() -> configurator.apply(tofParamsConfigs, TIMEOUT_SECONDS),
				() -> configurator.refresh(tofParamsConfigs, TIMEOUT_SECONDS),
				// see comment in configFOVParams()
				() ->
						MathUtil.isNear(
										tofParamsConfigs.UpdateFrequency,
										frequency,
										FP_IMPRECISION_TOLERANCE)
								&& tofParamsConfigs.UpdateMode == updateModeValue,
				"ToF Params");
	}
}
