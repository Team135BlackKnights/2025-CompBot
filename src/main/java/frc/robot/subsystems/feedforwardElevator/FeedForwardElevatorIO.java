package frc.robot.subsystems.feedforwardElevator;


import java.util.ArrayList;
import java.util.List;

import org.littletonrobotics.junction.AutoLog;

import frc.robot.utils.selfCheck.SelfChecking;

public interface FeedForwardElevatorIO {
	@AutoLog
	public static class FeedForwardElevatorIOInputs {
		public double positionMeters = 0.0;
		public double velocityMetersPerSec = 0.0;
		public double leftElevatorTemp = 0.0;
		public double rightElevatorTemp = 0.0;
		public double appliedVolts = 0.0;
		public double[] currentAmps = new double[] {};
	}

	/** Updates the set of loggable inputs. */
	public default void updateInputs(FeedForwardElevatorIOInputs inputs) {}

	/** Dumb control the elevator using volts, no State Space */
	public default void setVoltage(double volts) {}

	/** Update the motor controllers to a specificed max amperage */
	public default void setCurrentLimit(int amps) {}

	/** Stop in open loop. */
	public default void stop() {}

	/**
	 * Get a list of the SelfChecking interface for all hardware in that
	 * implementation
	 */
	public default List<SelfChecking> getSelfCheckingHardware() {
		return new ArrayList<SelfChecking>();
	}
}
