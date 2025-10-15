package frc.robot.subsystems.state_space.AlgaeArm;

import java.util.ArrayList;
import java.util.List;

import org.littletonrobotics.junction.AutoLog;

import frc.robot.utils.selfCheck.SelfChecking;

public interface AlgaeArmIO {
	@AutoLog
	public static class AlgaeArmIOInputs {
		public double positionRad = 0.0;
		public double velocityRadPerSec = 0.0;
		public double armTemp = 0.0;
		public double appliedVolts = 0.0;
		public boolean resetSwitchTriggered = false;
		public double[] currentAmps = new double[] {};
	}

	/** Updates the set of loggable inputs. */
	public default void updateInputs(AlgaeArmIOInputs inputs) {}

	/** Dumb control the Arm using volts, no State Space */
	public default void setVoltage(double volts) {}
	public default void setPosition(double positionRads){}
	/** Update the motor controllers to a specificed max amperage */
	public default void setCurrentLimit(int amps) {}
	public default void setPID(double kP, double kI, double kD, double kS, double kG, double kV){}
	public default void reset(double radians){}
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
