package frc.robot.subsystems.state_space.AlgaeArm;

import edu.wpi.first.math.MathUtil;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.utils.state_space.StateSpaceConstants;

public class AlgaeArmIOSim implements AlgaeArmIO {
	private double appliedVolts = 0.0;
	/**
	 * Constructs a single-jointed SingleJointedarm simulation with the given
	 * parameters.
	 * 
	 * @param SingleJointedarmGearing The gearing ratio of the SingleJointedarm.
	 *                                   >1 means reduction.
	 * @param SingleJointedarmLength  The length of the SingleJointedarm (in
	 *                                   meters)
	 * @param minPosition             The minimum allowed position of the
	 *                                   SingleJointedarm (in radians).
	 * @param maxPosition             The maximum allowed position of the
	 *                                   SingleJointedarm (in radians).
	 * @param startingPosition        The initial position of the
	 *                                   SingleJointedarm (in radians).
	 *                                   Calculates the position, velocity, and
	 *                                   acceleration of the SingleJointedarm
	 *                                   based on the applied motor voltage and
	 *                                   time step. Provides current position,
	 *                                   velocity, and voltage outputs for
	 *                                   monitoring and control purposes.
	 */
	private final SingleJointedArmSim simArm;

	public AlgaeArmIOSim() {
		simArm= new SingleJointedArmSim(
			LinearSystemId.createSingleJointedArmSystem(StateSpaceConstants.AlgaeArm.gearbox, StateSpaceConstants.AlgaeArm.armMOI, StateSpaceConstants.AlgaeArm.armGearing), DCMotor.getKrakenX60(1),
			StateSpaceConstants.AlgaeArm.armGearing,
			StateSpaceConstants.AlgaeArm.armLength,
			StateSpaceConstants.AlgaeArm.startingPosition,
			StateSpaceConstants.AlgaeArm.maxPosition, false,
			StateSpaceConstants.AlgaeArm.startingPosition,
			StateSpaceConstants.AlgaeArm.m_KalmanEncoderPosition.get(), StateSpaceConstants.AlgaeArm.m_KalmanEncoderVelocity.get());
	}

	@Override
	public void updateInputs(AlgaeArmIOInputs inputs) {
		simArm.setInputVoltage(appliedVolts);
		simArm.update(.02);
		inputs.appliedVolts = appliedVolts;
		inputs.positionRad = simArm.getAngleRads();
		inputs.velocityRadPerSec = simArm.getVelocityRadPerSec();
		inputs.currentAmps = new double[] {
				MathUtil.clamp(simArm.getCurrentDrawAmps(),
						-StateSpaceConstants.AlgaeArm.currentLimit,
						StateSpaceConstants.AlgaeArm.currentLimit)
		}; //Coconut, it somehow pulls "200" amps at full.. Just NO.
	}

	@Override
	public void setVoltage(double volts) { appliedVolts = volts; }

	@Override
	/** Stop the arm by telling it to go to its same position with 0 speed. */
	public void stop() {
		setVoltage(0);
	}
}