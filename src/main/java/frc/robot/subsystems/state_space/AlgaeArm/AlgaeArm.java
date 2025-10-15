package frc.robot.subsystems.state_space.AlgaeArm;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.EncoderType;
import frc.robot.Constants.TuningConstants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.SubsystemChecker;
import frc.robot.subsystems.state_space.AlgaeArm.Encoder.AlgaeArmEncoderIO;
import frc.robot.utils.LoggableTunedNumber;
import frc.robot.utils.drive.DriveConstants;
import frc.robot.utils.drive.Sensors.EncoderIOInputsAutoLogged;
import frc.robot.utils.selfCheck.SelfChecking;
import frc.robot.utils.state_space.StateSpaceConstants;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.function.BooleanSupplier;

public class AlgaeArm extends SubsystemChecker {
	private final AlgaeArmIO singleJointedArmIO;
	private final AlgaeArmEncoderIO singleJointedArmEncoderIO;
	private final EncoderIOInputsAutoLogged singleJointedArmEncoderIOInputs = new EncoderIOInputsAutoLogged();
	private final AlgaeArmIOInputsAutoLogged inputs = new AlgaeArmIOInputsAutoLogged();
	private static double m_velocity, m_position;
	private static LoggableTunedNumber holdAngle = new LoggableTunedNumber("AlgaeArm/HoldAngle",.0625,TuningConstants.isTuningArm);
	private static LoggableTunedNumber holdVolt = new LoggableTunedNumber("AlgaeArm/HoldVoltage",-.75,TuningConstants.isTuningArm);
	private static LoggableTunedNumber zeroVolt = new LoggableTunedNumber("AlgaeArm/ZeroVoltage",-1.5,TuningConstants.isTuningArm);
	/**
	 * Create a TrapezoidProfile, which holds constraints and states of our
	 * SingleJointedarm, allowing smooth motion control for the SingleJointedarm.
	 * Created with constraints based on the motor's free speed, but this will
	 * vary for every system, try tuning these.
	 */
	// set our starting position for the SingleJointedarm
	/*
	 * TrapezoidProfile States are basically just a position in rads with a velocity
	 * in Rad/s
	 * Here, we provide our starting position.
	 */
	private static TrapezoidProfile.State goal = new TrapezoidProfile.State(
			StateSpaceConstants.AlgaeArm.startingPosition, 0);
	// Create a Mechanism2d display of an SingleJointedArm with a fixed
	// SingleJointedArmTower and moving SingleJointedArm.
	/*
	 * Mechanism2d is really just an output of the robot, used to debug
	 * SingleJointedarm movement in simulation.
	 * the Mech2d itself is the "canvas" the mechanisms (like AlgaeArm) are
	 * put on. It will always be your chassis.
	 * A Root2d is the point at which the mechanism rotates, or starts at. Elevators
	 * are different, but here we
	 * simply get it's X and Y according to the robot, then make that the root.
	 * Finally, we make the Ligament itself, and append this to the root point,
	 * basically putting an object at
	 * an origin point RELATIVE to the robot
	 * It takes the current position of the SingleJointedarm, and is the only thing
	 * updated constantly because of that
	 */
	private final LoggedMechanism2d m_mech2d = new LoggedMechanism2d(
			DriveConstants.kChassisWidth, DriveConstants.kChassisLength);
	private final LoggedMechanismRoot2d m_SingleJointedarmPivot = m_mech2d.getRoot(
			"AlgaeArmPivot",
			StateSpaceConstants.AlgaeArm.physicalX,
			StateSpaceConstants.AlgaeArm.physicalY);
	private final LoggedMechanismLigament2d m_SingleJointedarm = m_SingleJointedarmPivot
			.append(new LoggedMechanismLigament2d("AlgaeArm",
					StateSpaceConstants.AlgaeArm.armLength,
					Units.radiansToDegrees(inputs.positionRad), 1,
					new Color8Bit(Color.kYellow)));
	@AutoLogOutput(key="AlgaeArm/ZeroedRads")
	private double zeroedRads = 0;
	public enum State {
		PERIODIC,
		ZEROING,
		CHARACTERIZATION
	}
	@AutoLogOutput
	public State currentState = State.PERIODIC;
	private ArmFeedforward armFeedforward = new ArmFeedforward(StateSpaceConstants.AlgaeArm.kS.get(), StateSpaceConstants.AlgaeArm.kG.get(), StateSpaceConstants.AlgaeArm.kV.get());
	private ProfiledPIDController pidController = new ProfiledPIDController(StateSpaceConstants.AlgaeArm.kP.get(), StateSpaceConstants.AlgaeArm.kI.get(),
	StateSpaceConstants.AlgaeArm.kD.get(), new TrapezoidProfile.Constraints(
		StateSpaceConstants.AlgaeArm.maxSpeed.get(), // placeholder
		StateSpaceConstants.AlgaeArm.maxAcceleration.get()));
	public AlgaeArm(AlgaeArmIO io, AlgaeArmEncoderIO encoderIO) {
		this.singleJointedArmIO = io;
		this.singleJointedArmEncoderIO = encoderIO;
		if (encoderIO != null) {
			this.singleJointedArmEncoderIO.setGearRatio(StateSpaceConstants.AlgaeArm.encoderGearing);
		}
		registerSelfCheckHardware();
		CommandScheduler.getInstance().unregisterSubsystem(this);// Let SuperStructure handle it.
	}

	public void reset(){
		if (currentState == State.ZEROING){
			currentState = State.PERIODIC; //go back to normal.
		}
		zeroedRads = inputs.positionRad;
	}
	public boolean getResetSwitchTriggered(){
		return inputs.resetSwitchTriggered;
	}
	@Override
	public void periodic() {
		long timestamp = System.currentTimeMillis();
		LoggableTunedNumber.ifChanged(hashCode(), () -> {
			armFeedforward = new ArmFeedforward(StateSpaceConstants.AlgaeArm.kS.get(), StateSpaceConstants.AlgaeArm.kG.get(), StateSpaceConstants.AlgaeArm.kV.get());
		}, StateSpaceConstants.AlgaeArm.kS, StateSpaceConstants.AlgaeArm.kG, StateSpaceConstants.AlgaeArm.kV);
		LoggableTunedNumber.ifChanged(hashCode(), () -> {
           pidController.setConstraints(new TrapezoidProfile.Constraints(StateSpaceConstants.AlgaeArm.maxSpeed.get(),
		   StateSpaceConstants.AlgaeArm.maxAcceleration.get()));
		}, StateSpaceConstants.AlgaeArm.maxAcceleration, StateSpaceConstants.AlgaeArm.maxSpeed);
		LoggableTunedNumber.ifChanged(hashCode(), () -> {
            singleJointedArmIO.setPID(StateSpaceConstants.AlgaeArm.kP.get(), StateSpaceConstants.AlgaeArm.kI.get(),
                    StateSpaceConstants.AlgaeArm.kD.get(),StateSpaceConstants.AlgaeArm.kS.get(), StateSpaceConstants.AlgaeArm.kG.get(), StateSpaceConstants.AlgaeArm.kV.get());
			pidController = new ProfiledPIDController(StateSpaceConstants.AlgaeArm.kP.get(), StateSpaceConstants.AlgaeArm.kI.get(),
			StateSpaceConstants.AlgaeArm.kD.get(), pidController.getConstraints());
        }, StateSpaceConstants.AlgaeArm.kP, StateSpaceConstants.AlgaeArm.kD, StateSpaceConstants.AlgaeArm.kI,StateSpaceConstants.AlgaeArm.kS, StateSpaceConstants.AlgaeArm.kG, StateSpaceConstants.AlgaeArm.kV);
		if (singleJointedArmEncoderIO != null) {
			singleJointedArmEncoderIO.updateInputs(singleJointedArmEncoderIOInputs);
			Logger.processInputs("AlgaeArm/ArmEncoder", singleJointedArmEncoderIOInputs);
			if (singleJointedArmEncoderIOInputs.encoderType != EncoderType.NO_ATTACHED_ENCODER) {
				// inputs.positionRad = singleJointedArmEncoderIOInputs.absolutePositionRadians;
				// inputs.velocityRadPerSec =
				// singleJointedArmEncoderIOInputs.angularVelocityRadPerSec;
				m_position = singleJointedArmEncoderIOInputs.absolutePositionRadians;
				m_velocity = singleJointedArmEncoderIOInputs.angularVelocityRadPerSec;
			}
			Logger.recordOutput("SystemStatus/Periodic/AlgaeArmEncoderMS",
					System.currentTimeMillis() - timestamp);
			timestamp = System.currentTimeMillis();
		} else {
			m_position = inputs.positionRad - zeroedRads; 
			m_velocity = inputs.velocityRadPerSec;
		}
		// Correct our Kalman filter's state vector estimate with encoder data
		// Update our LQR to generate new voltage commands and use the voltages to
		// predict the next
		// state with out Kalman filter.
		if (currentState == State.PERIODIC) {
			// Send the new calculated voltage to the motors.
			TrapezoidProfile.State state = pidController.getSetpoint();
			double ff = armFeedforward.calculate(state.position+1.7, state.velocity);
			double volts = pidController.calculate(m_position, goal.position);
			if (goal.position == holdAngle.get()){
				if (volts > holdVolt.get() && volts < 0){
					volts = holdVolt.get();
				}else if (state.position > holdAngle.get()){
					if (!inputs.resetSwitchTriggered)
						volts = holdVolt.get();
				}
			}
			singleJointedArmIO.setVoltage(volts + ff);
			Logger.recordOutput("AlgaeArm/wantedVolts", volts);
			Logger.recordOutput("AlgaeArm/wantedFF", ff);
		}else if (currentState == State.ZEROING){
			singleJointedArmIO.setVoltage(zeroVolt.get());
			Logger.recordOutput("AlgaeArm/wantedVolts", zeroVolt.get());
		}
		m_SingleJointedarm.setAngle(Units.radiansToDegrees(m_position));
		Logger.recordOutput("AlgaeArm/AlgaeArmMechanism", m_mech2d);
		Logger.recordOutput("SystemStatus/Periodic/AlgaeArmProcessMS", System.currentTimeMillis() - timestamp);
		timestamp = System.currentTimeMillis();
		singleJointedArmIO.updateInputs(inputs);
		Logger.processInputs("AlgaeArm", inputs);
		
		Logger.recordOutput("SystemStatus/Periodic/AlgaeArmInputsMS", System.currentTimeMillis() - timestamp);
		Logger.recordOutput("AlgaeArm/currentAngleRads", m_position);
		Logger.recordOutput("AlgaeArm/currentVel", m_velocity);
		Logger.recordOutput("AlgaeArm/currentSetpointAngleRads",goal.position);
		Logger.recordOutput("AlgaeArm/currentSetpointVel",goal.velocity);

	}

	/** Run open loop at the specified voltage. */
	public void runVolts(double volts) {
		currentState = State.CHARACTERIZATION;
		singleJointedArmIO.setVoltage(volts);
	}

	/*
	 * Create a state that is the base position
	 */
	public TrapezoidProfile.State startingState() {
		return new TrapezoidProfile.State(
				StateSpaceConstants.AlgaeArm.startingPosition, 0);
	}
	public TrapezoidProfile.State holdingState(){
		return new TrapezoidProfile.State(holdAngle.get(),0);
	}
	/*
	 * Create a state that is the MAXIMUM position
	 */
	public TrapezoidProfile.State maxState() {
		return new TrapezoidProfile.State(
				StateSpaceConstants.AlgaeArm.maxPosition, 0);
	}

	/**
	 * For cleanliness of code, create State is in AlgaeArm, called
	 * everywhere else.
	 * 
	 * @param angle IN RADS
	 * @return state, pass through to deployArm.
	 */
	public TrapezoidProfile.State createState(double angle) {
		return new TrapezoidProfile.State(angle, 0);
	}

	// Also overload the function to accept both angle in RADS and rad/s
	/**
	 * @param position in RADIANS
	 * @param velocity in RADIANS/SECOND
	 * @return state, pass through to deployArm.
	 */
	public TrapezoidProfile.State createState(double position, double velocity) {
		return new TrapezoidProfile.State(position, velocity);
	}

	/**
	 * Checks if close to state, with less than specified degrees
	 * 
	 * @param degrees error in degrees
	 * @return true if at state
	 */
	public boolean isAtState(double degrees) {
		if (Math.abs(getError()) < Units.degreesToRadians(degrees)) {
			return true;
		}
		return false;
	}

	/** Run closed loop to the specified state. */
	public void setGoal(TrapezoidProfile.State state) {
		//currentState = State.PERIODIC;
		goal = limitState(state);
		// Log arm setpoint
		Logger.recordOutput("AlgaeArm/SetStatePosition", state.position);
		Logger.recordOutput("AlgaeArm/SetStateVelocity", state.velocity);
	}
	public void requestZero(){
		currentState = State.ZEROING;
	}
	/**
	 * @return error in radians
	 */
	public double getError() {
		return getDistance() - goal.position;
	}

	public TrapezoidProfile.State limitState(TrapezoidProfile.State state) {
		if (state.position < startingState().position) {
			return startingState();
		} else if (state.position > maxState().position) {
			return maxState();
		}
		return state;
	}

	/** Stops the arm. */
	public void stop() {
		singleJointedArmIO.stop();
	}

	public double getDistance() {
		return m_position; //no statae space
	}

	private double getRawPosition() {
		return m_position;
	}

	public double getSetpoint() {
		return goal.position;
	}

	public double getVelocity() {
		return m_velocity;
	}

	public double getCharacterizationVelocity() {
		return m_velocity;
	}

	public boolean isCharacterizationInLimit() {
		return withinLimits(SysIdRoutine.Direction.kForward).getAsBoolean();
	}

	public void endCharacterization() {
		singleJointedArmIO.stop();
		currentState = State.PERIODIC;
	}

	/**
	 * Given a direction, is the SingleJointedarm currently within LIMITS
	 * 
	 * @param direction travelling
	 * @return true or false SUPPLIER
	 */
	public BooleanSupplier withinLimits(SysIdRoutine.Direction direction) {
		BooleanSupplier returnVal;
		if (direction.toString() == "kReverse") {
			if (getRawPosition() <= StateSpaceConstants.AlgaeArm.startingPosition - .1) {
				returnVal = () -> true;
				return returnVal;
			}
		}
		// second set of conditionals (below) checks to see if the SingleJointedarm is
		// within the hard limits, and stops it if it is
		if (direction.toString() == "kForward") {
			if (getRawPosition() >= StateSpaceConstants.AlgaeArm.maxPosition) {
				returnVal = () -> true;
				return returnVal;
			}
		}
		// otherwise, we're in bounds!
		returnVal = () -> false;
		return returnVal;
	}

	private void registerSelfCheckHardware() {
		super.registerAllHardware(singleJointedArmIO.getSelfCheckingHardware());
	}

	@Override
	public List<ParentDevice> getOrchestraDevices() {
		List<ParentDevice> orchestra = new ArrayList<>();
		List<SelfChecking> driveHardware = singleJointedArmIO.getSelfCheckingHardware();
		for (SelfChecking motor : driveHardware) {
			if (motor.getHardware() instanceof TalonFX) {
				orchestra.add((TalonFX) motor.getHardware());
			}
		}
		return orchestra;
	}

	@Override
	public HashMap<String, Double> getTemps() {
		HashMap<String, Double> tempMap = new HashMap<>();
		tempMap.put("AlgaeArmTemp", inputs.armTemp);
		return tempMap;
	}

	@Override
	public double getCurrent() {
		return inputs.currentAmps[0];
	}

	@Override
	protected Command systemCheckCommand() {
		return Commands.deadline(Commands.sequence(
				run(() -> setGoal(createState(Units.degreesToRadians(45))))
						.withTimeout(2.0),
				runOnce(() -> {
					System.out.println(getError());
					if (Math.abs(getError()) > Units.degreesToRadians(5)) {
						addFault(
								"[System Check] Arm angle off more than 5 degrees. Set 45, got "
										+ Units.radiansToDegrees(getDistance()),
								false, true);
					}
				}), run(() -> setGoal(createState(Units.degreesToRadians(0))))
						.withTimeout(2.0),
				runOnce(() -> {
					if (getError() > Units.degreesToRadians(5)) {
						addFault(
								"[System Check] Arm angle off more than 5 degrees. Set 0, got "
										+ Units.radiansToDegrees(getDistance()),
								false, true);
					}
				})).until(() -> !getFaults().isEmpty()),RobotContainer.superStructure.setGoalCommand(frc.robot.subsystems.SuperStructure.Goal.TUNING_CHECKING));
	}

	@Override
	public void setCurrentLimit(int amps) {
		singleJointedArmIO.setCurrentLimit(amps);
	}
}
