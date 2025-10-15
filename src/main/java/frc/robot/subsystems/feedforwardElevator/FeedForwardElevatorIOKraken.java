package frc.robot.subsystems.feedforwardElevator;


import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.Executor;
import java.util.concurrent.Executors;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.controls.Follower;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.utils.selfCheck.SelfChecking;
import frc.robot.utils.selfCheck.drive.SelfCheckingTalonFX;
import frc.robot.utils.state_space.StateSpaceConstants;

public class FeedForwardElevatorIOKraken implements FeedForwardElevatorIO {
    //Both left and right elevators move the same amount, so left is set to follow right while being inversed.
	private double appliedVolts = 0.0;
	private final TalonFX elevatorLeft;
    private final TalonFX elevatorRight;
	private final StatusSignal<Angle> elevatorPosition;
	private final StatusSignal<AngularVelocity> elevatorVelocity;
	private final StatusSignal<Voltage> elevatorAppliedVolts;
	private final StatusSignal<Current> elevatorCurrent;
	private final StatusSignal<Temperature> elevatorLeftTemp;
	private final StatusSignal<Temperature> elevatorRightTemp;
	private static final Executor currentExecutor = Executors
			.newFixedThreadPool(1);
	private final TalonFXConfiguration config = new TalonFXConfiguration();

	public FeedForwardElevatorIOKraken(){
		elevatorLeft = new TalonFX(StateSpaceConstants.Elevator.kMotorLeftID, StateSpaceConstants.Elevator.CANBus);
        elevatorRight = new TalonFX(StateSpaceConstants.Elevator.kMotorRightID, StateSpaceConstants.Elevator.CANBus);
		config.CurrentLimits.StatorCurrentLimit = StateSpaceConstants.Elevator.currentLimit;
		config.CurrentLimits.StatorCurrentLimitEnable = true;
		config.MotorOutput.NeutralMode = StateSpaceConstants.Elevator.isBrake
			? NeutralModeValue.Brake
			: NeutralModeValue.Coast;
        config.MotorOutput.Inverted = StateSpaceConstants.Elevator.leftInverted
			? InvertedValue.CounterClockwise_Positive
			: InvertedValue.Clockwise_Positive;
		config.Feedback.SensorToMechanismRatio = StateSpaceConstants.Elevator.elevatorGearing;
        elevatorLeft.getConfigurator().apply(config);
        config.MotorOutput.Inverted = StateSpaceConstants.Elevator.rightInverted
        ? InvertedValue.CounterClockwise_Positive
        : InvertedValue.Clockwise_Positive;
        elevatorRight.getConfigurator().apply(config);
    	elevatorRight.setControl(new Follower(StateSpaceConstants.Elevator.kMotorLeftID, true));
        elevatorPosition = elevatorLeft.getPosition();
        elevatorVelocity = elevatorLeft.getVelocity();
        elevatorAppliedVolts = elevatorLeft.getMotorVoltage();
        elevatorCurrent = elevatorLeft.getSupplyCurrent();
        elevatorLeftTemp = elevatorLeft.getDeviceTemp();
		elevatorRightTemp = elevatorRight.getDeviceTemp();

	}

	@Override
	public void updateInputs(FeedForwardElevatorIOInputs inputs) {
		BaseStatusSignal.refreshAll(elevatorPosition, elevatorVelocity,
				elevatorAppliedVolts, elevatorCurrent, elevatorLeftTemp);
		elevatorLeft.setVoltage(appliedVolts);
		inputs.appliedVolts = appliedVolts;
		inputs.leftElevatorTemp = elevatorLeftTemp.getValueAsDouble();
		inputs.rightElevatorTemp = elevatorRightTemp.getValueAsDouble();
		inputs.positionMeters = 0;//elevatorPosition.getValueAsDouble() *Units.inchesToMeters(.25) *  *  //Rotation of sprocket * .25 * 22
		inputs.velocityMetersPerSec = Units
				.rotationsToRadians(elevatorVelocity.getValueAsDouble()
						/ StateSpaceConstants.Elevator.elevatorGearing);
		inputs.currentAmps = new double[] { elevatorCurrent.getValueAsDouble(),
				elevatorCurrent.getValueAsDouble()
		};
	}

	@Override
	public void setVoltage(double volts) { appliedVolts = volts; }

	@Override
	public void setCurrentLimit(int amps) {
		currentExecutor.execute(() -> {
			synchronized (config) {
				config.CurrentLimits.StatorCurrentLimit = amps;
				elevatorLeft.getConfigurator().apply(config, .25);
                elevatorRight.getConfigurator().apply(config, .25);
			}
		});
	}

	@Override
	/**
	 * Stop the elevator by telling it to go to its same position with 0 speed.
	 */
	public void stop() { setVoltage(0); }

	@Override
	public List<SelfChecking> getSelfCheckingHardware() {
		List<SelfChecking> hardware = new ArrayList<SelfChecking>();
		hardware.add(new SelfCheckingTalonFX("LeftElevator", elevatorLeft));
        hardware.add(new SelfCheckingTalonFX("RightElevator", elevatorLeft));
		return hardware;
	}
}