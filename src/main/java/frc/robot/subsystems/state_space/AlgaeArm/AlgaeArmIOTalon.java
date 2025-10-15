package frc.robot.subsystems.state_space.AlgaeArm;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.Executor;
import java.util.concurrent.Executors;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;


import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DigitalInput;
import frc.robot.utils.selfCheck.SelfChecking;
import frc.robot.utils.selfCheck.drive.SelfCheckingTalonFX;
import frc.robot.utils.state_space.StateSpaceConstants;

public class AlgaeArmIOTalon implements AlgaeArmIO {
	private TalonFX arm;
	private final StatusSignal<Angle> armPosition;
	private final StatusSignal<AngularVelocity> armVelocity;
	private final StatusSignal<Voltage> armAppliedVolts;
	private final StatusSignal<Current> armCurrent;
	private final StatusSignal<Temperature> armTemp;
	private final DigitalInput limitBackSwitch;
	private static final Executor currentExecutor = Executors
			.newFixedThreadPool(1);
	private final TalonFXConfiguration config = new TalonFXConfiguration();
private final PositionTorqueCurrentFOC positionTorqueCurrentRequest = new PositionTorqueCurrentFOC(0.0);
private final VoltageOut voltageOut = new VoltageOut(0.0).withEnableFOC(true);
	public AlgaeArmIOTalon() {
		arm = new TalonFX(StateSpaceConstants.AlgaeArm.kMotorID, StateSpaceConstants.AlgaeArm.CANBus);
		limitBackSwitch = new DigitalInput(2);
		config.Slot0 = new Slot0Configs().withKP(StateSpaceConstants.AlgaeArm.kP.get())
        .withKI(StateSpaceConstants.AlgaeArm.kI.get()).withKD(StateSpaceConstants.AlgaeArm.kD.get());
    config.Feedback.SensorToMechanismRatio = StateSpaceConstants.AlgaeArm.armGearing;
    config.TorqueCurrent.PeakForwardTorqueCurrent = StateSpaceConstants.AlgaeArm.currentLimit;
    config.TorqueCurrent.PeakReverseTorqueCurrent = -StateSpaceConstants.AlgaeArm.currentLimit;
    config.CurrentLimits.StatorCurrentLimit = StateSpaceConstants.AlgaeArm.currentLimit;
    config.CurrentLimits.StatorCurrentLimitEnable = false;
	config.CurrentLimits.SupplyCurrentLimitEnable = false;
		config.MotorOutput.NeutralMode = StateSpaceConstants.AlgaeArm.isBrake
				? NeutralModeValue.Brake
				: NeutralModeValue.Coast;
		config.MotorOutput.Inverted = StateSpaceConstants.AlgaeArm.inverted
				? InvertedValue.CounterClockwise_Positive
				: InvertedValue.Clockwise_Positive;
		arm.getConfigurator().apply(config);
		armPosition = arm.getPosition();
		armVelocity = arm.getVelocity();
		armAppliedVolts = arm.getMotorVoltage();
		armCurrent = arm.getSupplyCurrent();
		armTemp = arm.getDeviceTemp();
		BaseStatusSignal.setUpdateFrequencyForAll(50.0, armPosition, armVelocity,
				armAppliedVolts, armCurrent, armTemp);
		arm.optimizeBusUtilization();
	}

	@Override
	public void updateInputs(AlgaeArmIOInputs inputs) {
		BaseStatusSignal.refreshAll(armPosition, armVelocity, armAppliedVolts,
				armCurrent, armTemp);
		inputs.appliedVolts = armAppliedVolts.getValueAsDouble();
		inputs.armTemp = armTemp.getValueAsDouble();
		inputs.positionRad = armPosition.getValueAsDouble();
		inputs.velocityRadPerSec = Units.rotationsToRadians(armVelocity.getValueAsDouble());
		inputs.resetSwitchTriggered = !limitBackSwitch.get();
		inputs.currentAmps = new double[] { armCurrent.getValueAsDouble()
		};
	}

	@Override
	public void setVoltage(double volts) { arm.setControl(voltageOut.withOutput(volts));}
	@Override
	public void setPosition(double positionRad) {
	  arm.setControl(
		  positionTorqueCurrentRequest
			  .withPosition(Units.radiansToRotations(positionRad)));
	}
	@Override
  public void setPID(double kP, double kI, double kD, double kS, double kG, double kV) {
    config.Slot0.kP = kP;
    config.Slot0.kI = kI;
    config.Slot0.kD = kD;
	config.Slot0.kV = kV;
	config.Slot0.kS = kS;
	config.Slot0.kG = kG;
	config.Slot0.GravityType = GravityTypeValue.Elevator_Static;
	arm.getConfigurator().apply(config);
  }
  @Override
  public void reset(double radians){
	//System.out.println("Resetting to " + radians);
	arm.setPosition(Units.radiansToRotations(radians));
  }
	@Override
	public void setCurrentLimit(int amps) {
		currentExecutor.execute(() -> {
			synchronized (config) {
				config.CurrentLimits.StatorCurrentLimit = amps;
				arm.getConfigurator().apply(config, .25);
			}
		});
	}

	@Override
	/** Stop the arm by telling it to go to its same position with 0 speed. */
	public void stop() {
		setVoltage(0);
	}

	@Override
	public List<SelfChecking> getSelfCheckingHardware() {
		List<SelfChecking> hardware = new ArrayList<SelfChecking>();
		hardware.add(new SelfCheckingTalonFX("SingleArm", arm));
		return hardware;
	}
}