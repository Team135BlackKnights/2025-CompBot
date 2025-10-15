package frc.robot.subsystems.feedforwardElevator;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;

import au.grapplerobotics.interfaces.LaserCanInterface.RegionOfInterest;
import au.grapplerobotics.interfaces.LaserCanInterface.TimingBudget;
import frc.robot.Constants.Mode;
import frc.robot.RobotContainer;
import frc.robot.Constants;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.MedianFilter;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import frc.robot.subsystems.SubsystemChecker;
import frc.robot.subsystems.SuperStructure.Goal;
import frc.robot.subsystems.dynamicElevator.DynamicElevator.ElevatorGoalState;
import frc.robot.utils.LoggableTunedNumber;
import frc.robot.utils.drive.DriveConstants;
import frc.robot.utils.selfCheck.SelfChecking;
import frc.robot.utils.state_space.StateSpaceConstants;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.utils.drive.Sensors.DistanceSensorIO;
import frc.robot.utils.drive.Sensors.DistanceSensorIOInputsAutoLogged;
import frc.robot.utils.maths.CommonMath;
import edu.wpi.first.wpilibj2.command.Commands;
@Deprecated
public class FeedForwardElevatorS extends SubsystemChecker {
  
  private TrapezoidProfile.State goalState = new TrapezoidProfile.State(StateSpaceConstants.Elevator.elevatorMinHeight,
      0);
  private final FeedForwardElevatorIOInputsAutoLogged inputs = new FeedForwardElevatorIOInputsAutoLogged();
  private final FeedForwardElevatorIO elevatorIO;
  private final DistanceSensorIO distanceSensorIO;
  private final DistanceSensorIOInputsAutoLogged distanceSensorInputs = new DistanceSensorIOInputsAutoLogged();
  /*
   * private ExponentialProfile m_profile = new ExponentialProfile(
   * ExponentialProfile.Constraints.fromCharacteristics(
   * StateSpaceConstants.Elevator.maxVoltage.get(),
   * StateSpaceConstants.Elevator.kV.get(),
   * StateSpaceConstants.Elevator.kS.get()));
   */
  private MedianFilter filter = new MedianFilter(20); // 20 samples
  // Standard classes for controlling our elevator
  private ProfiledPIDController m_pidController;
  private double estimatedPosition = StateSpaceConstants.Elevator.elevatorMinHeight;
  ElevatorFeedforward m_feedforward = new ElevatorFeedforward(
      StateSpaceConstants.Elevator.kS.get(),
      StateSpaceConstants.Elevator.kG.get(),
      StateSpaceConstants.Elevator.kV.get(),
      StateSpaceConstants.Elevator.kA.get());

  // Simulation classes help us simulate what's going on, including gravity.

  // Create a Mechanism2d visualization of the elevator
  private final LoggedMechanism2d m_mech2d = new LoggedMechanism2d(DriveConstants.kChassisWidth,
      DriveConstants.kChassisLength);
  private final LoggedMechanismRoot2d m_mech2dRoot = m_mech2d.getRoot("Elevator Root",
      StateSpaceConstants.Elevator.physicalX,
      StateSpaceConstants.Elevator.physicalY);
  private double m_position = StateSpaceConstants.Elevator.elevatorMinHeight, m_velocity = 0;
  private final LoggedMechanismLigament2d m_elevatorMech2d = m_mech2dRoot.append(
      new LoggedMechanismLigament2d("Elevator", estimatedPosition, 90));
  @AutoLogOutput
  public boolean tuning = false;

  /** Subsystem constructor. */
  public FeedForwardElevatorS(FeedForwardElevatorIO elevatorIO, DistanceSensorIO distanceIO) {
    this.distanceSensorIO = distanceIO;
    this.elevatorIO = elevatorIO;
    this.m_pidController = new ProfiledPIDController(StateSpaceConstants.Elevator.kP.get(),
        StateSpaceConstants.Elevator.kI.get(), StateSpaceConstants.Elevator.kD.get(), null);
    registerSelfCheckHardware();
    CommandScheduler.getInstance().unregisterSubsystem(this);// Let SuperStructure handle it.
  }

  private void registerSelfCheckHardware() {
    super.registerAllHardware(elevatorIO.getSelfCheckingHardware());
    if (Constants.currentMode == Mode.REAL) {
      super.registerAllHardware(distanceSensorIO.getSelfCheckingHardware());
    }
  }

  /**
   * Run control loop to reach and maintain goal.
   * We probably should not be using this, use the enum instead
   */
  public void reachGoal(double goal) {
    tuning = false;
    this.goalState = constrainGoal(goal);
  }

  public TrapezoidProfile.State constrainGoal(double goal) {
    if (goal < StateSpaceConstants.Elevator.elevatorMinHeight) {
      return new TrapezoidProfile.State(StateSpaceConstants.Elevator.elevatorMinHeight, 0);
    } else if (goal > StateSpaceConstants.Elevator.elevatorMaxHeight) {
      return new TrapezoidProfile.State(StateSpaceConstants.Elevator.elevatorMaxHeight, 0);
    } else {
      return new TrapezoidProfile.State(goal, 0);
    }
  }

  public boolean isCharacterizationInLimit() {
    if (estimatedPosition < StateSpaceConstants.Elevator.elevatorMinHeight - .05) {
      return true;
    }
    if (estimatedPosition > StateSpaceConstants.Elevator.elevatorMaxHeight + .05) {
      return true;
    }
    return false;
  }

  /** Stop the control loop and motor output. */
  public void stop() {
    elevatorIO.stop();
  }

  /** Reset Exponential profile to begin from current position on enable. */
  public void reset() {
    goalState = new TrapezoidProfile.State(estimatedPosition, inputs.velocityMetersPerSec);
  }

  public List<ParentDevice> getOrchestraDevices() {
    List<ParentDevice> orchestra = new ArrayList<>();
    List<SelfChecking> driveHardware = elevatorIO.getSelfCheckingHardware();
    for (SelfChecking motor : driveHardware) {
      if (motor.getHardware() instanceof TalonFX) {
        orchestra.add((TalonFX) motor.getHardware());
      }
    }
    return orchestra;
  }

  public void setGoal(ElevatorGoalState state) {
    reachGoal(state.getValue());
  }

  @Override
  public void periodic() {
    LoggableTunedNumber.ifChanged(hashCode(), () -> {
      m_feedforward = new ElevatorFeedforward(
          StateSpaceConstants.Elevator.kS.get(),
          StateSpaceConstants.Elevator.kG.get(),
          StateSpaceConstants.Elevator.kV.get(),
          StateSpaceConstants.Elevator.kA.get());
    }, StateSpaceConstants.Elevator.kS, StateSpaceConstants.Elevator.kV, StateSpaceConstants.Elevator.kA,
        StateSpaceConstants.Elevator.kG);
    LoggableTunedNumber.ifChanged(hashCode(), () -> {
      RegionOfInterest ROI = new RegionOfInterest((int)StateSpaceConstants.Elevator.distanceX.get(), (int)StateSpaceConstants.Elevator.distanceY.get(), (int)StateSpaceConstants.Elevator.widthX.get(), (int)StateSpaceConstants.Elevator.widthY.get());
      distanceSensorIO.setRegionOfInterest(ROI);
    },StateSpaceConstants.Elevator.distanceX,StateSpaceConstants.Elevator.distanceY,StateSpaceConstants.Elevator.widthX,StateSpaceConstants.Elevator.widthY);
    LoggableTunedNumber.ifChanged(hashCode(), () -> {
      switch ((int)StateSpaceConstants.Elevator.timingBudget.get()){
        case 0:
        distanceSensorIO.setTimingBudget(TimingBudget.TIMING_BUDGET_20MS);
        break;
        case 1:
        distanceSensorIO.setTimingBudget(TimingBudget.TIMING_BUDGET_33MS);
        break;
        case 2:
        distanceSensorIO.setTimingBudget(TimingBudget.TIMING_BUDGET_50MS);
        break;
        case 3:
        distanceSensorIO.setTimingBudget(TimingBudget.TIMING_BUDGET_100MS);
        break;
      }

    }, StateSpaceConstants.Elevator.timingBudget);
    LoggableTunedNumber.ifChanged(hashCode(), () -> {
      m_pidController = new ProfiledPIDController(StateSpaceConstants.Elevator.kP.get(),
          StateSpaceConstants.Elevator.kI.get(), StateSpaceConstants.Elevator.kD.get(),
          new TrapezoidProfile.Constraints(StateSpaceConstants.Elevator.maxVelocity.get(),StateSpaceConstants.Elevator.maxAccel.get()));

    }, StateSpaceConstants.Elevator.kP, StateSpaceConstants.Elevator.kI, StateSpaceConstants.Elevator.kD,
        StateSpaceConstants.Elevator.maxVelocity, StateSpaceConstants.Elevator.maxAccel);
    if (distanceSensorIO != null) {
      if (Constants.currentMode == Mode.SIM) {
        distanceSensorIO.setDistance((int) ((CommonMath.generateRandomNormal(inputs.positionMeters,
            StateSpaceConstants.Elevator.distanceSensorStdDev) - StateSpaceConstants.Elevator.distanceSensorFromValue)
            * 1000));
      }
      distanceSensorIO.updateInputs(distanceSensorInputs);
      Logger.recordOutput("FeedForwardElevatorS/DistanceRaw",  distanceSensorInputs.distanceMeters + StateSpaceConstants.Elevator.distanceSensorFromValue);
      m_position = distanceSensorInputs.distanceMeters + StateSpaceConstants.Elevator.distanceSensorFromValue;

      m_velocity = inputs.velocityMetersPerSec; // using motor
    } else {
      m_position = inputs.positionMeters;
      m_velocity = inputs.velocityMetersPerSec;
    }
    estimatedPosition = filter.calculate(m_position);
    m_elevatorMech2d.setLength(estimatedPosition);
    m_pidController.setGoal(goalState);
    // With the setpoint value we run PID control like normal
    double pidOutput = m_pidController.calculate(estimatedPosition);
    double feedforwardOutput = m_feedforward.calculate(m_pidController.getSetpoint().velocity);
    double wantedVolts = pidOutput + feedforwardOutput;
    if (Math.abs(estimatedPosition - StateSpaceConstants.Elevator.elevatorMinHeight) < 0.1) {
      wantedVolts = MathUtil.clamp(wantedVolts, -1, 12.5);
    }else{
      wantedVolts = MathUtil.clamp(wantedVolts, -12.5, 12.5);
    }
    if (!tuning) {
      elevatorIO.setVoltage(wantedVolts);
    }
    elevatorIO.updateInputs(inputs);
    Logger.recordOutput("FeedForwardElevatorS/FeedForwardElevatorMech2d", m_mech2d);
    Logger.recordOutput("FeedForwardElevatorS/FeedForwardValue", feedforwardOutput);
    Logger.recordOutput("FeedForwardElevatorS/WantedPos", m_pidController.getGoal().position);
    Logger.recordOutput("FeedForwardElevatorS/WantedSpeed",m_pidController.getGoal().velocity);
    Logger.recordOutput("FeedForwardElevatorS/CurrentPos", estimatedPosition);
    Logger.recordOutput("FeedForwardElevatorS/PIDValue", pidOutput);
    Logger.recordOutput("FeedForwardElevatorS/Error", m_pidController.getPositionError());
    Logger.processInputs("FeedForwardElevatorS", inputs);
  }

  public double getError() {
    return m_pidController.getPositionError();
  }

  public void endCharacterization() {
    elevatorIO.stop();
    tuning = false;
  }

  /**
   * Returns true if the current position is within it's goal by X meters
   * 
   * @param errorMeters
   */
  public boolean atGoal(double errorMeters) {
    return Math.abs(m_position - goalState.position) < errorMeters;
  }

  @Override
  public double getCurrent() {
    return inputs.currentAmps[0];
  }

  @Override
  public HashMap<String, Double> getTemps() {
    HashMap<String, Double> temps = new HashMap<>();
    temps.put("ElevatorLeft", inputs.leftElevatorTemp);
    temps.put("ElevatorRight",inputs.rightElevatorTemp);
    return temps;
  }

  @Override
  public void setCurrentLimit(int amps) {
    elevatorIO.setCurrentLimit(amps);
  }

  public void runVolts(double volts) {
    tuning = true;
    elevatorIO.setVoltage(volts);
  }

  public double getDistance() {
    return estimatedPosition;
  }

  public double getCharacterizationVelocity() {
    return m_velocity;
  }

  @Override
  protected Command systemCheckCommand() {
    return Commands.deadline(Commands
        .sequence(run(() -> setGoal(ElevatorGoalState.ONE_METER)).withTimeout(1.5), runOnce(() -> {
          if (getError() > StateSpaceConstants.Elevator.elevatorSelfCheckMarginOfError) {
            addFault(
                "[System Check] Elevator did not reach position on time. Set one meter at "
                    + Double.toString(ElevatorGoalState.ONE_METER.getValue()) + " meters, got "
                    + Double.toString(inputs.positionMeters),
                false, true);
          }
        }), run(() -> setGoal(ElevatorGoalState.L3)).withTimeout(1.5), runOnce(() -> {
          if (getError() > StateSpaceConstants.Elevator.elevatorSelfCheckMarginOfError) {
            addFault(
                "[System Check] Elevator did not reach position on time. Set L3 level at "
                    + Double.toString(ElevatorGoalState.L3.getValue()) + " meters, got "
                    + Double.toString(inputs.positionMeters),
                false, true);
          }
        })).until(() -> !getFaults().isEmpty())
        .andThen(runOnce(() -> setGoal(ElevatorGoalState.L1_L2_GROUND))),RobotContainer.superStructure.setGoalCommand(Goal.TUNING_CHECKING));
  }

}