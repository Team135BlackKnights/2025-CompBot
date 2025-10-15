package frc.robot.subsystems.simpleMechanisms.slamElevator.ExampleClimber;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.TuningConstants;
import frc.robot.subsystems.simpleMechanisms.slamElevator.GenericSlamElevator;
import frc.robot.utils.LoggableTunedNumber;

public class LeadscrewClimber extends GenericSlamElevator<LeadscrewClimber.Goal> {

    public enum Goal implements GenericSlamElevator.SlamElevatorGoal {
        STOP(new LoggableTunedNumber("LeadscrewClimber/StopCurrent", 0.0, TuningConstants.isTuningClimber), false, SlamElevatorState.IDLING,true),
        RETRACT(
                new LoggableTunedNumber("LeadscrewClimber/RetractingCurrent", 999.0,TuningConstants.isTuningClimber),
                false,
                SlamElevatorState.RETRACTING,true),
        EXTEND(
                new LoggableTunedNumber("LeadscrewClimber/ExtendingCurrent", -999.0, TuningConstants.isTuningClimber),
                false,
                SlamElevatorState.EXTENDING,true);

        private final DoubleSupplier slammingCurrent;
        private final boolean stopAtGoal;
        private final SlamElevatorState state;
        private final boolean isNonSensing;
        Goal(LoggableTunedNumber slammingCurrent, boolean stopAtGoal, SlamElevatorState state, boolean isNonSensing) {
            this.slammingCurrent = slammingCurrent::get;
            this.stopAtGoal = stopAtGoal;
            this.state = state;
            this.isNonSensing = isNonSensing;
        }
        @Override
        public boolean isNonSensing(){
            return isNonSensing;
        }
        @Override
        public DoubleSupplier getSlammingCurrent() {
            return slammingCurrent;
        }

        @Override
        public boolean isStopAtGoal() {
            return stopAtGoal;
        }

        @Override
        public SlamElevatorState getState() {
            return state;
        }
    }

    private Goal goal = Goal.STOP;
    public Goal getGoal() {
        return goal;
    }
    public Command setGoal(Goal goal){
        return startEnd(() -> this.goal = goal, () -> this.goal = Goal.STOP)
        .withName("LeadscrewClimber " + goal);
        }
    public LeadscrewClimber(LeadscrewClimberIO io) {
        super("LeadscrewClimber", io, 1.5);
    }

    @Override
    /**
     * A command which sets to idle, ejects, and then sets to idle again.
     */
    protected Command systemCheckCommand() {
        return Commands.sequence(
                Commands.runOnce(() -> goal = Goal.STOP),
                Commands.run(() -> goal = Goal.EXTEND).withTimeout(5),
                Commands.runOnce(() -> {
                    if (!extended()) {
                        addFault(
                                "[System Check] " + getName() + " failed to extend fully",
                                false, true);
                    }
                }),
                //go back down
                Commands.run(() -> goal = Goal.RETRACT).withTimeout(5),
                Commands.runOnce(() -> {
                    if (!retracted()) {
                        addFault(
                                "[System Check] " + getName() + " failed to retract fully",
                                false, true);
                    }
                }),
                Commands.runOnce(() -> goal = Goal.RETRACT));
    }
}