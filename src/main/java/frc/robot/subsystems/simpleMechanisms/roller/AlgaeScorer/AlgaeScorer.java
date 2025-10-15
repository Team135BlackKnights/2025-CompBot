package frc.robot.subsystems.simpleMechanisms.roller.AlgaeScorer;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import lombok.Getter;
import lombok.RequiredArgsConstructor;
import lombok.Setter;
import frc.robot.utils.LoggableTunedNumber;
import frc.robot.RobotContainer;
import frc.robot.Constants.TuningConstants;
import frc.robot.subsystems.simpleMechanisms.roller.GenericRollerSystem;
@Setter
@Getter
public class AlgaeScorer extends GenericRollerSystem<AlgaeScorer.Goal> {
    @RequiredArgsConstructor
    @Getter
    public enum Goal implements GenericRollerSystem.RollGoalSupplier {
        IDLING(() -> 0),
        INTAKING(new LoggableTunedNumber("Algae/IntakingVoltage", -12.0,TuningConstants.isTuningAlgaeScorer) ),
        EJECTING(new LoggableTunedNumber("Algae/EjectingVoltage", 12.0,TuningConstants.isTuningAlgaeScorer)),
        HOLDING(new LoggableTunedNumber("Algae/HoldingAmperage",-15.0,TuningConstants.isTuningAlgaeScorer), () -> false);

         private final DoubleSupplier valueSupplier;
        private final BooleanSupplier isVoltageSupplier;

        Goal(DoubleSupplier valueSupplier) {
            this.valueSupplier = valueSupplier;
            this.isVoltageSupplier = () -> true;
        }

        Goal(LoggableTunedNumber valueSupplier) {
            this.valueSupplier = valueSupplier::get;
            this.isVoltageSupplier = () -> true;
        }

        Goal(LoggableTunedNumber valueSupplier, BooleanSupplier isVoltageSupplier) {
            this.valueSupplier = valueSupplier::get;
            this.isVoltageSupplier = isVoltageSupplier::getAsBoolean;
        }
    }

    private Goal goal = Goal.IDLING;

    public AlgaeScorer(AlgaeIO io) {
        super("Algae", io);
    }
    @Override
    /**
     * A command which sets to idle, ejects, and then sets to idle again.
     */
    protected Command systemCheckCommand() {
        return Commands.deadline(Commands.sequence(
                Commands.runOnce(() -> goal = Goal.IDLING),
                Commands.run(() -> goal = Goal.EJECTING).withTimeout(1),
                Commands.runOnce(() -> {
                    if (Math.abs(getAppliedVolts() - Goal.EJECTING.valueSupplier.getAsDouble()) > .5) {
                        addFault(
                                "[System Check] Ejecting voltage not reached for subsystem:"
                                        + getName(),
                                false, true);
                    }
                }),
                Commands.run(() -> goal = Goal.HOLDING).withTimeout(1),
                Commands.runOnce(() -> {
                    if (Math.abs(getCurrent() - Goal.HOLDING.valueSupplier.getAsDouble()) > .5) {
                        addFault(
                                "[System Check] Holding current not reached for subsystem:"
                                        + getName(),
                                false, true);
                    }
                }),
                Commands.runOnce(() -> goal = Goal.IDLING)),RobotContainer.superStructure.setGoalCommand(frc.robot.subsystems.SuperStructure.Goal.TUNING_CHECKING));
    }
}