package frc.robot.subsystems.simpleMechanisms.roller.CoralScorer;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.TuningConstants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.simpleMechanisms.roller.GenericRollerSystem;
import frc.robot.utils.LoggableTunedNumber;
import lombok.Getter;
import lombok.RequiredArgsConstructor;
import lombok.Setter;
@Getter
@Setter
public class CoralScorer extends GenericRollerSystem<CoralScorer.Goal> {
    @RequiredArgsConstructor
    @Getter
    public enum Goal implements GenericRollerSystem.RollGoalSupplier {
        IDLING(() -> 0),
        INTAKING_CORAL(new LoggableTunedNumber("Coral/IntakingVoltage", 4,TuningConstants.isTuningCoralScorer)),
        INTAKING_CORAL_SLOW(new LoggableTunedNumber("Coral/IntakingSlowVoltage", 1,TuningConstants.isTuningCoralScorer)),
        UNINTAKING_CORAL(new LoggableTunedNumber("Coral/UnintakingVoltage", -2.5,TuningConstants.isTuningCoralScorer)),
        EJECTING_ALGAE(new LoggableTunedNumber("Coral/IntakingAlgaeVoltage", -4,TuningConstants.isTuningCoralScorer)),
        EJECTING(new LoggableTunedNumber("Coral/EjectingVoltage", 6.5,TuningConstants.isTuningCoralScorer)),
        EJECTING_HIGH(new LoggableTunedNumber("Coral/EjectingHighVoltage",4.5,TuningConstants.isTuningCoralScorer)),
        JACKHAMMER_INTAKE(new LoggableTunedNumber("Coral/JackhammerIntakeVoltage", 8, TuningConstants.isTuningCoralScorer)),
        JACKHAMMER_OUTAKE(new LoggableTunedNumber("Coral/JackhammerOuttakeVoltage",- 8, TuningConstants.isTuningCoralScorer)),
        HOLDING(new LoggableTunedNumber("Coral/AlgaeHoldingAmperage",85.0,TuningConstants.isTuningCoralScorer), () -> false);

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

    public CoralScorer(CoralIO io) {
        super("Coral", io);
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
                Commands.run(() -> goal = Goal.INTAKING_CORAL).withTimeout(1),
                Commands.runOnce(() -> {
                    if (Math.abs(getAppliedVolts() - Goal.INTAKING_CORAL.valueSupplier.getAsDouble()) > .5) {
                        addFault(
                                "[System Check] Intaking voltage not reached for subsystem:"
                                        + getName(),
                                false, true);
                    }
                }),
                Commands.runOnce(() -> goal = Goal.IDLING)),RobotContainer.superStructure.setGoalCommand(frc.robot.subsystems.SuperStructure.Goal.TUNING_CHECKING));
    }
}