package frc.robot.subsystems.simpleMechanisms.roller.HopperIntake;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.utils.LoggableTunedNumber;
import lombok.Getter;
import lombok.RequiredArgsConstructor;
import lombok.Setter;
import frc.robot.RobotContainer;
import frc.robot.Constants.TuningConstants;
import frc.robot.subsystems.simpleMechanisms.roller.GenericRollerSystem;

@Setter
@Getter
public class Hopper extends GenericRollerSystem<Hopper.Goal> {
    @RequiredArgsConstructor
    @Getter
    public enum Goal implements GenericRollerSystem.RollGoalSupplier {
        IDLING(() -> 0),
        INTAKING(new LoggableTunedNumber("Hopper/IntakingVoltage", 10.0, TuningConstants.isTuningHopper), () -> true),
        JACKHAMMER_INTAKE(new LoggableTunedNumber("Hopper/JackhammerIntakeVoltage", 6, TuningConstants.isTuningHopper), () -> true),
        JACKHAMMER_OUTAKE(new LoggableTunedNumber("Hopper/JackhammerOuttakeVoltage", -2,TuningConstants.isTuningHopper), () -> true),
        EJECTING(new LoggableTunedNumber("Hopper/EjectingVoltage", -10.0,TuningConstants.isTuningHopper), () -> true);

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

    public Hopper(IntakeIO io) {
        super("Hopper", io);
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
                Commands.run(() -> goal = Goal.INTAKING).withTimeout(1),
                Commands.runOnce(() -> {
                    if (Math.abs(getAppliedVolts() - Goal.INTAKING.valueSupplier.getAsDouble()) > .5) {
                        addFault(
                                "[System Check] Intaking voltage not reached for subsystem:"
                                        + getName(),
                                false, true);
                    }
                }),
                Commands.runOnce(() -> goal = Goal.IDLING)),RobotContainer.superStructure.setGoalCommand(frc.robot.subsystems.SuperStructure.Goal.TUNING_CHECKING));
    }
}