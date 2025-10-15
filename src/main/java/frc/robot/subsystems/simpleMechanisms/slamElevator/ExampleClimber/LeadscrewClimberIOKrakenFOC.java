package frc.robot.subsystems.simpleMechanisms.slamElevator.ExampleClimber;

import frc.robot.subsystems.simpleMechanisms.slamElevator.GenericSlamElevatorIOKrakenFOC;
import static frc.robot.utils.simpleMechanisms.SimpleMechanismConstants.LeadscrewClimber.*;

public class LeadscrewClimberIOKrakenFOC extends GenericSlamElevatorIOKrakenFOC implements LeadscrewClimberIO {
    public LeadscrewClimberIOKrakenFOC() {
        super(id, bus, name, currentLimitAmps, invert, reduction);
    }
}
