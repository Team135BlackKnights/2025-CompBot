package frc.robot.subsystems.simpleMechanisms.slamElevator.ExampleClimber;

import frc.robot.subsystems.simpleMechanisms.slamElevator.GenericSlamElevatorIOSim;
import static frc.robot.utils.simpleMechanisms.SimpleMechanismConstants.LeadscrewClimber.*;

public class LeadscrewClimberIOSim extends GenericSlamElevatorIOSim implements LeadscrewClimberIO {
    public LeadscrewClimberIOSim() {
        super(name, maxLengthMeters, reduction, drumRadiusMeters);
    }
}