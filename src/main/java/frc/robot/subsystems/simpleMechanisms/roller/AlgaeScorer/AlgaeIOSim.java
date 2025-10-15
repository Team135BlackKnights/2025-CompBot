package frc.robot.subsystems.simpleMechanisms.roller.AlgaeScorer;

import frc.robot.subsystems.simpleMechanisms.roller.GenericRollerSystemIOSim;
import static frc.robot.utils.simpleMechanisms.SimpleMechanismConstants.AlgaeScorer.*;

public class AlgaeIOSim extends GenericRollerSystemIOSim implements AlgaeIO {
    public AlgaeIOSim() {
        super(motorModel, name, reduction, moi);
    }

}
