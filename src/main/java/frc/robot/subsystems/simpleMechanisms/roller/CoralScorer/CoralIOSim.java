package frc.robot.subsystems.simpleMechanisms.roller.CoralScorer;

import frc.robot.subsystems.simpleMechanisms.roller.GenericRollerSystemIOSim;
import static frc.robot.utils.simpleMechanisms.SimpleMechanismConstants.CoralScorer.*;

public class CoralIOSim extends GenericRollerSystemIOSim implements CoralIO {
    public CoralIOSim() {
        super(motorModel, name, reduction, moi);
    }

}
