package frc.robot.subsystems.simpleMechanisms.roller.AlgaeScorer;

import frc.robot.subsystems.simpleMechanisms.roller.GenericRollerSystemIOSparkBase;
import static frc.robot.utils.simpleMechanisms.SimpleMechanismConstants.AlgaeScorer.*;

public class AlgaeIOSparkBase extends GenericRollerSystemIOSparkBase implements AlgaeIO {
    public AlgaeIOSparkBase() {
        super(motorID, name, currentLimitAmps, invert, brake,isSparkMax, reduction);
    }
}