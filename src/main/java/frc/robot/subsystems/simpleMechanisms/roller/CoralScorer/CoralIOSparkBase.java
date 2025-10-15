package frc.robot.subsystems.simpleMechanisms.roller.CoralScorer;

import frc.robot.subsystems.simpleMechanisms.roller.GenericRollerSystemIOSparkBase;
import static frc.robot.utils.simpleMechanisms.SimpleMechanismConstants.CoralScorer.*;

public class CoralIOSparkBase extends GenericRollerSystemIOSparkBase implements CoralIO {
    public CoralIOSparkBase() {
        super(motorID, name, currentLimitAmps, invert, brake, isSparkMax, reduction);
    }
}