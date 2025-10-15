package frc.robot.subsystems.simpleMechanisms.roller.HopperIntake;

import frc.robot.subsystems.simpleMechanisms.roller.GenericRollerSystemIOSparkBase;
import static frc.robot.utils.simpleMechanisms.SimpleMechanismConstants.Hopper.*;

public class IntakeIOSparkBase extends GenericRollerSystemIOSparkBase implements IntakeIO {
    public IntakeIOSparkBase() {
        super(motorID, name, currentLimitAmps, invert, brake, isSparkMax, reduction);
    }
}