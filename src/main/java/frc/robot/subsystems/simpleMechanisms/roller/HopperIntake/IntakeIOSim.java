package frc.robot.subsystems.simpleMechanisms.roller.HopperIntake;

import frc.robot.subsystems.simpleMechanisms.roller.GenericRollerSystemIOSim;
import static frc.robot.utils.simpleMechanisms.SimpleMechanismConstants.Hopper.*;

public class IntakeIOSim extends GenericRollerSystemIOSim implements IntakeIO {
    public IntakeIOSim() {
        super(motorModel, name, reduction, moi);
    }

}
