package frc.robot.subsystems.simpleMechanisms.roller.AlgaeScorer;

import frc.robot.subsystems.simpleMechanisms.roller.GenericRollerSystemIOKrakenFOC;
import static frc.robot.utils.simpleMechanisms.SimpleMechanismConstants.AlgaeScorer.*;

public class AlgaeIOKrakenFOC extends GenericRollerSystemIOKrakenFOC implements AlgaeIO {
    public AlgaeIOKrakenFOC() {
        super(motorID, bus, name, currentLimitAmps, invert, brake, reduction);
    }
}
