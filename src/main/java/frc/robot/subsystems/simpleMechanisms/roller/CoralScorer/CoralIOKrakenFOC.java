package frc.robot.subsystems.simpleMechanisms.roller.CoralScorer;

import frc.robot.subsystems.simpleMechanisms.roller.GenericRollerSystemIOKrakenFOC;
import static frc.robot.utils.simpleMechanisms.SimpleMechanismConstants.CoralScorer.*;
public class CoralIOKrakenFOC extends GenericRollerSystemIOKrakenFOC implements CoralIO {
    public CoralIOKrakenFOC() {
        super(motorID, bus, name, currentLimitAmps, invert, brake, reduction);
    }
}

