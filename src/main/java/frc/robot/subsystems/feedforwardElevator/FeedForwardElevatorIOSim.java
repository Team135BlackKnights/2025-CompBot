package frc.robot.subsystems.feedforwardElevator;


import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import frc.robot.utils.state_space.StateSpaceConstants;

public class FeedForwardElevatorIOSim implements FeedForwardElevatorIO{
    private final ElevatorSim simElevator;
    private double appliedVolts = 0.0;
    public FeedForwardElevatorIOSim(){
        simElevator = new ElevatorSim(StateSpaceConstants.Elevator.gearbox, 
        StateSpaceConstants.Elevator.elevatorGearing, 
        StateSpaceConstants.Elevator.carriageMass, 
        StateSpaceConstants.Elevator.drumRadius, 
        StateSpaceConstants.Elevator.elevatorMinHeight,
        StateSpaceConstants.Elevator.elevatorMaxHeight,
        true, 
        StateSpaceConstants.Elevator.elevatorMinHeight);
    }
    @Override
    public void updateInputs(FeedForwardElevatorIOInputs inputs) {
        inputs.appliedVolts = appliedVolts;
        simElevator.setInput(appliedVolts);
        simElevator.update(0.02);
        inputs.positionMeters = simElevator.getPositionMeters();
        inputs.velocityMetersPerSec = simElevator.getVelocityMetersPerSecond();
        inputs.leftElevatorTemp = 0.0;
        inputs.currentAmps = new double[] {simElevator.getCurrentDrawAmps(), simElevator.getCurrentDrawAmps()};
    }
    @Override
    public void setVoltage(double volts) {
        appliedVolts = volts;
    }
    @Override 
    public void setCurrentLimit(int amps) {
        System.out.print("Sim current 'set'");
    }
}
