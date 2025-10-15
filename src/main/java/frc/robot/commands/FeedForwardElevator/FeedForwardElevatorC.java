package frc.robot.commands.FeedForwardElevator;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotContainer;
import frc.robot.subsystems.dynamicElevator.DynamicElevator.ElevatorGoalState;
import frc.robot.subsystems.feedforwardElevator.FeedForwardElevatorS;
@Deprecated
public class FeedForwardElevatorC extends Command{
    private final FeedForwardElevatorS elevatorS;
    public FeedForwardElevatorC(FeedForwardElevatorS elevatorS){
        this.elevatorS = elevatorS;
        addRequirements(elevatorS);
    }
    @Override
    public void initialize(){
    }
    @Override
    public void execute(){
        if(RobotContainer.manipController.getAButton()){
            elevatorS.setGoal(ElevatorGoalState.L1_L2_GROUND);
        }
        if(RobotContainer.manipController.getBButton()){
            elevatorS.setGoal(ElevatorGoalState.L3);
        }
        if(RobotContainer.manipController.getXButton()){
            elevatorS.setGoal(ElevatorGoalState.L4);
        }
        if(RobotContainer.manipController.getYButton()){
            elevatorS.setGoal(ElevatorGoalState.NET);
        }
    }
    @Override
    public void end(boolean interrupted){
    }
    @Override
    public boolean isFinished(){
        return false;
    }
}

