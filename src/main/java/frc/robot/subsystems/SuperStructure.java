package frc.robot.subsystems;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.hardware.ParentDevice;
import com.pathplanner.lib.path.PathConstraints;
import com.revrobotics.ColorMatch;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.Constants;
import frc.robot.Constants.FRCMatchState;
import frc.robot.Constants.GeometryConstants.ReefscapeGeometryScoring.BranchScoreLocation;
import frc.robot.Constants.Mode;
import frc.robot.Constants.TuningConstants;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.commands.drive.DriveAndAimToRotation;
import frc.robot.subsystems.drive.FastSwerve.Swerve;
import frc.robot.subsystems.dynamicElevator.DynamicElevator;
import frc.robot.subsystems.dynamicElevator.DynamicElevator.ElevatorGoalState;
import frc.robot.subsystems.simpleMechanisms.roller.CoralScorer.CoralScorer;
import frc.robot.subsystems.state_space.AlgaeArm.AlgaeArm;
import frc.robot.subsystems.state_space.AlgaeArm.AlgaeArm.State;
import frc.robot.utils.LoggableTunedNumber;
import frc.robot.utils.drive.DriveConstants;
import frc.robot.utils.drive.PathFinder;
import frc.robot.utils.drive.Sensors.DistanceSensorIO;
import frc.robot.utils.drive.Sensors.DistanceSensorIOInputsAutoLogged;
import lombok.Getter;
import lombok.Setter;

public class SuperStructure extends SubsystemChecker {
  public final CoralScorer coralScorer;
  // public final Hopper hopper;
  public final DynamicElevator elevator;
  public final AlgaeArm algaeArm;
  // public final LEDs leds = new LEDs();
  public final DistanceSensorIO coralSensorIO;
  private static final LoggableTunedNumber jackhammerTime = new LoggableTunedNumber("SuperStructure/JackhammerTime",
      0.075, TuningConstants.isTuningSuperstructure),
      rollRadians = new LoggableTunedNumber("SuperStructure/rollCoralRadians", 0.00,
          TuningConstants.isTuningSuperstructure),
      armHoldCurrent = new LoggableTunedNumber("SuperStructure/AlgaeHoldCurrent", 95,
          TuningConstants.isTuningSuperstructure), // once X amps, stop, and hold.
      elevatorErrorBeforeMoveOn = new LoggableTunedNumber("SuperStructure/ElevatorErrorBeforeMoveOn",
          Constants.currentMode == Mode.SIM ? .2 : .2,
          TuningConstants.isTuningSuperstructure), // meters
      elevatorDebounceTime = new LoggableTunedNumber("SuperStructure/ElevatorDebounceTime", .1,
          TuningConstants.isTuningSuperstructure),
      armErrorBeforeMoveOn = new LoggableTunedNumber("SuperStructure/ArmErrorBeforeMoveOn",
          .35, TuningConstants.isTuningSuperstructure), // rads
      scoreTimeoutCoralOnly = new LoggableTunedNumber("SuperStructure/ScoreTimeoutCoralOnly", 0.25,
          TuningConstants.isTuningSuperstructure),
      scoreTimeoutAlgae = new LoggableTunedNumber("SuperStructure/ScoreTimeoutAlgae", 1,
          TuningConstants.isTuningSuperstructure),
      scoreTimeoutNet = new LoggableTunedNumber("SuperStructure/ScoreTimeoutNet", .75,
          TuningConstants.isTuningSuperstructure),
      manualElevatorSpeed = new LoggableTunedNumber("SuperStructure/ManualElevatorSpeedMeters", 0.75,
          TuningConstants.isTuningSuperstructure),
      decreaseVelocityPathFollowing = new LoggableTunedNumber("PathFollowing/InnerDecreaseVelocity", 0,
          TuningConstants.isTuningSuperstructure), // m/s
      decreaseAccelPathFollowing = new LoggableTunedNumber("PathFollowing/InnerDecreaseAccel", 12,
          TuningConstants.isTuningSuperstructure), // m/s/s
      decreaseHeightL2Algae = new LoggableTunedNumber("SuperStructure/decreaseHeightL2", 0,
          TuningConstants.isTuningSuperstructure),
      decreaseHeightL3Algae = new LoggableTunedNumber("SuperStructure/decreaseHeightL3", 0,
          TuningConstants.isTuningSuperstructure),
      driverAdjustment = new LoggableTunedNumber("SuperStructure/driverAdjustment", .25,
          TuningConstants.isTuningSuperstructure),
      backVolts = new LoggableTunedNumber("SuperStructure/backVolts", -1.5,
          TuningConstants.isTuningSuperstructure),
      coralAutoTimeMax = new LoggableTunedNumber("SuperStructure/CoralAutoTimeMax", 2.5,
          TuningConstants.isTuningSuperstructure);
  private final DistanceSensorIOInputsAutoLogged coralSensorInputs = new DistanceSensorIOInputsAutoLogged();
  private Debouncer elevatorDebouncer = new Debouncer(elevatorDebounceTime.get());
  private Debouncer armHoldTimer = new Debouncer(.125);
  private final Timer ledStateTimer = new Timer();
  @AutoLogOutput(key = "SuperStructure/ReefAlgaeIntake")
  private boolean wantedMacroAlgae = false;
  @AutoLogOutput(key = "SuperStructure/NextScoreGoal")
  @Getter
  private ElevatorGoalState wantedMacroState = ElevatorGoalState.L1_L2_GROUND;
  @AutoLogOutput(key = "SuperStructure/ManualElevatorActive")
  private boolean manualElevatorActive = false;
  @AutoLogOutput(key = "Scoring/CycledCoral")
  private int scoredCoral = 0;
  @AutoLogOutput(key = "Scoring/CycledAlgae")
  private int scoredAlgae = 0;
  private boolean manualReef = false;
  private boolean hasLockout = false;
  private double lockoutRads = 0;

  public enum Goal {
    STARTUP,
    STARTING,
    IDLE,
    HOPPER_INTAKE, // require arm flat, elevator down, then hopper in (coral off)
    HOPPER_JACKHAMMER, // require arm flat, elevator down, then hopper in and out repeatedly, more in
                       // than out (coral off)
    CORAL_FORWARD, // no requirements, coral out.
    MANUAL_ELEVATOR,
    MANUAL_ELEVATOR_CORAL_FORWARD,
    REEF_SCORE_INTAKE, // Coral out, and arm in, and arm rollers in.
    GROUND_INTAKE, // elevator down, arm THEN out and rollers in.
    PROCESSOR_AIM,
    PROCESSOR_FIRE, REEF_L3_SCORE_FIRE_ALGAE, REEF_L3_SCORE_AIM_ALGAE, REEF_L2_SCORE_AIM, REEF_L2_SCORE_FIRE,
    REEF_L3_SCORE_AIM, REEF_L3_SCORE_FIRE,
    REEF_L4_SCORE_FIRE, REEF_L4_SCORE_AIM, TUNING_CHECKING, ONE_METER,
    AUTO_GENERATE_LEVEL_AIM, AUTO_GENERATE_LEVEL_FIRE, NET_AIM, NET_FIRE, REEF_L2_SCORE_AIM_ALGAE,
    REEF_L2_SCORE_FIRE_ALGAE, REEF_INTAKE_L2, REEF_INTAKE_L3, QUARTER_IN, QUARTER_OUT
  }

  public enum CoralGamepieceState {
    NONE,
    BAD_HANDOFF,
    HOPPER_STAGED, // when sensor hits
  }

  public enum AlgaeGamepieceState {
    NONE,
    LOADED
  }

  @AutoLogOutput
  public boolean seeReef = false;
  @AutoLogOutput
  public Goal goal = Goal.STARTUP;
  @AutoLogOutput
  @Getter
  @Setter
  private CoralGamepieceState coralGamepieceState = CoralGamepieceState.HOPPER_STAGED;
  private static LoggableTunedNumber algaeDebounceTime = new LoggableTunedNumber("AlgaeArm/debounceTime", .04,
      TuningConstants.isTuningArm);
  private static LoggableTunedNumber backupAlgaeTime = new LoggableTunedNumber("SuperStructure/backupAlgaeTimer", .125,
      TuningConstants.isTuningSuperstructure);
  private static LoggableTunedNumber reefSensorTriggeredTime = new LoggableTunedNumber(
      "SuperStructure/reefSensorTriggered", .06, TuningConstants.isTuningSuperstructure);
  private static Debouncer coralSensorTriggered = new Debouncer(algaeDebounceTime.get());
  private static Debouncer reefSensorTriggered = new Debouncer(reefSensorTriggeredTime.get());
  private static boolean goingLeft = false;

  private CoralGamepieceState lastCoralGamepieceState = CoralGamepieceState.HOPPER_STAGED;
  @AutoLogOutput
  @Getter
  @Setter
  private AlgaeGamepieceState algaeGamepieceState = AlgaeGamepieceState.NONE;
  private AlgaeGamepieceState lastAlgaeGamepieceState = AlgaeGamepieceState.NONE;
  private Timer timeOnCoralGamepieceStateTimer = new Timer();
  private Timer backupAlgaeTimer = new Timer();
  private Timer timeOnAlgaeGamepieceStateTimer = new Timer();
  private final Timer jackhammerTimer = new Timer();
  @AutoLogOutput(key = "SuperStructure/CanUpdateGoal")
  private boolean canUpdateGoal = false;
  private boolean hasSetLeds = false;
  private boolean hasStarted = false;
  private double startPosRadians = 0;
  private int sponsorIndex = (int) (Math.random() * 15);
  private ColorMatch colorMatcher = new ColorMatch();
  private final Color reefPurple = toColor("#e090f6");
  private final Timer coralAutoTimeout = new Timer();

  public SuperStructure(
      CoralScorer coralScorer,
      // Hopper hopper,
      DynamicElevator elevator,
      AlgaeArm algaeArm,
      DistanceSensorIO sensorsIO) {
    this.coralScorer = coralScorer;
    // this.hopper = hopper;
    this.elevator = elevator;
    this.algaeArm = algaeArm;
    this.coralSensorIO = sensorsIO;
    // CommandScheduler.getInstance().unregisterSubsystem(this);
    setDefaultCommand(setGoalCommand(Goal.IDLE));
    timeOnCoralGamepieceStateTimer.start();
    timeOnAlgaeGamepieceStateTimer.start();
    ledStateTimer.start();
    armHoldTimer.calculate(false);
    coralSensorTriggered.calculate(false);
    reefSensorTriggered.calculate(false);
    Robot.addPeriodic(coralScorer::periodic, .01);
    colorMatcher.setConfidenceThreshold(.9); // default .95
    colorMatcher.addColorMatch(reefPurple); // Reef purple average.
  }

  private void handleScoreAim(ElevatorGoalState level) {
    if (algaeGamepieceState == AlgaeGamepieceState.LOADED && coralGamepieceState == CoralGamepieceState.NONE) {
      coralScorer.setGoal(CoralScorer.Goal.HOLDING);
    }
    if (!manualElevatorActive && coralGamepieceState != CoralGamepieceState.BAD_HANDOFF) {
      elevator.setGoal(level);

    }
    if (level == ElevatorGoalState.L1_L2_GROUND) {
      hasSetLeds = true;
      // leds.updateLEDState(new LEDState(LEDStates.GIF), LEDConstants.ImageStates.L2,
      // 100);
    } else if (level == ElevatorGoalState.L3) {
      hasSetLeds = true;

      // leds.updateLEDState(new LEDState(LEDStates.GIF), LEDConstants.ImageStates.L3,
      // 100);
    } else if (level == ElevatorGoalState.L4) {
      hasSetLeds = true;

      // leds.updateLEDState(new LEDState(LEDStates.GIF), LEDConstants.ImageStates.L4,
      // 100);
    }
  }

  public Command updateMacroHeight(ElevatorGoalState level) {
    return Commands.runOnce(() -> {
      wantedMacroState = level;
    });
  }

  public Command flip() {
    return Commands.runOnce(() -> {
      wantedMacroAlgae = !wantedMacroAlgae;
    });
  }

  public Command updateMacroAlgae(BooleanSupplier state) {
    return Commands.runOnce(() -> {
      wantedMacroAlgae = state.getAsBoolean();
    });
  }

  public Command updateManualReef(boolean state) {
    return Commands.runOnce(() -> {
      manualReef = state;
    });
  }

  public BooleanSupplier manualReefActive() {
    return () -> manualReef;
  }

  public Command updateManualElevatorActive(boolean active) {
    return Commands.runOnce(() -> {
      manualElevatorActive = active;
    });
  }

  public Command manualScore() {
    return setGoalCommand(Goal.AUTO_GENERATE_LEVEL_FIRE)
        .withTimeout(
            scoreTimeoutCoralOnly.get());
  }

  public Command netScore() {
    return setGoalCommand(Goal.NET_FIRE).withTimeout(scoreTimeoutNet.get());
  }

  /**
   * Will NOT automatically move back, simply move down once the ball is
   * collected.
   * 
   * @return
   */
  public Supplier<Command> grabAlgaeOnDown() {
    return () -> {
      if (!wantedMacroAlgae) {
        return Commands.none();// just go to idle..
      }
      if (wantedMacroState == ElevatorGoalState.L3) { // If I just scored on L3...
        return setGoalCommand(Goal.REEF_INTAKE_L2);
      }
      if (wantedMacroState == ElevatorGoalState.L4) {
        return setGoalCommand(Goal.REEF_INTAKE_L3);
      }
      return Commands.none();
    };
  }
  
  /**
   * Will AUTOMATICALLY move back, simply move down once the ball is collected.
   * 
   * @return
   */
  public Supplier<Command> grabAlgaeOnDown(BranchScoreLocation position, PathConstraints constraints,
      double minimumLeaveSpeed) {
    return () -> {
      if (!wantedMacroAlgae) {
        return Commands.none();// just go to idle..
      }
      Goal goal = Goal.REEF_INTAKE_L2;
      if (Constants.currentMatchState != FRCMatchState.AUTO && Constants.currentMatchState != FRCMatchState.AUTOINIT
          && Constants.currentMatchState != FRCMatchState.DISABLED) {
        // if odd branch, none
        if (position.equals(BranchScoreLocation.BRANCH_ONE) || position.equals(BranchScoreLocation.BRANCH_THREE)
            || position.equals(BranchScoreLocation.BRANCH_FIVE) || position.equals(BranchScoreLocation.BRANCH_SEVEN)
            || position.equals(BranchScoreLocation.BRANCH_NINE) || position.equals(BranchScoreLocation.BRANCH_ELEVEN)) {
          return Commands.none();
        }
        if (position.equals(BranchScoreLocation.BRANCH_TWELVE) || position.equals(BranchScoreLocation.BRANCH_EIGHT)
            || position.equals(BranchScoreLocation.BRANCH_FOUR)) {
          goal = Goal.REEF_INTAKE_L3;
        } else {
          goal = Goal.REEF_INTAKE_L2;
        }
      } else {
        if (wantedMacroState == ElevatorGoalState.L4) { // If I just scored on L3...
          System.out.println("Wanted Macro State is L4, grabbing on the upper level.");
          goal = Goal.REEF_INTAKE_L3;
        } else {
          System.out.println("Wanted Macro State is L3, grabbing on the lower level.");
        }
      }
      return setGoalCommand(goal).until(() -> algaeGamepieceState == AlgaeGamepieceState.LOADED)
          .withTimeout((Constants.currentMatchState == FRCMatchState.AUTO
              || Constants.currentMatchState == FRCMatchState.AUTOINIT
              || Constants.currentMatchState == FRCMatchState.DISABLED) ? scoreTimeoutAlgae.get()
                  : scoreTimeoutAlgae.get() * 2)
          .andThen(Commands.runOnce(() -> {
            backupAlgaeTimer.reset();
            backupAlgaeTimer.start();
          }).andThen(Commands.deadline(
              new DriveAndAimToRotation(RobotContainer.drivetrainS, position.getEdgePose(), wantedMacroState,
                  new PathConstraints(constraints.maxVelocityMPS(),
                      constraints.maxAccelerationMPSSq(),
                      constraints.maxAngularVelocityRadPerSec(),
                      constraints.maxAngularAccelerationRadPerSecSq()),
                  .4)
                  .until(() -> {
                    ChassisSpeeds speeds = RobotContainer.drivetrainS.getChassisSpeeds();
                    // xy must be less than a given vlaue
                    double translationalSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
                    return Math.abs(translationalSpeed) > minimumLeaveSpeed;
                  }),
              setGoalCommand(goal))).repeatedly().until(() -> {
                return backupAlgaeTimer.hasElapsed(backupAlgaeTime.get());
              }));
    };

  }

  /**
   * Will AUTOMATICALLY move back, simply move down once the ball is collected.
   * 
   * @return
   */
  public Supplier<Command> grabAlgaeOnDown(BranchScoreLocation position, PathConstraints constraints,
      double minimumLeaveSpeed, Goal reefGoal) {
    return () -> {
      if (!wantedMacroAlgae) {
        return Commands.none();// just go to idle..
      }
      return setGoalCommand(reefGoal).until(() -> algaeGamepieceState == AlgaeGamepieceState.LOADED)
          .withTimeout(scoreTimeoutAlgae.get())
          .andThen(Commands.runOnce(() -> {
            backupAlgaeTimer.reset();
            backupAlgaeTimer.start();
          }).andThen(Commands.deadline(
              new DriveAndAimToRotation(RobotContainer.drivetrainS, position.getEdgePose(), wantedMacroState,
                  new PathConstraints(constraints.maxVelocityMPS(),
                      constraints.maxAccelerationMPSSq(),
                      constraints.maxAngularVelocityRadPerSec(),
                      constraints.maxAngularAccelerationRadPerSecSq()),
                  .4)
                  .until(() -> {
                    ChassisSpeeds speeds = RobotContainer.drivetrainS.getChassisSpeeds();
                    // xy must be less than a given vlaue
                    double translationalSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
                    return Math.abs(translationalSpeed) > minimumLeaveSpeed;
                  }),
              setGoalCommand(reefGoal))).repeatedly().until(() -> {
                return backupAlgaeTimer.hasElapsed(backupAlgaeTime.get());
              }));
    };

  }

  /**
   * Automatically prepare a full command which goes to a given location, and auto
   * scores.
   * 
   * @param position                  From left side (Facing drive station)
   * @param shouldGrabAlgae           Should this assume Algae will be accessible?
   *                                  If
   *                                  L2,
   *                                  will ignore this.
   * @param autoScore                 once into position, and height,
   *                                  automatically
   *                                  score.
   * @param constraints               Path constraints for the entire path.
   * @param outerToleranceMeters      How close to the outer edge of the reef
   *                                  should we
   *                                  get using the rough PathFinder?
   * @param innerDriveToleranceMeters How close to the inner edge of the reef
   *                                  should we get using the fine Pose adjuster?
   * @return
   */
  public Supplier<Command> scoreAt(BranchScoreLocation position,
      boolean autoScore, PathConstraints constraints, double outerToleranceMeters,
      double innerDriveToleranceMeters, double minimumScoreSpeed, double minimumLeaveSpeed) {
    
      Logger.recordOutput("SuperStructure/ScoreAtPose", position.getPose(wantedMacroState));
      if (Constants.currentMatchState == FRCMatchState.AUTO || Constants.currentMatchState == FRCMatchState.AUTOINIT
          || Constants.currentMatchState == FRCMatchState.DISABLED) {
        return () -> Commands.runOnce(() -> {
          elevatorDebouncer.calculate(false);
          coralAutoTimeout.reset();
          coralAutoTimeout.start();
          RobotContainer.drivetrainS.setChassisSpeeds(ChassisSpeeds.fromFieldRelativeSpeeds(-3,0,0,RobotContainer.drivetrainS.getRotation2d()));
        }).andThen(Commands.deadline((PathFinder.goToPose(
            position.getEdgePose(),
            () -> constraints,
            RobotContainer.drivetrainS, true, 0).unless(() -> {
              var reefPose = ((Swerve) RobotContainer.drivetrainS)
                  .getReefPose(position, position.getPose(wantedMacroState)).getTranslation();
              var edgePose = position.getEdgePose().getTranslation();

              var rotation = position.getEdgePose().getRotation().getRadians();

              var unrotatedTopLeft = new Translation2d(-3.5, outerToleranceMeters);
              var unrotatedTopRight = new Translation2d(0.4, outerToleranceMeters);
              var unrotatedBottomLeft = new Translation2d(-3.5, -outerToleranceMeters);
              var unrotatedBottomRight = new Translation2d(0.4, -outerToleranceMeters);

              Translation2d[] corners = new Translation2d[] {
                  unrotatedTopLeft, unrotatedTopRight, unrotatedBottomLeft, unrotatedBottomRight
              };

              Translation2d[] rotatedCorners = new Translation2d[4];
              for (int i = 0; i < corners.length; i++) {
                rotatedCorners[i] = new Translation2d(
                    corners[i].getX() * Math.cos(rotation) - corners[i].getY() * Math.sin(rotation) + edgePose.getX(),
                    corners[i].getX() * Math.sin(rotation) + corners[i].getY() * Math.cos(rotation)
                        + edgePose.getY());
                Logger.recordOutput("SuperStructure/Corner" + i, rotatedCorners[i]);
              }

              double minX = Double.POSITIVE_INFINITY, maxX = Double.NEGATIVE_INFINITY;
              double minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY;

              for (Translation2d corner : rotatedCorners) {
                minX = Math.min(minX, corner.getX());
                maxX = Math.max(maxX, corner.getX());
                minY = Math.min(minY, corner.getY());
                maxY = Math.max(maxY, corner.getY());
              }
              return reefPose.getX() >= minX && reefPose.getX() <= maxX &&
                  reefPose.getY() >= minY && reefPose.getY() <= maxY;
            })
            .until(() -> {
              var reefPose = ((Swerve) RobotContainer.drivetrainS)
                  .getReefPose(position, position.getPose(wantedMacroState)).getTranslation();
              var edgePose = position.getEdgePose().getTranslation();

              var rotation = position.getEdgePose().getRotation().getRadians();

              var unrotatedTopLeft = new Translation2d(-3.5, outerToleranceMeters);
              var unrotatedTopRight = new Translation2d(0.4, outerToleranceMeters);
              var unrotatedBottomLeft = new Translation2d(-3.5, -outerToleranceMeters);
              var unrotatedBottomRight = new Translation2d(0.4, -outerToleranceMeters);

              Translation2d[] corners = new Translation2d[] {
                  unrotatedTopLeft, unrotatedTopRight, unrotatedBottomLeft, unrotatedBottomRight
              };

              Translation2d[] rotatedCorners = new Translation2d[4];
              for (int i = 0; i < corners.length; i++) {
                rotatedCorners[i] = new Translation2d(
                    corners[i].getX() * Math.cos(rotation) - corners[i].getY() * Math.sin(rotation) + edgePose.getX(),
                    corners[i].getX() * Math.sin(rotation) + corners[i].getY() * Math.cos(rotation)
                        + edgePose.getY());
                Logger.recordOutput("SuperStructure/Corner" + i, rotatedCorners[i]);
              }

              double minX = Double.POSITIVE_INFINITY, maxX = Double.NEGATIVE_INFINITY;
              double minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY;

              for (Translation2d corner : rotatedCorners) {
                minX = Math.min(minX, corner.getX());
                maxX = Math.max(maxX, corner.getX());
                minY = Math.min(minY, corner.getY());
                maxY = Math.max(maxY, corner.getY());
              }
              return reefPose.getX() >= minX && reefPose.getX() <= maxX &&
                  reefPose.getY() >= minY && reefPose.getY() <= maxY;
            })
            .andThen(
                new DriveAndAimToRotation(RobotContainer.drivetrainS,
                    position.getEdgePose(),
                    new PathConstraints(constraints.maxVelocityMPS() - decreaseVelocityPathFollowing.get(),
                        constraints.maxAccelerationMPSSq() - decreaseAccelPathFollowing.get()+5,
                        constraints.maxAngularVelocityRadPerSec(),
                        constraints.maxAngularAccelerationRadPerSecSq()))
                    .repeatedly().until(() -> {
                      return elevator.getGoalMeters() > ElevatorGoalState.INTAKING.getValue()
                          && elevator.atGoal(elevatorErrorBeforeMoveOn.get());
                    }).andThen(
                        new InstantCommand(() -> {
                          goingLeft = !goingLeft;
                        }).andThen(
                            new DriveAndAimToRotation(RobotContainer.drivetrainS, position, wantedMacroState,
                                new PathConstraints(
                                    constraints.maxVelocityMPS() - decreaseVelocityPathFollowing.get(),
                                    constraints.maxAccelerationMPSSq() - decreaseAccelPathFollowing.get()+5,
                                    constraints.maxAngularVelocityRadPerSec(),
                                    constraints.maxAngularAccelerationRadPerSecSq()),
                                innerDriveToleranceMeters*1.5))))
            /*
             * .andThen(// drive into the reef a bit, while moving either left or right
             * depending on a
             * // boolean
             * new DriveAlongFace(RobotContainer.drivetrainS, reefMovementTime.get(),
             * goingLeft, position)
             * .unless(() -> Constants.currentMode == Mode.SIM || !colorInputs.connected ||
             * colorInputs.connected)
             * .andThen((new InstantCommand(() -> attemptsToScore++)
             * .andThen(new DriveAlongFace(RobotContainer.drivetrainS,
             * reefMovementTime.get(),
             * !goingLeft, position))
             * .andThen(new InstantCommand(() -> attemptsToScore++))
             * .andThen(new DriveAlongFace(RobotContainer.drivetrainS,
             * reefMovementTime.get(), goingLeft, position)))
             * .repeatedly().until(() -> {
             * if (Constants.currentMode == Mode.SIM) {
             * return attemptsToScore >= 1;
             * }
             * return false;
             * }))
             * .unless(() -> Constants.currentMode == Mode.SIM || !colorInputs.connected ||
             * colorInputs.connected))
             */
            .until(() -> {
              ChassisSpeeds speeds = RobotContainer.drivetrainS.getChassisSpeeds();
              // xy must be less than a given vlaue
              double translationalSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
              return Math
                  .abs(((Swerve) RobotContainer.drivetrainS)
                      .getReefPose(position, position.getPose(wantedMacroState))
                      .getTranslation()
                      .getDistance(position.getPose(wantedMacroState).getTranslation())) < innerDriveToleranceMeters*1.5
                  && translationalSpeed < minimumScoreSpeed*2;
            })).onlyWhile(() -> {
              // if timer is greater, and we don't have coral, then we should stop. (return
              // false)
              if (coralAutoTimeout.hasElapsed(coralAutoTimeMax.get())
                  && coralGamepieceState != CoralGamepieceState.HOPPER_STAGED) {
                System.out.println("Abandoning Cycle");
                return false;
              }
              return true;
            }), // TECHNICALLY 4, 0 1 2 3
            setGoalCommand(Goal.HOPPER_INTAKE)
                .unless(() -> coralGamepieceState.equals(CoralGamepieceState.HOPPER_STAGED))
                .until(() -> coralGamepieceState.equals(CoralGamepieceState.HOPPER_STAGED))
                .andThen(setGoalCommand(Goal.AUTO_GENERATE_LEVEL_AIM))))
            .andThen(
                Commands.print("STARTING_FIRE").andThen(
                    Commands.either(
                        (setGoalCommand(Goal.AUTO_GENERATE_LEVEL_FIRE, true).beforeStarting(() -> {
                          canUpdateGoal = false;
                          scoredCoral++;
                        }))
                            .withTimeout(scoreTimeoutCoralOnly.get())
                        /*
                         * .andThen(Commands.either(Commands.deadline(
                         * new DriveAndAimToRotation(RobotContainer.drivetrainS, position.getEdgePose(),
                         * wantedMacroState,
                         * new PathConstraints(constraints.maxVelocityMPS(),
                         * constraints.maxAccelerationMPSSq(),
                         * constraints.maxAngularVelocityRadPerSec(),
                         * constraints.maxAngularAccelerationRadPerSecSq()),
                         * innerDriveToleranceMeters * 2)
                         * .until(() -> {
                         * ChassisSpeeds speeds = RobotContainer.drivetrainS.getChassisSpeeds();
                         * // xy must be less than a given vlaue
                         * double translationalSpeed = Math.hypot(speeds.vxMetersPerSecond,
                         * speeds.vyMetersPerSecond);
                         * return translationalSpeed > minimumLeaveSpeed;
                         * }),
                         * setGoalCommand(Goal.AUTO_GENERATE_LEVEL_FIRE, true)), Commands.none(),
                         * () -> wantedMacroState.equals(ElevatorGoalState.L4) && !wantedMacroAlgae))
                         */,
                        Commands.none(), () -> autoScore)))
            .finallyDo(() -> canUpdateGoal = true);
      }
      return () -> Commands.runOnce(() -> {
        elevatorDebouncer.calculate(false);
        coralAutoTimeout.reset();
        coralAutoTimeout.start();
      }).andThen(Commands.deadline((PathFinder.goToPose(
          position.getEdgePose(),
          () -> constraints,
          RobotContainer.drivetrainS, true, 0).unless(() -> {
            var reefPose = ((Swerve) RobotContainer.drivetrainS)
                .getReefPose(position, position.getPose(wantedMacroState)).getTranslation();
            var edgePose = position.getEdgePose().getTranslation();

            var rotation = position.getEdgePose().getRotation().getRadians();

            var unrotatedTopLeft = new Translation2d(-3, outerToleranceMeters);
            var unrotatedTopRight = new Translation2d(0.4, outerToleranceMeters);
            var unrotatedBottomLeft = new Translation2d(-3, -outerToleranceMeters);
            var unrotatedBottomRight = new Translation2d(0.4, -outerToleranceMeters);

            Translation2d[] corners = new Translation2d[] {
                unrotatedTopLeft, unrotatedTopRight, unrotatedBottomLeft, unrotatedBottomRight
            };

            Translation2d[] rotatedCorners = new Translation2d[4];
            for (int i = 0; i < corners.length; i++) {
              rotatedCorners[i] = new Translation2d(
                  corners[i].getX() * Math.cos(rotation) - corners[i].getY() * Math.sin(rotation) + edgePose.getX(),
                  corners[i].getX() * Math.sin(rotation) + corners[i].getY() * Math.cos(rotation)
                      + edgePose.getY());
              Logger.recordOutput("SuperStructure/Corner" + i, rotatedCorners[i]);
            }

            double minX = Double.POSITIVE_INFINITY, maxX = Double.NEGATIVE_INFINITY;
            double minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY;

            for (Translation2d corner : rotatedCorners) {
              minX = Math.min(minX, corner.getX());
              maxX = Math.max(maxX, corner.getX());
              minY = Math.min(minY, corner.getY());
              maxY = Math.max(maxY, corner.getY());
            }
            return reefPose.getX() >= minX && reefPose.getX() <= maxX &&
                reefPose.getY() >= minY && reefPose.getY() <= maxY;
          })
          .until(() -> {
            var reefPose = ((Swerve) RobotContainer.drivetrainS)
                .getReefPose(position, position.getPose(wantedMacroState)).getTranslation();
            var edgePose = position.getEdgePose().getTranslation();

            var rotation = position.getEdgePose().getRotation().getRadians();

            var unrotatedTopLeft = new Translation2d(-3, outerToleranceMeters);
            var unrotatedTopRight = new Translation2d(0.4, outerToleranceMeters);
            var unrotatedBottomLeft = new Translation2d(-3, -outerToleranceMeters);
            var unrotatedBottomRight = new Translation2d(0.4, -outerToleranceMeters);

            Translation2d[] corners = new Translation2d[] {
                unrotatedTopLeft, unrotatedTopRight, unrotatedBottomLeft, unrotatedBottomRight
            };

            Translation2d[] rotatedCorners = new Translation2d[4];
            for (int i = 0; i < corners.length; i++) {
              rotatedCorners[i] = new Translation2d(
                  corners[i].getX() * Math.cos(rotation) - corners[i].getY() * Math.sin(rotation) + edgePose.getX(),
                  corners[i].getX() * Math.sin(rotation) + corners[i].getY() * Math.cos(rotation)
                      + edgePose.getY());
              Logger.recordOutput("SuperStructure/Corner" + i, rotatedCorners[i]);
            }

            double minX = Double.POSITIVE_INFINITY, maxX = Double.NEGATIVE_INFINITY;
            double minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY;

            for (Translation2d corner : rotatedCorners) {
              minX = Math.min(minX, corner.getX());
              maxX = Math.max(maxX, corner.getX());
              minY = Math.min(minY, corner.getY());
              maxY = Math.max(maxY, corner.getY());
            }
            return reefPose.getX() >= minX && reefPose.getX() <= maxX &&
                reefPose.getY() >= minY && reefPose.getY() <= maxY;
          })
          .andThen(
              new DriveAndAimToRotation(RobotContainer.drivetrainS,
                  position.getEdgePose(),
                  new PathConstraints(constraints.maxVelocityMPS() - decreaseVelocityPathFollowing.get(),
                      constraints.maxAccelerationMPSSq() - decreaseAccelPathFollowing.get(),
                      constraints.maxAngularVelocityRadPerSec(),
                      constraints.maxAngularAccelerationRadPerSecSq()))
                  .repeatedly().until(() -> {
                    return elevator.getGoalMeters() > ElevatorGoalState.INTAKING.getValue()
                        && elevator.atGoal(elevatorErrorBeforeMoveOn.get());
                  }).andThen(
                      new InstantCommand(() -> {
                        goingLeft = !goingLeft;
                      }).andThen(
                          new DriveAndAimToRotation(RobotContainer.drivetrainS, position, wantedMacroState,
                              new PathConstraints(
                                  constraints.maxVelocityMPS() - decreaseVelocityPathFollowing.get(),
                                  constraints.maxAccelerationMPSSq() - decreaseAccelPathFollowing.get(),
                                  constraints.maxAngularVelocityRadPerSec(),
                                  constraints.maxAngularAccelerationRadPerSecSq()),
                              innerDriveToleranceMeters))))
          /*
           * .andThen(// drive into the reef a bit, while moving either left or right
           * depending on a
           * // boolean
           * new DriveAlongFace(RobotContainer.drivetrainS, reefMovementTime.get(),
           * goingLeft, position)
           * .unless(() -> Constants.currentMode == Mode.SIM || !colorInputs.connected ||
           * colorInputs.connected)
           * .andThen((new InstantCommand(() -> attemptsToScore++)
           * .andThen(new DriveAlongFace(RobotContainer.drivetrainS,
           * reefMovementTime.get(),
           * !goingLeft, position))
           * .andThen(new InstantCommand(() -> attemptsToScore++))
           * .andThen(new DriveAlongFace(RobotContainer.drivetrainS,
           * reefMovementTime.get(), goingLeft, position)))
           * .repeatedly().until(() -> {
           * if (Constants.currentMode == Mode.SIM) {
           * return attemptsToScore >= 1;
           * }
           * return false;
           * }))
           * .unless(() -> Constants.currentMode == Mode.SIM || !colorInputs.connected ||
           * colorInputs.connected))
           */
          .until(() -> {
            ChassisSpeeds speeds = RobotContainer.drivetrainS.getChassisSpeeds();
            // xy must be less than a given vlaue
            double translationalSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
            return Math
                .abs(((Swerve) RobotContainer.drivetrainS)
                    .getReefPose(position, position.getPose(wantedMacroState))
                    .getTranslation()
                    .getDistance(position.getPose(wantedMacroState).getTranslation())) < innerDriveToleranceMeters
                && translationalSpeed < minimumScoreSpeed;
          })).onlyWhile(() -> {
            // if timer is greater, and we don't have coral, then we should stop. (return
            // false)
            if (coralAutoTimeout.hasElapsed(coralAutoTimeMax.get())
                && coralGamepieceState != CoralGamepieceState.HOPPER_STAGED) {
              return false;
            }
            return true;
          }), // TECHNICALLY 4, 0 1 2 3
          setGoalCommand(Goal.HOPPER_INTAKE).unless(() -> coralGamepieceState.equals(CoralGamepieceState.HOPPER_STAGED))
              .until(() -> coralGamepieceState.equals(CoralGamepieceState.HOPPER_STAGED))
              .andThen(setGoalCommand(Goal.AUTO_GENERATE_LEVEL_AIM))))
          .andThen(
              Commands.either(
                  (setGoalCommand(Goal.AUTO_GENERATE_LEVEL_FIRE, true).beforeStarting(() -> {
                    canUpdateGoal = false;
                    scoredCoral++;
                  }))
                      .withTimeout(scoreTimeoutCoralOnly.get())

                      .andThen(Commands.either(Commands.deadline(
                          new DriveAndAimToRotation(RobotContainer.drivetrainS, position.getEdgePose(),
                              wantedMacroState,
                              new PathConstraints(constraints.maxVelocityMPS(),
                                  constraints.maxAccelerationMPSSq(),
                                  constraints.maxAngularVelocityRadPerSec(),
                                  constraints.maxAngularAccelerationRadPerSecSq()),
                              innerDriveToleranceMeters * 2)
                              .until(() -> {
                                ChassisSpeeds speeds = RobotContainer.drivetrainS.getChassisSpeeds();
                                // xy must be less than a given vlaue
                                double translationalSpeed = Math.hypot(speeds.vxMetersPerSecond,
                                    speeds.vyMetersPerSecond);
                                return translationalSpeed > minimumLeaveSpeed;
                              }),
                          setGoalCommand(Goal.AUTO_GENERATE_LEVEL_FIRE, true)), Commands.none(),
                          () -> wantedMacroState.equals(ElevatorGoalState.L4) && !wantedMacroAlgae)),
                  Commands.none(), () -> autoScore))
          .finallyDo(() -> canUpdateGoal = true);

    
  }

  private void handleScoreFire(ElevatorGoalState level) {

    if (!manualElevatorActive && coralGamepieceState != CoralGamepieceState.BAD_HANDOFF)
      elevator.setGoal(level);
    if (level == ElevatorGoalState.L1_L2_GROUND) {
      hasSetLeds = true;

      // leds.updateLEDState(new LEDState(LEDStates.GIF), LEDConstants.ImageStates.L2,
      // 100);
    } else if (level == ElevatorGoalState.L3) {
      hasSetLeds = true;

      // leds.updateLEDState(new LEDState(LEDStates.GIF), LEDConstants.ImageStates.L3,
      // 100);
    } else if (level == ElevatorGoalState.L4) {
      hasSetLeds = true;

      // leds.updateLEDState(new LEDState(LEDStates.GIF), LEDConstants.ImageStates.L4,
      // 100);
    }
    if (elevator.atGoal(elevatorErrorBeforeMoveOn.get()) || manualElevatorActive) {
      if (level == ElevatorGoalState.L4) {
        coralScorer.setGoal(CoralScorer.Goal.EJECTING_HIGH);
      } else {
        coralScorer.setGoal(CoralScorer.Goal.EJECTING);
      }
      hasSetLeds = true;
      // leds.updateLEDState(new LEDState(LEDStates.GIF),
      // LEDConstants.ImageStates.Score_Coral, 40);
      if (Constants.currentMode == Mode.SIM)
        RobotContainer.fieldSimulation.shootCoral();
      coralGamepieceState = CoralGamepieceState.NONE;
    }
  }

  private void handleAlgaeFire(ElevatorGoalState level, double armAngle) {
    if (!manualElevatorActive && coralGamepieceState != CoralGamepieceState.BAD_HANDOFF)
      elevator.setGoal(level);
    // handleAlgaeScoring(level, armAngle);
    if (elevator.atGoal(elevatorErrorBeforeMoveOn.get()) || manualElevatorActive) {
      // algaeArm.setGoal(algaeArm.createState(armAngle));
      if (level == ElevatorGoalState.L4) {
        coralScorer.setGoal(CoralScorer.Goal.EJECTING_HIGH);
      } else {
        coralScorer.setGoal(CoralScorer.Goal.EJECTING);
      }

      hasSetLeds = true;
      // leds.updateLEDState(new LEDState(LEDStates.GIF),
      // LEDConstants.ImageStates.Score_Coral, 40);

      if (Constants.currentMode == Mode.SIM)
        RobotContainer.fieldSimulation.shootCoral();
      coralGamepieceState = CoralGamepieceState.NONE;
    } else {
      if (level == ElevatorGoalState.L4) {
        coralScorer.setGoal(CoralScorer.Goal.EJECTING_HIGH);
      } else {
        coralScorer.setGoal(CoralScorer.Goal.EJECTING);
      }
    }
  }

  private Color toColor(String hexString) {
    return new Color(Integer.parseInt(hexString.substring(1, 3), 16), Integer.parseInt(hexString.substring(3, 5), 16),
        Integer.parseInt(hexString.substring(5, 7), 16));
  }

  @Override
  public void periodic() {
    long timestamp = System.currentTimeMillis();
    coralSensorIO.updateInputs(coralSensorInputs);
    Logger.processInputs("CoralSensor", coralSensorInputs);
    // reefSensorIO.updateInputs(colorInputs);
    // Logger.processInputs("ReefSensor", colorInputs);

    hasSetLeds = false;
    LoggableTunedNumber.ifChanged(hashCode(), () -> {
      elevatorDebouncer = new Debouncer(elevatorDebounceTime.get());
    }, elevatorDebounceTime);
    if (DriverStation.isDisabled()) {
      if (goal != Goal.STARTUP) {
        goal = Goal.IDLE; // rezero after enabling
      }
    }

    if (coralGamepieceState != lastCoralGamepieceState) {
      timeOnCoralGamepieceStateTimer.reset();
    }

    if (coralSensorInputs.distanceMeters == 0 && coralGamepieceState == CoralGamepieceState.NONE
        && timeOnCoralGamepieceStateTimer.hasElapsed(.25)
        && (elevator.atGoal(elevatorErrorBeforeMoveOn.get()) && elevator.getGoalMeters() <= ElevatorGoalState.INTAKING.getValue())) {

      if (coralSensorTriggered.calculate(true)) {
        /*
         * if (Constants.currentMode == Mode.SIM && coralGamepieceState !=
         * CoralGamepieceState.HOPPER_STAGED){
         * coralGamepieceState = CoralGamepieceState.NONE;
         * }
         */
        coralGamepieceState = CoralGamepieceState.BAD_HANDOFF;
        /*
         * if (Constants.currentMode == Mode.SIM) {
         * coralGamepieceState = CoralGamepieceState.NONE;
         * }
         */
      }
    } else {
      coralSensorTriggered.calculate(false);
    }
    if (coralGamepieceState == CoralGamepieceState.BAD_HANDOFF && (coralSensorInputs.distanceMeters > 1 /*
                                                                                                         * || Constants.
                                                                                                         * currentMode
                                                                                                         * == Mode.SIM
                                                                                                         */)) {
      coralGamepieceState = CoralGamepieceState.HOPPER_STAGED;
    }
    //RobotContainer.dsHIDHandler.setIndividualLED(2, coralGamepieceState == CoralGamepieceState.HOPPER_STAGED);
    lastCoralGamepieceState = coralGamepieceState;
    if (algaeGamepieceState != lastAlgaeGamepieceState) {
      timeOnAlgaeGamepieceStateTimer.reset();
    }
    lastAlgaeGamepieceState = algaeGamepieceState;
   //RobotContainer.dsHIDHandler.setIndividualLED(0, algaeGamepieceState == AlgaeGamepieceState.LOADED);
    //RobotContainer.dsHIDHandler.updateDSHIDLEDS();
    if (algaeArm.getResetSwitchTriggered()) {
      algaeArm.reset();
    }
    if (!goal.equals(Goal.TUNING_CHECKING) && !DriverStation.isDisabled()) {
      coralScorer.setGoal(CoralScorer.Goal.IDLING);
      // hopper.setGoal(Hopper.Goal.IDLING);

      if (coralGamepieceState == CoralGamepieceState.HOPPER_STAGED) {
        // leds.updateLEDState(new LEDState(LEDStates.GIF),
        // LEDConstants.ImageStates.Coral_Have, 100);
        hasSetLeds = true;
      }
      if (goal == Goal.STARTUP) {
        canUpdateGoal = false;
        if (Constants.currentMatchState == FRCMatchState.AUTO || Constants.currentMatchState == FRCMatchState.AUTOINIT
            || Constants.currentMatchState == FRCMatchState.DISABLED) {
              //mark the arm as zeroed
              algaeArm.reset();
            }else{
              algaeArm.requestZero();
            }
        goal = Goal.STARTING;
        elevator.homingSequence().finallyDo((interrupted) -> {
          canUpdateGoal = true;
          if (!interrupted)
            setGoalCommand(Goal.IDLE);
        }).schedule();
      } else {
        if (!elevator.isHomed()) {
          setGoalCommand(Goal.STARTUP, true);
        }
        if (algaeArm.currentState != State.CHARACTERIZATION) {
          algaeArm.setGoal(algaeArm.holdingState()); // incase we don't know.
        }
        if (!elevator.tuning && !manualElevatorActive) {
          elevator.setGoal(ElevatorGoalState.DEFAULT); // incase we don't know.
        }
        Logger.recordOutput("SystemStatus/Periodic/SuperStructureProcessMS", System.currentTimeMillis() - timestamp);
        timestamp = System.currentTimeMillis();

        switch (goal) {
          case STARTING -> {
            jackhammerTimer.reset();
          }
          case TUNING_CHECKING -> {
            // DO NOTHING!
            jackhammerTimer.reset();
          }
          case REEF_INTAKE_L2 -> {
            // go to elevator state for L2
            elevator.setGoal(ElevatorGoalState.L1_L2_GROUND.getValue() - decreaseHeightL2Algae.get());
            // shoot out cuz algae intake
            if (Math.abs(coralScorer.getCurrent()) > armHoldCurrent.get() ||
                algaeGamepieceState == AlgaeGamepieceState.LOADED ||
                (Constants.currentMode == Mode.SIM
                    && Math.abs(algaeArm.getDistance()
                        - Constants.GeometryConstants.ReefscapeGeometryScoring.armReefIntakeRadsL2
                            .get()) < armErrorBeforeMoveOn.get())) {
              algaeArm.setGoal(algaeArm.holdingState());

              if (algaeGamepieceState != AlgaeGamepieceState.LOADED) {
                // leds.updateLEDState(new LEDState(LEDStates.GIF),
                // LEDConstants.ImageStates.Reef_Algae, 40);
                if (Constants.currentMode == Mode.SIM) {
                  RobotContainer.fieldSimulation.intakeAlgae();
                }
              }
              algaeGamepieceState = AlgaeGamepieceState.LOADED;
            }
            if (algaeGamepieceState == AlgaeGamepieceState.LOADED) {
              coralScorer.setGoal(CoralScorer.Goal.HOLDING);
              algaeArm.setGoal(algaeArm.holdingState());
            } else {
              coralScorer.setGoal(CoralScorer.Goal.EJECTING);
              algaeArm.setGoal(
                  algaeArm.createState(Constants.GeometryConstants.ReefscapeGeometryScoring.armReefIntakeRadsL2.get()));
            }

          }
          case REEF_INTAKE_L3 -> {
            elevator.setGoal(ElevatorGoalState.L3.getValue() - decreaseHeightL3Algae.get());
            // shoot out cuz algae intake
            if (Math.abs(coralScorer.getCurrent()) > armHoldCurrent.get() ||
                algaeGamepieceState == AlgaeGamepieceState.LOADED ||
                (Constants.currentMode == Mode.SIM
                    && Math.abs(algaeArm.getDistance()
                        - Constants.GeometryConstants.ReefscapeGeometryScoring.armReefIntakeRadsL3
                            .get()) < armErrorBeforeMoveOn.get())) {
              algaeArm.setGoal(algaeArm.holdingState());

              if (algaeGamepieceState != AlgaeGamepieceState.LOADED) {
                // leds.updateLEDState(new LEDState(LEDStates.GIF),
                // LEDConstants.ImageStates.Reef_Algae, 40);
                if (Constants.currentMode == Mode.SIM) {
                  RobotContainer.fieldSimulation.intakeAlgae();
                }
              }
              algaeGamepieceState = AlgaeGamepieceState.LOADED;
            }
            if (algaeGamepieceState == AlgaeGamepieceState.LOADED) {
              coralScorer.setGoal(CoralScorer.Goal.HOLDING);
              algaeArm.setGoal(algaeArm.holdingState());
            } else {
              coralScorer.setGoal(CoralScorer.Goal.EJECTING);
              algaeArm.setGoal(
                  algaeArm.createState(Constants.GeometryConstants.ReefscapeGeometryScoring.armReefIntakeRadsL3.get()));

            }
          }
          case IDLE -> {
            hasLockout = false;
            if (Constants.currentMatchState != FRCMatchState.AUTO && Constants.currentMatchState != FRCMatchState.AUTOINIT && Constants.currentMatchState != FRCMatchState.DISABLED){
              hasStarted = false;

            }
            if (algaeGamepieceState == AlgaeGamepieceState.LOADED) {
              coralScorer.setGoal(CoralScorer.Goal.HOLDING);
              algaeArm.setGoal(algaeArm.holdingState());
            }
            jackhammerTimer.reset();
          }
          case AUTO_GENERATE_LEVEL_AIM -> {
            // get the color from the hex string

            if (algaeGamepieceState == AlgaeGamepieceState.LOADED
                && coralGamepieceState == CoralGamepieceState.NONE) {
              coralScorer.setGoal(CoralScorer.Goal.HOLDING);
              algaeArm.setGoal(algaeArm.holdingState());
            }
            if (wantedMacroState == ElevatorGoalState.L1_L2_GROUND) {

              handleScoreAim(wantedMacroState);

            } else if (wantedMacroState == ElevatorGoalState.L3) {

              handleScoreAim(wantedMacroState);

            } else if (wantedMacroState == ElevatorGoalState.L4) {
              handleScoreAim(wantedMacroState);
            }
            /*
             * if (elevator.atGoal(elevatorErrorBeforeMoveOn.get())) {
             * Color targetColor = toColor(colorInputs.colorOutput);
             * ColorMatchResult match = colorMatcher.matchClosestColor(targetColor);
             * 
             * if (match.color == reefPurple && match.confidence > .95) {
             * Logger.recordOutput("SuperStructure/ColorGood", true);
             * seeReef = reefSensorTriggered.calculate(true);
             * } else {
             * Logger.recordOutput("SuperStructure/ColorGood", false);
             * }
             * if (colorInputs.proximityCentimeters > reefDistanceMax.get()) {
             * seeReef = reefSensorTriggered.calculate(true);
             * } else {
             * 
             * }
             * if (!colorInputs.connected) {
             * seeReef = reefSensorTriggered.calculate(false);
             * seeReef = false; // force
             * }
             * }
             */

          }
          case AUTO_GENERATE_LEVEL_FIRE -> {
            seeReef = reefSensorTriggered.calculate(false);
            if (algaeGamepieceState == AlgaeGamepieceState.LOADED) {
              // if in sim, fire it out
              if (Constants.currentMode == Mode.SIM) {
                RobotContainer.fieldSimulation.shootAlgae();
              }
            }
            algaeGamepieceState = AlgaeGamepieceState.NONE;
            if (algaeGamepieceState == AlgaeGamepieceState.LOADED && coralGamepieceState == CoralGamepieceState.NONE) {
              coralScorer.setGoal(CoralScorer.Goal.HOLDING);
              algaeArm.setGoal(algaeArm.holdingState());
            }
            if (wantedMacroState == ElevatorGoalState.L1_L2_GROUND) {
              if (wantedMacroAlgae) {
                handleAlgaeFire(ElevatorGoalState.L1_L2_GROUND,
                    Constants.GeometryConstants.ReefscapeGeometryScoring.armReefIntakeRadsL2.get());
              } else {
                handleScoreFire(wantedMacroState);
              }
            } else if (wantedMacroState == ElevatorGoalState.L3) {
              if (wantedMacroAlgae) {
                handleAlgaeFire(ElevatorGoalState.L3,
                    Constants.GeometryConstants.ReefscapeGeometryScoring.armReefIntakeRadsL3.get());
              } else {
                handleScoreFire(wantedMacroState);
              }
            } else if (wantedMacroState == ElevatorGoalState.L4) {
              handleScoreFire(wantedMacroState);
            }
          }
          case HOPPER_INTAKE -> {
            // force the arm to think the algae is gone since combo'd mech
            if (algaeGamepieceState == AlgaeGamepieceState.LOADED) {
              // if in sim, fire it out
              if (Constants.currentMode == Mode.SIM) {
                RobotContainer.fieldSimulation.shootAlgae();
              }
            }
            algaeGamepieceState = AlgaeGamepieceState.NONE;
            hasSetLeds = true;
            elevator.setGoal(ElevatorGoalState.INTAKING);

            // leds.updateLEDState(new LEDState(LEDStates.GIF),
            // LEDConstants.ImageStates.Coral_Want, 40);

            if (coralGamepieceState == CoralGamepieceState.NONE
                || coralGamepieceState == CoralGamepieceState.BAD_HANDOFF) {
              // hopper.setGoal(Hopper.Goal.INTAKING);
              coralScorer.setGoal(CoralScorer.Goal.INTAKING_CORAL);
              if (algaeGamepieceState == AlgaeGamepieceState.LOADED) {
                // if in sim, fire it out
                if (Constants.currentMode == Mode.SIM) {
                  RobotContainer.fieldSimulation.shootAlgae();
                }
              }
              algaeGamepieceState = AlgaeGamepieceState.NONE; // ejected
              hasStarted = true;
            } else {
              if (!hasStarted && elevator.atGoal(elevatorErrorBeforeMoveOn.get())) {
                startPosRadians = coralScorer.getRadians();
                Logger.recordOutput("SuperStructure/StartingBackFeed", startPosRadians);
                coralGamepieceState = CoralGamepieceState.NONE;
                hasStarted = true;
              }
              if (Math.abs(coralScorer.getRadians() - startPosRadians) < rollRadians.get()) {
                coralScorer.setGoal(CoralScorer.Goal.INTAKING_CORAL);
                if (algaeGamepieceState == AlgaeGamepieceState.LOADED) {
                  // if in sim, fire it out
                  if (Constants.currentMode == Mode.SIM) {
                    RobotContainer.fieldSimulation.shootAlgae();
                  }
                }
                algaeGamepieceState = AlgaeGamepieceState.NONE; // ejected
                // hopper.setGoal(Hopper.Goal.INTAKING);
              } else {
                coralScorer.setGoal(CoralScorer.Goal.IDLING);
                // hopper.setGoal(Hopper.Goal.IDLING);
              }
            }
          }
          case HOPPER_JACKHAMMER -> {
            if (algaeGamepieceState == AlgaeGamepieceState.LOADED && coralGamepieceState == CoralGamepieceState.NONE) {
              coralScorer.setGoal(CoralScorer.Goal.HOLDING);
            }
            jackhammerTimer.start();
            // if elapsed, reset
            if (jackhammerTimer.hasElapsed(jackhammerTime.get() * 2.0)) {
              jackhammerTimer.restart();
            }
            if (coralGamepieceState != CoralGamepieceState.HOPPER_STAGED) {
              // three quarter in, one quarter out.
              /*
               * hopper.setGoal(jackhammerTimer.hasElapsed(jackhammerTime.get() / 2)
               * ? Hopper.Goal.JACKHAMMER_INTAKE
               * : Hopper.Goal.JACKHAMMER_OUTAKE);
               */
              coralScorer.setGoal(jackhammerTimer.hasElapsed(jackhammerTime.get() / 2)
                  ? CoralScorer.Goal.JACKHAMMER_INTAKE
                  : CoralScorer.Goal.JACKHAMMER_OUTAKE);
            } else {
              if (coralScorer.getRadians() < rollRadians.get()) {
                coralScorer.setGoal(CoralScorer.Goal.JACKHAMMER_OUTAKE);
                // hopper.setGoal(Hopper.Goal.INTAKING);
              } else {
                coralScorer.setGoal(CoralScorer.Goal.IDLING);
                // hopper.setGoal(Hopper.Goal.IDLING);
                setGoalCommand(Goal.IDLE);
              }
            }
          }
          case CORAL_FORWARD -> {
            coralScorer.setGoal(CoralScorer.Goal.EJECTING);
            if (Constants.currentMode == Mode.SIM)
              RobotContainer.fieldSimulation.shootCoral();
            coralGamepieceState = CoralGamepieceState.NONE;
          }
          /*
           * case MANUAL_ELEVATOR -> {
           * elevator.reachGoal(Math.abs(RobotContainer.manipController.getLeftY())
           * (StateSpaceConstants.Elevator.elevatorMaxHeight -
           * StateSpaceConstants.Elevator.elevatorMinHeight)
           * + StateSpaceConstants.Elevator.elevatorMinHeight);
           * }
           * case MANUAL_ELEVATOR_CORAL_FORWARD -> {
           * elevator.reachGoal(Math.abs(RobotContainer.manipController.getLeftY())
           * (StateSpaceConstants.Elevator.elevatorMaxHeight -
           * StateSpaceConstants.Elevator.elevatorMinHeight)
           * + StateSpaceConstants.Elevator.elevatorMinHeight);
           * coralScorer.setGoal(CoralScorer.Goal.EJECTING);
           * if (Constants.currentMode == Mode.SIM)
           * RobotContainer.fieldSimulation.shootCoral();
           * coralGamepieceState = CoralGamepieceState.NONE;
           * }
           */
          case PROCESSOR_AIM -> {

            if (!manualElevatorActive)
              elevator.setGoal(ElevatorGoalState.DEFAULT);
            coralScorer.setGoal(CoralScorer.Goal.HOLDING);
          }
          case PROCESSOR_FIRE -> {

            if (!manualElevatorActive)
              elevator.setGoal(ElevatorGoalState.DEFAULT);
            if (elevator.atGoal(elevatorErrorBeforeMoveOn.get()) || manualElevatorActive) {
              coralScorer.setGoal(CoralScorer.Goal.EJECTING_ALGAE);
              if (Constants.currentMode == Mode.SIM) {
                RobotContainer.fieldSimulation.shootCoral();
                RobotContainer.fieldSimulation.shootAlgae();
              }
              coralGamepieceState = CoralGamepieceState.NONE;
              algaeGamepieceState = AlgaeGamepieceState.NONE;
            }
          }
          case QUARTER_IN -> {
            if (!hasLockout) {
              lockoutRads = coralScorer.getRadians();
              hasLockout = true;
            }
            if (Math.abs(coralScorer.getRadians() - lockoutRads) >= driverAdjustment.get()) {
              coralScorer.setGoal(CoralScorer.Goal.IDLING);
            } else {
              coralScorer.setGoal(CoralScorer.Goal.INTAKING_CORAL);
            }
          }
          case QUARTER_OUT -> {
            if (!hasLockout) {
              lockoutRads = coralScorer.getRadians();
              hasLockout = true;
            }
            if (Math.abs(coralScorer.getRadians() - lockoutRads) >= driverAdjustment.get()) {
              coralScorer.setGoal(CoralScorer.Goal.IDLING);
            } else {
              coralScorer.setGoal(CoralScorer.Goal.UNINTAKING_CORAL);
            }
          }
          case GROUND_INTAKE -> {
            if (!manualElevatorActive)
              elevator.setGoal(ElevatorGoalState.DEFAULT);
            if (elevator.atGoal(elevatorErrorBeforeMoveOn.get()) || manualElevatorActive) {
              algaeArm.setGoal(
                  algaeArm.createState(Constants.GeometryConstants.ReefscapeGeometryScoring.armGroundIntakeRads.get()));
              if (coralGamepieceState == CoralGamepieceState.NONE) {
                if (algaeGamepieceState == AlgaeGamepieceState.LOADED) {
                  coralScorer.setGoal(CoralScorer.Goal.HOLDING);
                  algaeArm.setGoal(algaeArm.holdingState());
                } else {
                  coralScorer.setGoal(CoralScorer.Goal.EJECTING);
                  // hopper.setGoal(Hopper.Goal.INTAKING);
                  if (Math.abs(coralScorer.getCurrent()) > armHoldCurrent.get() ||
                      algaeGamepieceState == AlgaeGamepieceState.LOADED ||
                      (Constants.currentMode == Mode.SIM
                          && Math.abs(algaeArm.getDistance()
                              - Constants.GeometryConstants.ReefscapeGeometryScoring.armReefIntakeRadsL3
                                  .get()) < armErrorBeforeMoveOn.get())) {
                    algaeArm.setGoal(algaeArm.holdingState());

                    if (algaeGamepieceState != AlgaeGamepieceState.LOADED) {
                      // leds.updateLEDState(new LEDState(LEDStates.GIF),
                      // LEDConstants.ImageStates.Reef_Algae, 40);
                      if (Constants.currentMode == Mode.SIM) {
                        RobotContainer.fieldSimulation.intakeAlgae();
                      }
                    }
                    algaeGamepieceState = AlgaeGamepieceState.LOADED;
                  }
                }
              } else {
                coralScorer.setGoal(CoralScorer.Goal.IDLING);
                // hopper.setGoal(Hopper.Goal.IDLING);
                setGoalCommand(Goal.IDLE);
              }
            }
            if (Robot.isRed) {
              hasSetLeds = true;

              // leds.updateLEDState(new LEDState(LEDStates.GIF),
              // LEDConstants.ImageStates.Red_Ground_Algae, 100);
            } else {
              hasSetLeds = true;

              // leds.updateLEDState(new LEDState(LEDStates.GIF),
              // LEDConstants.ImageStates.Blue_Ground_Algae, 100);
            }
          }
          case REEF_L2_SCORE_AIM -> handleScoreAim(ElevatorGoalState.L1_L2_GROUND);
          case REEF_L2_SCORE_FIRE -> handleScoreFire(ElevatorGoalState.L1_L2_GROUND);
          case REEF_L2_SCORE_AIM_ALGAE -> handleScoreAim(ElevatorGoalState.L1_L2_GROUND);
          case REEF_L2_SCORE_FIRE_ALGAE -> handleAlgaeFire(ElevatorGoalState.L1_L2_GROUND,
              Constants.GeometryConstants.ReefscapeGeometryScoring.armReefIntakeRadsL2.get());
          case REEF_L3_SCORE_AIM -> handleScoreAim(ElevatorGoalState.L3);
          case REEF_L3_SCORE_FIRE -> handleScoreFire(ElevatorGoalState.L3);
          case REEF_L3_SCORE_AIM_ALGAE -> handleScoreAim(ElevatorGoalState.L3);
          case REEF_L3_SCORE_FIRE_ALGAE -> handleAlgaeFire(ElevatorGoalState.L3,
              Constants.GeometryConstants.ReefscapeGeometryScoring.armReefIntakeRadsL3.get());
          case REEF_L4_SCORE_AIM -> handleScoreAim(ElevatorGoalState.L4);
          case REEF_L4_SCORE_FIRE -> handleScoreFire(ElevatorGoalState.L4);
          case NET_AIM -> {
            // presume we have it, hold it.
            coralScorer.setGoal(CoralScorer.Goal.HOLDING);
            elevator.setGoal(ElevatorGoalState.NET);
            algaeArm.runVolts(backVolts.get());
          }
          case NET_FIRE -> {
            elevator.setGoal(ElevatorGoalState.NET);
            coralScorer.setGoal(CoralScorer.Goal.EJECTING_ALGAE);
            algaeArm.runVolts(backVolts.get());
            // if within elevator move arm
            if (elevator.atGoal(elevatorErrorBeforeMoveOn.get())) {
              algaeArm.runVolts(backVolts.get());
              coralScorer.setGoal(CoralScorer.Goal.EJECTING_ALGAE);
              if (algaeArm.isAtState(armErrorBeforeMoveOn.get())) {
                coralScorer.setGoal(CoralScorer.Goal.EJECTING_ALGAE);
                if (Constants.currentMode == Mode.SIM)
                  RobotContainer.fieldSimulation.shootCoral();
                coralGamepieceState = CoralGamepieceState.NONE;
                if (algaeGamepieceState == AlgaeGamepieceState.LOADED) {
                  // if in sim, fire it out
                  if (Constants.currentMode == Mode.SIM) {
                    RobotContainer.fieldSimulation.shootAlgae();
                  }
                }
                algaeGamepieceState = AlgaeGamepieceState.NONE;
              }

            }
          }
          case ONE_METER -> {
            elevator.setGoal(ElevatorGoalState.ONE_METER);
          }
          default -> throw new IllegalArgumentException("Unexpected value: " + goal);
        }
      }
    }

    if (Constants.currentMatchState == FRCMatchState.DISABLED) {
      hasSetLeds = true;
      if (ledStateTimer.hasElapsed(5)) {
        ledStateTimer.reset();
        sponsorIndex += 1;
        if (sponsorIndex == 16) {
          sponsorIndex = 0;
        }
      }
      // ImageStates image = ImageStates.values()[sponsorIndex];
      // leds.updateLEDState(new LEDState(LEDStates.GIF), image, 100);
      /*
       * if (RobotContainer.allSystemsOK()) {
       * if (ledStateTimer.hasElapsed(10)) {
       * ledStateTimer.reset();
       * randomDisabledState = (int) (Math.random() * 9); // 0, 1, 2, 3, 4, 5, 6, 7, 8
       * }
       * switch (randomDisabledState) {
       * case 0:
       * case 1:
       * leds.updateLEDState(new LEDState(LEDStates.GIF),
       * LEDConstants.ImageStates.Robot_Off, 1000 / 2);
       * break;
       * case 2:
       * case 3:
       * if (Robot.isRed) {
       * leds.updateLEDState(new LEDState(LEDStates.GIF),
       * LEDConstants.ImageStates.Red_Alliance, 1000 / 2);
       * } else {
       * leds.updateLEDState(new LEDState(LEDStates.GIF),
       * LEDConstants.ImageStates.Blue_Alliance, 1000 / 2);
       * }
       * break;
       * case 4:
       * case 5:
       * leds.updateLEDState(new LEDState(LEDStates.GIF),
       * LEDConstants.ImageStates.Number135, 1000 / 2);
       * break;
       * case 6:
       * leds.updateLEDState(new LEDState(LEDStates.WAVE2), LEDConstants.goldRGB,
       * LEDConstants.disabledRGB, 2000);
       * break;
       * case 7:
       * leds.updateLEDState(new LEDState(LEDStates.RAINBOW), 2000);
       * break;
       * case 8:
       * leds.updateLEDState(new LEDState(LEDStates.GIF),
       * LEDConstants.ImageStates.Robot_Off, 1000 / 2);
       * break;
       * }
       * } else {
       * leds.updateLEDState(new LEDState(LEDStates.GIF),
       * LEDConstants.ImageStates.Error, 60);
       * }
       */

    }
    if (!hasSetLeds) {
      // Check for high speed
      ChassisSpeeds speeds = RobotContainer.drivetrainS.getChassisSpeeds();
      double translationalSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
      double rotationalSpeed = speeds.omegaRadiansPerSecond;
      if (translationalSpeed > DriveConstants.kMaxSpeedMetersPerSecond * .7
          || rotationalSpeed > DriveConstants.kMaxTurningSpeedRadPerSec * .7) {
        if (Robot.isRed) {
          // leds.updateLEDState(new LEDState(LEDStates.GIF),
          // LEDConstants.ImageStates.High_Speed_Red, 100);
        } else {
          // leds.updateLEDState(new LEDState(LEDStates.GIF),
          // LEDConstants.ImageStates.High_Speed_Blue, 100);
        }
      } else {
        if (ledStateTimer.hasElapsed(5)) {
          ledStateTimer.reset();
          sponsorIndex += 1;
          if (sponsorIndex > 15) {
            sponsorIndex = 0;
          }
        }
        // ImageStates image = ImageStates.values()[sponsorIndex];
        // leds.updateLEDState(new LEDState(LEDStates.GIF), image, 350);
        // leds.updateLEDState(new LEDState(LEDStates.GIF),
        // LEDConstants.ImageStates.Logo, 100);
      }
    }
    if (manualElevatorActive) {
      // get the two triggers from robot container
      // if the right trigger is pressed, increase the position by velocity * delta
      // time (.02)
      // if the left trigger is pressed, decrease the position by velocity * delta
      // time (.02)
      if (RobotContainer.manualElevatorUp.getAsBoolean()) {
        elevator.setGoal(elevator.getGoalMeters() + manualElevatorSpeed.get() * .02);
      } else if (RobotContainer.manualElevatorDown.getAsBoolean()) {
        elevator.setGoal(elevator.getGoalMeters() - manualElevatorSpeed.get() * .02);
      }
    }
    // coralScorer.periodic();
    // leds.periodic();
    elevator.periodic();
    // hopper.periodic();
    algaeArm.periodic();

    Logger.recordOutput("SuperStructure/TimeOnAlgaeGamePieceState", timeOnAlgaeGamepieceStateTimer.get());
    Logger.recordOutput("SystemStatus/Periodic/SuperStructureUpdateMS", System.currentTimeMillis() - timestamp);

  }

  @AutoLogOutput
  public boolean isTouchingNote() {
    return coralGamepieceState == CoralGamepieceState.HOPPER_STAGED;
  }

  public Command setGoalCommand(Goal goal) {
    return startEnd(() -> {
      if (canUpdateGoal)
        this.goal = goal;
    }, () -> {
      if (canUpdateGoal)
        this.goal = Goal.IDLE;
    })
        .withName("SuperStructure " + goal);
  }

  public Command setGoalCommand(Goal goal, boolean forceSet) {
    canUpdateGoal = true;
    return startEnd(() -> {
      this.goal = goal;
    }, () -> {
      this.goal = Goal.IDLE;
    })
        .withName("SuperStructure " + goal);
  }

  @Override
  public List<ParentDevice> getOrchestraDevices() {
    List<ParentDevice> devices = new ArrayList<>();
    devices.addAll(coralScorer.getOrchestraDevices());
    devices.addAll(elevator.getOrchestraDevices());
    // devices.addAll(hopper.getOrchestraDevices());
    return devices;
  }

  @Override
  public double getCurrent() {
    return elevator.getCurrent() // + hopper.getCurrent()
        + coralScorer.getCurrent();
  }

  @Override
  public HashMap<String, Double> getTemps() {
    List<HashMap<String, Double>> maps = List.of(
        coralScorer.getTemps(),
        elevator.getTemps()
    /* hopper.getTemps() */);
    return RobotContainer.combineMaps(maps);
  }

  @Override
  public void setCurrentLimit(int amps) {
    throw new UnsupportedOperationException(
        "Unimplemented method 'setCurrentLimit' for ALL superstructure. Set each subsystem instead.");
  }

  @Override
  protected Command systemCheckCommand() {
    return Commands.none(); // The main Structure has no command.
  }
}