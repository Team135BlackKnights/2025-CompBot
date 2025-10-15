package frc.robot.commands.drive;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.Constants.TuningConstants;
import frc.robot.Constants.GeometryConstants.ReefscapeGeometryScoring.BranchScoreLocation;
import frc.robot.subsystems.drive.DrivetrainS;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.drive.FastSwerve.Swerve;
import frc.robot.utils.LoggableTunedNumber;

public class DriveAlongFace extends Command {
    private final DrivetrainS drive;
    private final double time;
    private final BranchScoreLocation branch;
    private final boolean isLeft;
    private boolean isDrivingTowardsBranch = true;
    private static LoggableTunedNumber reefCurrent = new LoggableTunedNumber("ReefCurrent", 20,
            TuningConstants.isTuningPID);
    private static LoggableTunedNumber lateralSpeed = new LoggableTunedNumber("DriveAlongFace/LateralSpeed", 2,
            TuningConstants.isTuningPID);
    private static LoggableTunedNumber reefSpeed = new LoggableTunedNumber("DriveAlongFace/ReefSpeed", .5,
            TuningConstants.isTuningPID);
    private static boolean isFinished = false;
    private static Rotation2d radsSideways = new Rotation2d(Math.PI / 2);
    private static Timer timer = new Timer();
    public DriveAlongFace(DrivetrainS drive, double time, boolean isLeft, BranchScoreLocation branch) {
        this.drive = drive;
        this.time = time;
        this.isLeft = isLeft;
        this.branch = branch;
        addRequirements(drive);
    }

    @Override
    public void initialize() {
        isFinished = false;
        isDrivingTowardsBranch = true;
        timer.reset();
        timer.start();
    }

    /**
     * Goes 'left' a given offset.
     * 
     * @param location
     * @param normalPose
     * @param offset
     * @return
     */
    Pose2d offsetPose(BranchScoreLocation location, Pose2d normalPose, double offset) {
        switch (location) {
            case BRANCH_ONE:
                if (Robot.isRed) {
                    return new Pose2d(normalPose.getX(),
                            normalPose.getY() - offset, normalPose.getRotation());
                }
                return new Pose2d(normalPose.getX(),
                        normalPose.getY() + offset, normalPose.getRotation());

            case BRANCH_TWO:
                // Add offset LEFTWARDS of the normalPose provided, being sure to account for
                // the fact the pose is at a Math.pi/3 angle.
                if (Robot.isRed) {
                    return new Pose2d(normalPose.getX() - (offset * Math.cos(Math.PI / 3)),
                            normalPose.getY() - (0 * Math.sin(Math.PI / 3)), normalPose.getRotation());
                }
                return new Pose2d(normalPose.getX() + (offset * Math.cos(Math.PI / 3)),
                        normalPose.getY() + (0 * Math.sin(Math.PI / 3)), normalPose.getRotation());
            case BRANCH_THREE:
                if (Robot.isRed) {
                    return new Pose2d(normalPose.getX() - (offset * Math.cos(Math.PI / 3)),
                            normalPose.getY() - (0 * Math.sin(Math.PI / 3)), normalPose.getRotation());
                }
                return new Pose2d(normalPose.getX() + (offset * Math.cos(Math.PI / 3)),
                        normalPose.getY() + (0 * Math.sin(Math.PI / 3)), normalPose.getRotation());
            case BRANCH_FOUR:
                if (Robot.isRed) {
                    return new Pose2d(normalPose.getX() + (offset * Math.cos(2 * Math.PI / 3)),
                            normalPose.getY() + (0 * Math.sin(2 * Math.PI / 3)), normalPose.getRotation());
                }
                return new Pose2d(normalPose.getX() - (offset * Math.cos(2 * Math.PI / 3)),
                        normalPose.getY() - (0 * Math.sin(2 * Math.PI / 3)), normalPose.getRotation());
            case BRANCH_FIVE:
                if (Robot.isRed) {
                    return new Pose2d(normalPose.getX() + (offset * Math.cos(2 * Math.PI / 3)),
                            normalPose.getY() + (0 * Math.sin(2 * Math.PI / 3)), normalPose.getRotation());
                }
                return new Pose2d(normalPose.getX() - (offset * Math.cos(2 * Math.PI / 3)),
                        normalPose.getY() - (0 * Math.sin(2 * Math.PI / 3)), normalPose.getRotation());
            case BRANCH_SIX:
                if (Robot.isRed) {
                    return new Pose2d(normalPose.getX(),
                            normalPose.getY() + offset, normalPose.getRotation());
                }
                return new Pose2d(normalPose.getX(),
                        normalPose.getY() - offset, normalPose.getRotation());
            case BRANCH_SEVEN:
                if (Robot.isRed) {
                    return new Pose2d(normalPose.getX(),
                            normalPose.getY() + offset, normalPose.getRotation());
                }
                return new Pose2d(normalPose.getX(),
                        normalPose.getY() - offset, normalPose.getRotation());
            case BRANCH_EIGHT:
            if (Robot.isRed) {
                return new Pose2d(normalPose.getX() - (offset * Math.cos(-2*Math.PI / 3)),
                        normalPose.getY() - (0 * Math.sin(-2*Math.PI / 3)), normalPose.getRotation());
            }
            return new Pose2d(normalPose.getX() + (offset * Math.cos(-2*Math.PI / 3)),
                    normalPose.getY() + (0 * Math.sin(-2*Math.PI / 3)), normalPose.getRotation());
            case BRANCH_NINE:
            if (Robot.isRed) {
                return new Pose2d(normalPose.getX() - (offset * Math.cos(-2*Math.PI / 3)),
                        normalPose.getY() - (0 * Math.sin(-2*Math.PI / 3)), normalPose.getRotation());
            }
            return new Pose2d(normalPose.getX() + (offset * Math.cos(-2*Math.PI / 3)),
                    normalPose.getY() + (0 * Math.sin(-2*Math.PI / 3)), normalPose.getRotation());
            case BRANCH_TEN:
            if (Robot.isRed) {
                return new Pose2d(normalPose.getX() - (offset * Math.cos(2 * Math.PI / 3)),
                        normalPose.getY()-(0 * Math.sin(2 * Math.PI / 3)), normalPose.getRotation());
            }
            return new Pose2d(normalPose.getX() +(offset * Math.cos(2 * Math.PI / 3)),
                    normalPose.getY() + (0 * Math.sin(2 * Math.PI / 3)), normalPose.getRotation());
            case BRANCH_ELEVEN:
            if (Robot.isRed) {
                return new Pose2d(normalPose.getX() - (offset * Math.cos(2 * Math.PI / 3)),
                        normalPose.getY() - (0 * Math.sin(2 * Math.PI / 3)), normalPose.getRotation());
            }
            return new Pose2d(normalPose.getX() +(offset * Math.cos(2 * Math.PI / 3)),
                    normalPose.getY() + (0 * Math.sin(2 * Math.PI / 3)), normalPose.getRotation());
            case BRANCH_TWELVE:
                if (Robot.isRed) {
                    return new Pose2d(normalPose.getX(),
                            normalPose.getY() - offset, normalPose.getRotation());
                }
                return new Pose2d(normalPose.getX(),
                        normalPose.getY() + offset, normalPose.getRotation());
            default:
                throw new IllegalArgumentException("Unknown branch");
        }
    }
    public static boolean isPastLine(Pose2d pointSlopeWithAngle, Translation2d robotPose, boolean isLeft) {
        double theta = pointSlopeWithAngle.getRotation().getRadians();
        double x0 = pointSlopeWithAngle.getX();
        double y0 = pointSlopeWithAngle.getY();
        double robotX = robotPose.getX();
        double robotY = robotPose.getY();

        // Vector from base point to robot
        double deltaX = robotX - x0;
        double deltaY = robotY - y0;

        // Perpendicular vector to the line (pointing left)
        double perpX = -Math.sin(theta);
        double perpY = Math.cos(theta);

        // Compute dot product with perpendicular vector
        double side = (deltaX * perpX) + (deltaY * perpY);

        // Log for debugging
        Logger.recordOutput("Logger/Side Value",side);

        // Determine if the robot is on the correct side
        return isLeft ? side > 0 : side <0;
    }
    @Override
    public void execute() {
        double flipIfLeft = isLeft ? 1 : -1;
        // TODO: add rotaiton controller?
        // add .5 meters per second ON THAT VECTOR to the total vector of the robot
        if (((Swerve) drive).getAvgCurrent() > reefCurrent.get()) {
            isDrivingTowardsBranch = true;
        }
        double xVal = flipIfLeft * lateralSpeed.get() * radsSideways.getCos();
        double yVal = flipIfLeft * lateralSpeed.get() * radsSideways.getSin();
        if (isDrivingTowardsBranch) {
            xVal += reefSpeed.get();
        }
        ChassisSpeeds totalVector = new ChassisSpeeds(
                xVal, yVal, 0);

        drive.setChassisSpeeds(totalVector);
        // if going left, if the robot is to the left of the branch at the angle, stop
        System.out.println("Checking");

        if (isLeft) {
            Pose2d branchPose = branch.getPose(RobotContainer.superStructure.getWantedMacroState());

            Pose2d offsetPose = offsetPose(branch, branchPose, time);
            Logger.recordOutput("Testing/OffsetPose", offsetPose);
            // Calculate if we are to the left of a line intersecting that point at that
            // angle.
            if (isPastLine(offsetPose, drive.getPose().getTranslation(), isLeft)){
                isFinished = true;
            }
        } else {
            Pose2d branchPose = branch.getPose(RobotContainer.superStructure.getWantedMacroState());
            Pose2d offsetPose = offsetPose(branch, branchPose, -time);
            Logger.recordOutput("Testing/OffsetPose", offsetPose);

            // Calculate if we are to the left of a line intersecting that point at that
            // angle.
            if (isPastLine(offsetPose, drive.getPose().getTranslation(), isLeft)){
                isFinished = true;
            }
        }
        /*
         * if (Math.abs(drive.getPose().getTranslation().getDistance(
         * branch.getPose(RobotContainer.superStructure.getWantedMacroState()).
         * getTranslation())) > time) {
         * isFinished = true;
         * }
         */

        /*
         * if (timer.hasElapsed(time)) {
         * isFinished = true;
         * }
         */

    }

    @Override
    public void end(boolean interrupted) {
        drive.stopModules();
    }

    @Override
    public boolean isFinished() {
        return isFinished;
    }
}