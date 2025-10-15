// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.robot;

import java.util.HashMap;
import java.util.Map;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;
import frc.robot.subsystems.dynamicElevator.DynamicElevator.ElevatorGoalState;
import frc.robot.utils.GeomUtil;
import frc.robot.utils.LoggableTunedNumber;
import frc.robot.utils.drive.DriveConstants;

/**
 * Anything for the e n t i r e robot goes here. Specific constants go under
 * Utils, and their respective folder for Merge purposes.
 */
public final class Constants {
	public static Mode currentMode;

	public static enum Mode {
		/** Running on a real robot. */
		REAL,
		/** Running a physics simulator. */
		SIM,
		/** Replaying from a log file. */
		REPLAY
	}

	// FRCMatchState of the robot
	public static final boolean isCompetition = false;
	public static FRCMatchState currentMatchState = FRCMatchState.DISABLED;
	public static final boolean logBatteryPercent = false;
	static {
		// MUST BE "AT EVENT" TO REPLAY!
		if (isCompetition) {
			if (Robot.isReal()) {
				currentMode = Mode.REAL;
			} else {
				currentMode = Mode.REPLAY;
			}
		} else {
			if (Robot.isReal()) {
				currentMode = Mode.REAL;
			}
			if (Robot.isSimulation()) {
				currentMode = Mode.SIM;
			}
		}
	}

	/**
	 * Allows the robot to utilize switch statements to efficiently figure out
	 * the match period it's in. The current FRCMatchState is stored in
	 * currentMatchState. Use .name() to get the FRCMatchState as a String
	 */
	public static enum FRCMatchState {
		// Very beginning of test mode
		TESTINIT,
		// When test mode is running
		TEST,
		// Very beginning of auto
		AUTOINIT,
		// Throughout auto
		AUTO,
		// Very beginning of Teleop (Until Endgame)
		TELEOPINIT,
		// Throughout Teleop (Until Endgame)
		TELEOP,
		// Very beginning of Endgame (20 seconds left)
		ENDGAMEINIT,
		// Throughout Endgame
		ENDGAME,
		// When robot is disabled (Default State)
		DISABLED,
		// Runs when the match is over (after endgame)
		MATCHOVER
	}

	public static enum EncoderType {
		NO_ATTACHED_ENCODER,
		DUTY_CYCLE,
		CTRE,
		THRIFTY_ABSOLUTE,
		REV_ABSOLUTE,
		REV_ANALOG
	}

	public static int PowerDistributionID = 1;

	// put datalog constants IN THE UTIL FOR THAT FILE.
	public static Map<Integer, String> manCanIdsToNames() {
		HashMap<Integer, String> map = new HashMap<>();
		// this has to be adjusted for every block branch added!
		map.put(DriveConstants.kBackLeftDrivePort, "backLeftDrive");
		map.put(DriveConstants.kBackLeftTurningPort, "backLeftTurn");
		map.put(DriveConstants.kBackRightDrivePort, "backRightDrive");
		map.put(DriveConstants.kBackRightTurningPort, "backRightTurn");
		map.put(DriveConstants.kFrontLeftDrivePort, "frontLeftDrive");
		map.put(DriveConstants.kFrontLeftTurningPort, "frontLeftTurn");
		map.put(DriveConstants.kFrontRightDrivePort, "frontRightDrive");
		map.put(DriveConstants.kFrontRightTurningPort, "frontRightTurn");
		return map;
	}

	public static class GeometryConstants {
		public static final double shotSpeed = 15;
		public static final double intakeSpeed = 3;
		public static double intakeOffset = Units.inchesToMeters(17.5);
		public static double ObjectDistanceZeroSpeed = Units.inchesToMeters(12);
		public static final Transform3d hopperStartTransform = new Transform3d(-Units.inchesToMeters(20),
				-Units.inchesToMeters(2), Units.inchesToMeters(40), new Rotation3d(0, 0, -Math.PI / 2));
		public static final Transform3d hopperMiddleTransform = new Transform3d(-Units.inchesToMeters(10),
				-Units.inchesToMeters(5), Units.inchesToMeters(36.25), new Rotation3d(0, 0, -Math.PI / 6));
		public static final Transform3d hopperTransform = new Transform3d(0, -Units.inchesToMeters(9),
				Units.inchesToMeters(36.25), new Rotation3d(0, 0, 0.0));
		// Intake position compared to the robot
		public static final Transform3d coralScorerTransform = new Transform3d(0.14, -0.015,
				0.16, new Rotation3d(0, Units.degreesToRadians(22), 0));

		public static LoggableTunedNumber branchOneX = new LoggableTunedNumber("BranchPositions/BranchOneX", 3.18,
				TuningConstants.isTuningReefPoses),
				branchOneY = new LoggableTunedNumber("BranchPositions/BranchOneY", 4.35, 
						TuningConstants.isTuningReefPoses),
				branchTwoX = new LoggableTunedNumber("BranchPositions/BranchTwoX", 3.85,
						TuningConstants.isTuningReefPoses),
				branchTwoY = new LoggableTunedNumber("BranchPositions/BranchTwoY", 5.14,//5.19sim 5.1real
						TuningConstants.isTuningReefPoses),
				branchThreeX = new LoggableTunedNumber("BranchPositions/BranchThreeX", 4.13, 
						TuningConstants.isTuningReefPoses),
				branchThreeY = new LoggableTunedNumber("BranchPositions/BranchThreeY", 5.33, //5.35 sim 5.13 real
						TuningConstants.isTuningReefPoses),
				branchFourX = new LoggableTunedNumber("BranchPositions/BranchFourX", 5.165,//5.2 sim 5.1 real
						TuningConstants.isTuningReefPoses),
				branchFourY = new LoggableTunedNumber("BranchPositions/BranchFourY", 5.125,//5.1 sim 5.17 real
						TuningConstants.isTuningReefPoses),
				branchFiveX = new LoggableTunedNumber("BranchPositions/BranchFiveX", 5.42,//5.45 sim 5.51 real
						TuningConstants.isTuningReefPoses),
				branchFiveY = new LoggableTunedNumber("BranchPositions/BranchFiveY", 4.95,//4.95 sim 4.88 real
						TuningConstants.isTuningReefPoses),
				branchSixX = new LoggableTunedNumber("BranchPositions/BranchSixX", 5.78,
						TuningConstants.isTuningReefPoses),
				branchSixY = new LoggableTunedNumber("BranchPositions/BranchSixY", 4.02,//3.97 sim 4.03 real
						TuningConstants.isTuningReefPoses),
				branchSevenX = new LoggableTunedNumber("BranchPositions/BranchSevenX", 5.78,
						TuningConstants.isTuningReefPoses),
				branchSevenY = new LoggableTunedNumber("BranchPositions/BranchSevenY", 3.68,//3.63 sim 3.68 real
						TuningConstants.isTuningReefPoses),
				branchEightX = new LoggableTunedNumber("BranchPositions/BranchEightX", 5.13,//5.08 sim 5.17 real
						TuningConstants.isTuningReefPoses),
				branchEightY = new LoggableTunedNumber("BranchPositions/BranchEightY", 2.9,
						TuningConstants.isTuningReefPoses),
				branchNineX = new LoggableTunedNumber("BranchPositions/BranchNineX", 4.85,//4.81 sim 4.94 real
						TuningConstants.isTuningReefPoses),
				branchNineY = new LoggableTunedNumber("BranchPositions/BranchNineY", 2.735,
						TuningConstants.isTuningReefPoses),
				branchTenX = new LoggableTunedNumber("BranchPositions/BranchTenX", 3.82,//3.78 sim 3.9 real
						TuningConstants.isTuningReefPoses),
				branchTenY = new LoggableTunedNumber("BranchPositions/BranchTenY", 2.91,//2.93 sim 2.79 real
						TuningConstants.isTuningReefPoses),
				branchElevenX = new LoggableTunedNumber("BranchPositions/BranchElevenX", 3.54,//3.49 sim 3.51 real
						TuningConstants.isTuningReefPoses),
				branchElevenY = new LoggableTunedNumber("BranchPositions/BranchElevenY", 3.06,//3.1 sim 3.05 real
						TuningConstants.isTuningReefPoses),
				branchTwelveX = new LoggableTunedNumber("BranchPositions/BranchTwelveX", 3.18,//3.18 sim 3.17 real
						TuningConstants.isTuningReefPoses),
				branchTwelveY = new LoggableTunedNumber("BranchPositions/BranchTwelveY",4.03,//4.09 sim 4 real
						TuningConstants.isTuningReefPoses),
				L3AdjusterX = new LoggableTunedNumber("BranchPositions/L3AdjusterX", 0.0,
						TuningConstants.isTuningReefPoses),
				L3AdjusterY = new LoggableTunedNumber("BranchPositions/L3AdjusterY", 0.0,
						TuningConstants.isTuningReefPoses),
				L4AdjusterX = new LoggableTunedNumber("BranchPositions/L4AdjusterX", 0, //0 for sim -0.04 for real
						TuningConstants.isTuningReefPoses),
				L4AdjusterY = new LoggableTunedNumber("BranchPositions/L4AdjusterY",.0,
						TuningConstants.isTuningReefPoses);
		public static LoggableTunedNumber[][] branchXYCoords = {
			{branchOneX,branchOneY},
			{branchTwoX,branchTwoY},
			{branchThreeX,branchThreeY},
			{branchFourX,branchFourY},
			{branchFiveX,branchFiveY},
			{branchSixX,branchSixY},
			{branchSevenX,branchSevenY},
			{branchEightX,branchEightY},
			{branchNineX,branchNineY},
			{branchTenX,branchTenY},
			{branchElevenX, branchElevenY},
			{branchTwelveX, branchTwelveY}};
		public static class ReefscapeGeometryScoring {
			public enum BranchScoreLocation {
				BRANCH_ONE(new Rotation2d()),
				BRANCH_TWO(new Rotation2d(-Math.PI / 3)),
				BRANCH_THREE(new Rotation2d(-Math.PI / 3)),
				BRANCH_FOUR(new Rotation2d((-2.0 / 3) * Math.PI)),
				BRANCH_FIVE(new Rotation2d((-2.0 / 3) * Math.PI)),
				BRANCH_SIX(new Rotation2d(Math.PI)),
				BRANCH_SEVEN(new Rotation2d(Math.PI)),
				BRANCH_EIGHT(new Rotation2d((2.0 / 3) * Math.PI)),
				BRANCH_NINE(new Rotation2d((2.0 / 3) * Math.PI)),
				BRANCH_TEN(new Rotation2d(Math.PI / 3)),
				BRANCH_ELEVEN(new Rotation2d(Math.PI / 3)),
				BRANCH_TWELVE(new Rotation2d());

				private final Rotation2d rotation;

				BranchScoreLocation(Rotation2d rotation) {
					this.rotation = rotation;
				}

				public Pose2d getPose(ElevatorGoalState goalHeight) {
					switch (this) {
						case BRANCH_ONE:
							if (goalHeight == ElevatorGoalState.L3) {
								return GeomUtil.apply(new Pose2d(branchOneX.get() + L3AdjusterX.get(),
										branchOneY.get() + L3AdjusterY.get(), rotation), false);
							} else if (goalHeight == ElevatorGoalState.L4) {
								return GeomUtil.apply(new Pose2d(branchOneX.get() + L4AdjusterX.get(),
										branchOneY.get() + L4AdjusterY.get(), rotation), false);
							} else {
								return GeomUtil.apply(new Pose2d(branchOneX.get(), branchOneY.get(), rotation), false);
							}
						case BRANCH_TWO:
							// use the rotation, shift it where the front is relatively according to level
							// add on the vectpr
							if (goalHeight == ElevatorGoalState.L3) {
								double x = branchTwoX.get() + (L3AdjusterX.get() * Math.cos(rotation.getRadians()));
								double y = branchTwoY.get() + (L3AdjusterY.get() * Math.sin(rotation.getRadians()));
								return GeomUtil.apply(new Pose2d(x, y, rotation), false);
							} else if (goalHeight == ElevatorGoalState.L4) {
								double x = branchTwoX.get() + (L4AdjusterX.get() * Math.cos(rotation.getRadians()));
								double y = branchTwoY.get() + (L4AdjusterY.get() * Math.sin(rotation.getRadians()));
								return GeomUtil.apply(new Pose2d(x, y, rotation), false);
							} else {
								return GeomUtil.apply(new Pose2d(branchTwoX.get(), branchTwoY.get(), rotation), false);
							}
						case BRANCH_THREE:
							if (goalHeight == ElevatorGoalState.L3) {
								double x = branchThreeX.get() + (L3AdjusterX.get() * Math.cos(rotation.getRadians()));
								double y = branchThreeY.get() + (L3AdjusterY.get() * Math.sin(rotation.getRadians()));
								return GeomUtil.apply(new Pose2d(x, y, rotation), false);
							} else if (goalHeight == ElevatorGoalState.L4) {
								double x = branchThreeX.get() + (L4AdjusterX.get() * Math.cos(rotation.getRadians()));
								double y = branchThreeY.get() + (L4AdjusterY.get() * Math.sin(rotation.getRadians()));
								return GeomUtil.apply(new Pose2d(x, y, rotation), false);
							} else {
								return GeomUtil.apply(new Pose2d(branchThreeX.get(), branchThreeY.get(), rotation),
										false);
							}
						case BRANCH_FOUR:
							if (goalHeight == ElevatorGoalState.L3) {
								double x = branchFourX.get() + (L3AdjusterX.get() * Math.cos(rotation.getRadians()));
								double y = branchFourY.get() + (L3AdjusterY.get() * Math.sin(rotation.getRadians()));
								return GeomUtil.apply(new Pose2d(x, y, rotation), false);
							} else if (goalHeight == ElevatorGoalState.L4) {
								double x = branchFourX.get() + (L4AdjusterX.get() * Math.cos(rotation.getRadians()));
								double y = branchFourY.get() + (L4AdjusterY.get() * Math.sin(rotation.getRadians()));
								return GeomUtil.apply(new Pose2d(x, y, rotation), false);
							} else {
								return GeomUtil.apply(new Pose2d(branchFourX.get(), branchFourY.get(), rotation),
										false);
							}
						case BRANCH_FIVE:
							if (goalHeight == ElevatorGoalState.L3) {
								double x = branchFiveX.get() + (L3AdjusterX.get() * Math.cos(rotation.getRadians()));
								double y = branchFiveY.get() + (L3AdjusterY.get() * Math.sin(rotation.getRadians()));
								return GeomUtil.apply(new Pose2d(x, y, rotation), false);
							} else if (goalHeight == ElevatorGoalState.L4) {
								double x = branchFiveX.get() + (L4AdjusterX.get() * Math.cos(rotation.getRadians()));
								double y = branchFiveY.get() + (L4AdjusterY.get() * Math.sin(rotation.getRadians()));
								return GeomUtil.apply(new Pose2d(x, y, rotation), false);
							} else {
								return GeomUtil.apply(new Pose2d(branchFiveX.get(), branchFiveY.get(), rotation),
										false);
							}
						case BRANCH_SIX:
							if (goalHeight == ElevatorGoalState.L3) {
								return GeomUtil.apply(new Pose2d(branchSixX.get() - L3AdjusterX.get(),
										branchSixY.get() - L3AdjusterY.get(), rotation), false);
							} else if (goalHeight == ElevatorGoalState.L4) {
								return GeomUtil.apply(new Pose2d(branchSixX.get() - L4AdjusterX.get(),
										branchSixY.get() - L4AdjusterY.get(), rotation), false);
							} else {
								return GeomUtil.apply(new Pose2d(branchSixX.get(), branchSixY.get(), rotation), false);
							}
						case BRANCH_SEVEN:
							if (goalHeight == ElevatorGoalState.L3) {
								return GeomUtil.apply(new Pose2d(branchSevenX.get() - L3AdjusterX.get(),
										branchSevenY.get() - L3AdjusterY.get(), rotation), false);
							} else if (goalHeight == ElevatorGoalState.L4) {
								return GeomUtil.apply(new Pose2d(branchSevenX.get() - L4AdjusterX.get(),
										branchSevenY.get() - L4AdjusterY.get(), rotation), false);
							} else {
								return GeomUtil.apply(new Pose2d(branchSevenX.get(), branchSevenY.get(), rotation),
										false);
							}
						case BRANCH_EIGHT:
							if (goalHeight == ElevatorGoalState.L3) {
								double x = branchEightX.get() + (L3AdjusterX.get() * Math.cos(rotation.getRadians()));
								double y = branchEightY.get() + (L3AdjusterY.get() * Math.sin(rotation.getRadians()));
								return GeomUtil.apply(new Pose2d(x, y, rotation), false);
							} else if (goalHeight == ElevatorGoalState.L4) {
								double x = branchEightX.get() + (L4AdjusterX.get() * Math.cos(rotation.getRadians()));
								double y = branchEightY.get() + (L4AdjusterY.get() * Math.sin(rotation.getRadians()));
								return GeomUtil.apply(new Pose2d(x, y, rotation), false);
							} else {
								return GeomUtil.apply(new Pose2d(branchEightX.get(), branchEightY.get(), rotation),
										false);
							}
						case BRANCH_NINE:
							if (goalHeight == ElevatorGoalState.L3) {
								double x = branchNineX.get() + (L3AdjusterX.get() * Math.cos(rotation.getRadians()));
								double y = branchNineY.get() + (L3AdjusterY.get() * Math.sin(rotation.getRadians()));
								return GeomUtil.apply(new Pose2d(x, y, rotation), false);
							} else if (goalHeight == ElevatorGoalState.L4) {
								double x = branchNineX.get() + (L4AdjusterX.get() * Math.cos(rotation.getRadians()));
								double y = branchNineY.get() + (L4AdjusterY.get() * Math.sin(rotation.getRadians()));
								return GeomUtil.apply(new Pose2d(x, y, rotation), false);
							} else {
								return GeomUtil.apply(new Pose2d(branchNineX.get(), branchNineY.get(), rotation),
										false);
							}
						case BRANCH_TEN:
							if (goalHeight == ElevatorGoalState.L3) {
								double x = branchTenX.get() + (L3AdjusterX.get() * Math.cos(rotation.getRadians()));
								double y = branchTenY.get() + (L3AdjusterY.get() * Math.sin(rotation.getRadians()));
								return GeomUtil.apply(new Pose2d(x, y, rotation), false);
							} else if (goalHeight == ElevatorGoalState.L4) {
								double x = branchTenX.get() + (L4AdjusterX.get() * Math.cos(rotation.getRadians()));
								double y = branchTenY.get() + (L4AdjusterY.get() * Math.sin(rotation.getRadians()));
								return GeomUtil.apply(new Pose2d(x, y, rotation), false);
							} else {
								return GeomUtil.apply(new Pose2d(branchTenX.get(), branchTenY.get(), rotation), false);
							}
						case BRANCH_ELEVEN:
						if (goalHeight == ElevatorGoalState.L3) {
							double x = branchElevenX.get() + (L3AdjusterX.get() * Math.cos(rotation.getRadians()));
							double y = branchElevenY.get() + (L3AdjusterY.get() * Math.sin(rotation.getRadians()));
							return GeomUtil.apply(new Pose2d(x, y, rotation), false);
						} else if (goalHeight == ElevatorGoalState.L4) {
							double x = branchElevenX.get() + (L4AdjusterX.get() * Math.cos(rotation.getRadians()));
							double y = branchElevenY.get() + (L4AdjusterY.get() * Math.sin(rotation.getRadians()));
							return GeomUtil.apply(new Pose2d(x, y, rotation), false);
						} else {
							return GeomUtil.apply(new Pose2d(branchElevenX.get(), branchElevenY.get(), rotation), false);
						}
						case BRANCH_TWELVE:
							if (goalHeight == ElevatorGoalState.L3) {
								return GeomUtil.apply(new Pose2d(branchTwelveX.get() + L3AdjusterX.get(),
										branchTwelveY.get() + L3AdjusterY.get(), rotation), false);
							} else if (goalHeight == ElevatorGoalState.L4) {
								return GeomUtil.apply(new Pose2d(branchTwelveX.get() + L4AdjusterX.get(),
										branchTwelveY.get() + L4AdjusterY.get(), rotation), false);
							} else {
								return GeomUtil.apply(new Pose2d(branchTwelveX.get(), branchTwelveY.get(), rotation),
										false);
							}
						default:
							throw new IllegalArgumentException("Unknown branch");
					}
				}

				public Pose2d getEdgePose() {
					switch (this) {
						case BRANCH_ONE:
							return GeomUtil.apply(
									new Pose2d(branchOneX.get() - 0.3048 * Math.cos(rotation.getRadians()),
											branchOneY.get() - 0.3048 * Math.sin(rotation.getRadians()), rotation),
									false);
						case BRANCH_TWO:
							return GeomUtil.apply(
									new Pose2d(branchTwoX.get() - 0.3048 * Math.cos(rotation.getRadians()),
											branchTwoY.get() - 0.3048 * Math.sin(rotation.getRadians()), rotation),
									false);
						case BRANCH_THREE:
							return GeomUtil.apply(
									new Pose2d(branchThreeX.get() - 0.3048 * Math.cos(rotation.getRadians()),
											branchThreeY.get() - 0.3048 * Math.sin(rotation.getRadians()), rotation),
									false);
						case BRANCH_FOUR:
							return GeomUtil.apply(
									new Pose2d(branchFourX.get() - 0.3048 * Math.cos(rotation.getRadians()),
											branchFourY.get() - 0.3048 * Math.sin(rotation.getRadians()), rotation),
									false);
						case BRANCH_FIVE:
							return GeomUtil.apply(
									new Pose2d(branchFiveX.get() - 0.3048 * Math.cos(rotation.getRadians()),
											branchFiveY.get() - 0.3048 * Math.sin(rotation.getRadians()), rotation),
									false);
						case BRANCH_SIX:
							return GeomUtil.apply(
									new Pose2d(branchSixX.get() - 0.3048 * Math.cos(rotation.getRadians()),
											branchSixY.get() - 0.3048 * Math.sin(rotation.getRadians()), rotation),
									false);
						case BRANCH_SEVEN:
							return GeomUtil.apply(
									new Pose2d(branchSevenX.get() - 0.3048 * Math.cos(rotation.getRadians()),
											branchSevenY.get() - 0.3048 * Math.sin(rotation.getRadians()), rotation),
									false);
						case BRANCH_EIGHT:
							return GeomUtil.apply(
									new Pose2d(branchEightX.get() - 0.3048 * Math.cos(rotation.getRadians()),
											branchEightY.get() - 0.3048 * Math.sin(rotation.getRadians()), rotation),
									false);
						case BRANCH_NINE:
							return GeomUtil.apply(
									new Pose2d(branchNineX.get() - 0.3048 * Math.cos(rotation.getRadians()),
											branchNineY.get() - 0.3048 * Math.sin(rotation.getRadians()), rotation),
									false);
						case BRANCH_TEN:
							return GeomUtil.apply(
									new Pose2d(branchTenX.get() - 0.3048 * Math.cos(rotation.getRadians()),
											branchTenY.get() - 0.3048 * Math.sin(rotation.getRadians()), rotation),
									false);
						case BRANCH_ELEVEN:
							return GeomUtil.apply(
									new Pose2d(branchElevenX.get() - 0.3048 * Math.cos(rotation.getRadians()),
											branchElevenY.get() - 0.3048 * Math.sin(rotation.getRadians()), rotation),
									false);
						case BRANCH_TWELVE:
							return GeomUtil.apply(
									new Pose2d(branchTwelveX.get() - 0.3048 * Math.cos(rotation.getRadians()),
											branchTwelveY.get() - 0.3048 * Math.sin(rotation.getRadians()), rotation),
									false);
						default:
							throw new IllegalArgumentException("Unknown branch");
					}
				}
			}

			public static final Transform3d CoralDistanceFromCenter = new Transform3d(Units.inchesToMeters(6.2), 0, 0,
					new Rotation3d());
			public static final LoggableTunedNumber armGroundIntakeRads = new LoggableTunedNumber(
					"SuperStructure/armGroundIntakeRads", 1.65, TuningConstants.isTuningStateMachine),
					processorScoreRads = new LoggableTunedNumber("SuperStructure/processorScoreRads", .5,
							TuningConstants.isTuningStateMachine),
					armReefIntakeRadsL2 = new LoggableTunedNumber("SuperStructure/armReefIntakeRadsL2", 1.1,
							TuningConstants.isTuningStateMachine),
					armReefIntakeRadsL3 = new LoggableTunedNumber("SuperStructure/armReefIntakeRadsL3", 1.1
					,
							TuningConstants.isTuningStateMachine),
							armNetRads = new LoggableTunedNumber("SuperStructure/armNetRads", 0,TuningConstants.isTuningStateMachine);
		}
	}

	/**
	 * @apiNote arm and algae scorer are different
	 */
	public static class TuningConstants {
		public static final boolean isTuningPID = false,
				isTuningHopper = true,
				isTuningAutos = true,
				isTuningStateMachine = true,
				isTuningReefPoses = true,
				isTuningArm = true,
				isTuningAlgaeScorer = true,
				isTuningMacros = true,
				isTuningVision = true,
				isTuningClimber = true,
				isTuningModules = true,
				isTuningSuperstructure = true,
				isTuningElevator = true,
				isTuningStateSpace = true,
				isTuningCoralScorer = true,
				isTuningDrivetrain = true,
				isTuningCharacterization = true;
	}
}