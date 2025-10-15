package frc.robot.utils.state_space;

import com.ctre.phoenix6.CANBus;

import au.grapplerobotics.interfaces.LaserCanInterface.RegionOfInterest;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.POVButton;
import frc.robot.Constants.EncoderType;
import frc.robot.Constants.TuningConstants;
import frc.robot.RobotContainer;
import frc.robot.utils.LoggableTunedNumber;
import frc.robot.utils.MotorConstantContainer;
import frc.robot.utils.drive.DriveConstants.MotorVendor;

public class StateSpaceConstants {
	public static boolean debug = true;

	public class Controls {
		/*
		 * Enter any non-button controls here.
		 * Left trigger is used for RPM speed. 0-0 1-7100.
		 * Right stick is used for arm Speed 0-0 1-maxArmSpeed.
		 * Left stick is used for elevator Speed 0-0 1-maxElevatorSpeed.
		 */
		public static double kDeadband = 0.1, kArmDeadband = 0.1,
				armMoveSpeed = .01, elevatorMoveSpeed = 1;
		public static JoystickButton goto4000Button = new JoystickButton(
				RobotContainer.manipController, 5), // left bumper
				go45Button = new JoystickButton(RobotContainer.manipController, 1), // a
				go0Button = new JoystickButton(RobotContainer.manipController, 2), // b
				go2ftButton = new JoystickButton(RobotContainer.manipController, 3), // x
				go0ftButton = new JoystickButton(RobotContainer.manipController, 4); // y
		public static POVButton gotoUpRight = new POVButton(
				RobotContainer.manipController, 45), // upRight
				gotoUpLeft = new POVButton(RobotContainer.manipController, 315);
	}

	public class Elevator {

		public static final LoggableTunedNumber kP = new LoggableTunedNumber("Elevator/Elevator kP", 850,TuningConstants.isTuningElevator), //450 in sim
				kI = new LoggableTunedNumber("Elevator/Elevator kI", 0.000,TuningConstants.isTuningElevator),
				kD = new LoggableTunedNumber("Elevator/Elevator kD", 65,TuningConstants.isTuningElevator), //30 in sim
				kS = new LoggableTunedNumber("Elevator/Elevator kS", 16,TuningConstants.isTuningElevator), //.9 in sim
				kG = new LoggableTunedNumber("Elevator/Elevator kG", 0,TuningConstants.isTuningElevator), //.065 in sim
				kV = new LoggableTunedNumber("Elevator/Elevator kV",1,TuningConstants.isTuningElevator), //11.8 in sim
				kA = new LoggableTunedNumber("Elevator/Elevator kA", 0.0,TuningConstants.isTuningElevator), //.18 in ism
				maxAccel = new LoggableTunedNumber("Elevator/Elevator Max Acceleration",5.5,TuningConstants.isTuningElevator), //1 in sim
				maxVelocity = new LoggableTunedNumber("Elevator/Elevator Max Velocity",7,TuningConstants.isTuningElevator), //4.5 in sim
				distanceX = new LoggableTunedNumber("Elevator/distanceX", 14,TuningConstants.isTuningElevator),
				distanceY = new LoggableTunedNumber("Elevator/distanceY", 8,TuningConstants.isTuningElevator),
				widthX = new LoggableTunedNumber("Elevator/widthX", 4,TuningConstants.isTuningElevator),
				widthY = new LoggableTunedNumber("Elevator/widthY", 6,TuningConstants.isTuningElevator),
				timingBudget = new LoggableTunedNumber("Elevator/TimingBudgetIndex",2,TuningConstants.isTuningElevator);
				

		public static String CANBus = "everything";
		public static RegionOfInterest regionOfInterest = new RegionOfInterest(1, 1, 1, 1);
		public static MotorVendor motorVendor = MotorVendor.CTRE_ON_CANIVORE;
		public static EncoderType encoderType = EncoderType.NO_ATTACHED_ENCODER;
		public static boolean leftInverted = true;
		public static boolean rightInverted = true;
		public static boolean isEncoderInverted = false;
		public static boolean isBrake = false;
		public static int kMotorLeftID = 40, kMotorRightID = 40, kLaserCANID = 27, currentLimit = 120;

		// must have position set in SysId
		public static DCMotor gearbox = DCMotor.getKrakenX60Foc(2);
		public static double elevatorGearing = 9,
				carriageMass = Units.lbsToKilograms(15.5),
				drumRadius = Units.inchesToMeters(1.5), //for SIM ONLY! (don't care about THAT accuracy)
				axleToMeters = (Units.inchesToMeters(.25) *22 * 2)/(Math.PI * 2),
				maxPosition = Units.rotationsToRadians(10.5), //physically 59 butttt
				armLength = Units.inchesToMeters(5),
				physicalX = Units.inchesToMeters(6),
				physicalY = -Units.inchesToMeters(2.25),
				physicalZ = Units.inchesToMeters(2.813),
				elevatorMinHeight = Units.inchesToMeters(0),
				elevatorMaxHeight = 2, //physically 59 butttt
				distanceSensorFromValue = elevatorMinHeight - Units.inchesToMeters(2.675),
				distanceSensorStdDev = .003125;
		public static double elevatorSelfCheckMarginOfError = Units.inchesToMeters(4);
	}

	public class Flywheel {
		public static CANBus CANBus = new CANBus();
		public static MotorVendor motorVendor = MotorVendor.CTRE_ON_RIO;
		public static EncoderType encoderType = EncoderType.NO_ATTACHED_ENCODER;
		public static boolean inverted = false;
		public static boolean isEncoderInverted = false;
		public static boolean isBrake = false;
		// Encoder ID and CANBus only matter for CTRE
		public static int kMotorID = 20, kEncoderID = 25, maxRPM = 8700, currentLimit = 20;
		public static MotorConstantContainer flywheelValueHolder = new MotorConstantContainer(
				-0.089838, 0.0015425 * .88, 0.0039717 * 1, 0, 0, 0);
		public static double m_KalmanModel = 3, m_KalmanEncoder = 0.01,
				m_LQRQelms = 1, m_LQRRVolts = 12, flywheelGearing = 1.5,
				encoderGearing = 1,
				encoderOffsetRotations = 0,
				MOI = 0.001;
	}

	public class AlgaeArm {
		public static String CANBus = "everything";
		public static MotorVendor motorVendor = MotorVendor.CTRE_ON_CANIVORE;
		public static EncoderType encoderType = EncoderType.DUTY_CYCLE;
		public static boolean inverted = false;
		public static boolean isEncoderInverted = false;
		public static boolean isBrake = true;
		public static int kMotorID = 32, kEncoderID = 0;// rio port
		public static DCMotor gearbox = DCMotor.getKrakenX60(1);
		public static MotorConstantContainer armValueHolder = new MotorConstantContainer(
				.001, .001, .001, 0, 0, 0); // must have position set in SysId
		public static double statorCurrentLimit = 150,
				armGearing = 3,
				encoderGearing = 1,
				encoderOffsetRotations =.171,
				armMOI = 0.0925974241,
				startingPosition = 0,

				maxPosition = Units.degreesToRadians(165),
				armLength = Units.inchesToMeters(15),
				armMass = Units.lbsToKilograms(14),
				physicalX = Units.inchesToMeters(3.5),
				physicalY = Units.inchesToMeters(.5),
				physicalZ = Units.inchesToMeters(13.4);
		public static LoggableTunedNumber m_KalmanModelPosition = new LoggableTunedNumber(
				"AlgaeArm/SS/KalmanModelPosition", Units.degreesToRadians(15),TuningConstants.isTuningArm),
				m_KalmanModelVelocity = new LoggableTunedNumber("AlgaeArm/SS/KalmanModelVelocity", Units.degreesToRadians(20), TuningConstants.isTuningArm),
				m_KalmanEncoderPosition = new LoggableTunedNumber("AlgaeArm/SS/KalmanEncoderPosition",
						0.0004,TuningConstants.isTuningArm),
				m_KalmanEncoderVelocity = new LoggableTunedNumber("AlgaeArm/SS/KalmanEncoderVelocity",
						0.0005,TuningConstants.isTuningArm),
				m_LQRQelmsPosition = new LoggableTunedNumber("AlgaeArm/SS/LQRQelmsPosition",
						.01,TuningConstants.isTuningArm),
				m_LQRQelmsVelocity = new LoggableTunedNumber("AlgaeArm/SS/LQRQelmsVelocity",
						.75,TuningConstants.isTuningArm),
				m_LQRRVolts = new LoggableTunedNumber("AlgaeArm/SS/LQRRVolts", 12,TuningConstants.isTuningArm),
				//for FF Model
				kS = new LoggableTunedNumber("AlgaeArm/FF/kS",.3,TuningConstants.isTuningArm),
				kG = new LoggableTunedNumber("AlgaeArm/FF/kG",0,TuningConstants.isTuningArm), //tune in real
				kV = new LoggableTunedNumber("AlgaeArm/FF/kV",0.3,TuningConstants.isTuningArm),
				kP = new LoggableTunedNumber("AlgaeArm/kP", 2.5,TuningConstants.isTuningArm),
				kI = new LoggableTunedNumber("AlgaeArm/kI", 0.000,TuningConstants.isTuningArm),
				kD = new LoggableTunedNumber("AlgaeArm/kD", 0.02,TuningConstants.isTuningArm),
				maxSpeed =  new LoggableTunedNumber("AlgaeArm/maxSpeed",200,TuningConstants.isTuningArm),
				maxAcceleration = new LoggableTunedNumber("AlgaeArm/maxAccel",20,TuningConstants.isTuningArm);
		public static int currentLimit = 160;
	}
	public class Climber {
		public static CANBus CANBus = new CANBus();
		public static MotorVendor motorVendor = MotorVendor.CTRE_ON_RIO;
		public static EncoderType encoderType = EncoderType.DUTY_CYCLE;
		public static boolean inverted = false;
		public static boolean isEncoderInverted = false;
		public static boolean isBrake = true;
		public static int kMotorID = 45, kEncoderID = 2;// encoder ID irrelevant.
		public static DCMotor gearbox = DCMotor.getKrakenX60(1);
		public static MotorConstantContainer armValueHolder = new MotorConstantContainer(
				.001, .001, .001, 0, 0, 0); // must have position set in SysId
		public static double statorCurrentLimit = 150,
				armGearing = 9,
				encoderGearing = 1,
				encoderOffsetRotations = Units.radiansToRotations(.794),
				armMOI = 0.0925974241,
				startingPosition = Units.degreesToRadians(0),
				maxPosition = Units.degreesToRadians(165),
				armLength = Units.inchesToMeters(15),
				armMass = Units.lbsToKilograms(14),
				physicalX = Units.inchesToMeters(3.5),
				physicalY = Units.inchesToMeters(.5),
				physicalZ = Units.inchesToMeters(13.4);
		public static LoggableTunedNumber m_KalmanModelPosition = new LoggableTunedNumber(
				"Climber/KalmanModelPosition", Units.degreesToRadians(15),TuningConstants.isTuningClimber),
				m_KalmanModelVelocity = new LoggableTunedNumber("Climber/KalmanModelVelocity", Units.degreesToRadians(20),TuningConstants.isTuningClimber),
				m_KalmanEncoderPosition = new LoggableTunedNumber("Climber/KalmanEncoderPosition",
						0.016,TuningConstants.isTuningClimber),
				m_KalmanEncoderVelocity = new LoggableTunedNumber("Climber/KalmanEncoderVelocity",
						0.032,TuningConstants.isTuningClimber),
				m_LQRQelmsPosition = new LoggableTunedNumber("Climber/LQRQelmsPosition",
						.005,TuningConstants.isTuningClimber),
				m_LQRQelmsVelocity = new LoggableTunedNumber("Climber/LQRQelmsVelocity",
						.25,TuningConstants.isTuningClimber),
				m_LQRRVolts = new LoggableTunedNumber("Climber/LQRRVolts", 9,TuningConstants.isTuningClimber),
				maxSpeed =  new LoggableTunedNumber("Climber/maxSpeed",gearbox.freeSpeedRadPerSec,TuningConstants.isTuningClimber),
				maxAcceleration = new LoggableTunedNumber("Climber/maxAccel",120,TuningConstants.isTuningClimber);
		public static int currentLimit = 60;
	}
}
