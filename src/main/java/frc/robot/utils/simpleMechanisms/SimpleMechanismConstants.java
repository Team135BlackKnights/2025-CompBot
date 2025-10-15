package frc.robot.utils.simpleMechanisms;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import frc.robot.utils.drive.DriveConstants.MotorVendor;

public class SimpleMechanismConstants {
    public static class Hopper {
        public static final int motorID = 30;
        public static final String bus = "everything";
        public static final String name = "HopperMotor";
        public static final double reduction = 5.0 / 1.0;
        public static final MotorVendor motorType = MotorVendor.CTRE_ON_RIO;
        public static final int currentLimitAmps = 40;
        public static final boolean invert = true;
        public static final boolean brake = true;
        public static final boolean isSparkMax = false;
        //Sim
        public static final DCMotor motorModel = DCMotor.getKrakenX60Foc(1);
        public static final double moi = 0.001;
    }
    public static class CoralScorer {
        public static final int motorID = 31;
        public static final String bus = "everything";
        public static final String name = "CoralMotor";
        public static final double reduction = 9.0 / 1.0;
        public static final MotorVendor motorType = MotorVendor.CTRE_ON_CANIVORE;
        public static final int currentLimitAmps = 120;
        public static final boolean invert = true;
        public static final boolean brake = true;
        public static final boolean isSparkMax = false;
        //Sim
        public static final DCMotor motorModel = DCMotor.getKrakenX60Foc(1);
        public static final double moi = 0.001;
    }
    public static class AlgaeScorer {
        public static final int motorID = 50;
        public static final String bus = "everything";
        public static final String name = "AlgaeMotor";
        public static final double reduction = 9.0 / 1.0;
        public static final MotorVendor motorType = MotorVendor.CTRE_ON_RIO;
        public static final int currentLimitAmps = 100;
        public static final boolean invert = true;
        public static final boolean brake = true;
        public static final boolean isSparkMax = false;
        //Sim
        public static final DCMotor motorModel = DCMotor.getKrakenX60Foc(1);
        public static final double moi = 0.001;
    }
    public static class LeadscrewClimber {
        public static final int id = 45;
        public static final String bus = "everything";
        public static final String name = "ClimbMotor";
        public static final MotorVendor motorType = MotorVendor.CTRE_ON_RIO;
        public static final int currentLimitAmps = 1000;
        public static final boolean invert = false;
        public static final double reduction = 25.0 * (50.0/24.0) * (50.0/24.0) * (30.0/12.0); // around 271.27:1
        public static final double maxLengthMeters = Units.inchesToMeters(15.25);
        public static final double drumRadiusMeters = Units.inchesToMeters(1.275);

    }
    // Arms, either single or double, should ALWAYS use state space models.
}
