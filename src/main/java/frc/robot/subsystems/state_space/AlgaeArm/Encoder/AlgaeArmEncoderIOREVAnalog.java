package frc.robot.subsystems.state_space.AlgaeArm.Encoder;

import com.revrobotics.spark.SparkBase;

import frc.robot.utils.drive.Sensors.EncoderIOREVAnalog;

public class AlgaeArmEncoderIOREVAnalog extends EncoderIOREVAnalog implements AlgaeArmEncoderIO {
    public AlgaeArmEncoderIOREVAnalog(SparkBase spark, double conversionFactor, double encoderOffsetRotations,
            boolean isInverted) {
        super(spark, conversionFactor, encoderOffsetRotations, isInverted);
    }

    public AlgaeArmEncoderIOREVAnalog(SparkBase spark, double conversionFactor, double encoderOffsetRotations) {
        this(spark, conversionFactor, encoderOffsetRotations, false);
    }

    public AlgaeArmEncoderIOREVAnalog(SparkBase spark, double conversionFactor) {
        this(spark, conversionFactor, 0, false);
    }

    public AlgaeArmEncoderIOREVAnalog(SparkBase spark) {
        this(spark, 1.0, 0, false);
    }
}
