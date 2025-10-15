package frc.robot.subsystems.state_space.AlgaeArm.Encoder;

import frc.robot.utils.drive.Sensors.EncoderIODutyCycle;

public class AlgaeArmEncoderIODutyCycle extends EncoderIODutyCycle implements AlgaeArmEncoderIO {
    public AlgaeArmEncoderIODutyCycle(int rioPort, double conversionFactor, double encoderOffsetRotations,
            boolean isInverted) {
        super(rioPort, conversionFactor, encoderOffsetRotations, isInverted);
    }

    public AlgaeArmEncoderIODutyCycle(int rioPort, double conversionFactor, double encoderOffsetRotations) {
        this(rioPort, conversionFactor, encoderOffsetRotations, false);
    }

    public AlgaeArmEncoderIODutyCycle(int rioPort, double conversionFactor) {
        this(rioPort, conversionFactor, 0, false);
    }

    public AlgaeArmEncoderIODutyCycle(int rioPort) {
        this(rioPort, 1.0, 0, false);
    }

}
