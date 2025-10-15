package frc.robot.subsystems.state_space.AlgaeArm.Encoder;

import frc.robot.utils.drive.Sensors.EncoderIOThriftyAbsolute;

public class AlgaeArmEncoderIOThriftyAbsolute extends EncoderIOThriftyAbsolute implements AlgaeArmEncoderIO{
 public AlgaeArmEncoderIOThriftyAbsolute(int rioPort, double conversionFactor, double encoderOffsetRadians,
            boolean isInverted) {
        super(rioPort, conversionFactor, encoderOffsetRadians, isInverted);
    }
    public AlgaeArmEncoderIOThriftyAbsolute(int rioPort, double conversionFactor, double encoderOffsetRadians) {
        this(rioPort, conversionFactor, encoderOffsetRadians, false);
    }
    public AlgaeArmEncoderIOThriftyAbsolute(int rioPort, double conversionFactor) {
        this(rioPort, conversionFactor, 0, false);
    }

    public AlgaeArmEncoderIOThriftyAbsolute(int rioPort) {
        this(rioPort, 1.0, 0, false);
    }    
}
