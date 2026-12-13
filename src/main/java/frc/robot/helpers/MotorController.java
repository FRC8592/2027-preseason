package frc.robot.helpers;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

public interface MotorController {
    enum NeutralMode {
        BRAKE,
        COAST
    }

    void setVoltage(Voltage voltage);

    void setVelocity(AngularVelocity velocity);

    void setPosition(Angle position);

    void stop();

    void setNeutralMode(NeutralMode mode);

    boolean isConnected();
}
