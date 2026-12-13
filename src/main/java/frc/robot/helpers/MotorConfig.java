package frc.robot.helpers;

import org.wpilib.units.measure.Current;

public record MotorConfig(
        int canId,
        boolean inverted,
        double gearRatio,
        Current supplyCurrentLimit,
        Current statorCurrentLimit) {}
