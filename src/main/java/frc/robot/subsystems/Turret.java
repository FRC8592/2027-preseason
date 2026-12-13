package frc.robot.subsystems;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.hardware.rotation.DutyCycleEncoder;
import org.wpilib.smartdashboard.SmartDashboard;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import frc.robot.CodeConstants;
import frc.robot.Constants;
import frc.robot.Constants.*;
import org.littletonrobotics.junction.Logger;
import com.ctre.phoenix6.signals.InvertedValue;
import java.lang.Math;
import static org.wpilib.units.Units.*;
import frc.robot.helpers.TalonFXControl;
import frc.utils.stormconfig.PidGains;

public class Turret extends SubsystemBase {
    private TalonFXControl turretMotor;

    private final DutyCycleEncoder E1;
    private final DutyCycleEncoder E2;

    private double rawTargetAngle;
    private double targetAngle;
    private double turretAngleOffset = 0;

    public Turret() {
        E1 = new DutyCycleEncoder(0, 360, Constants.TURRET.E1_OFFSET.in(Degrees));
        E2 = new DutyCycleEncoder(1, 360, Constants.TURRET.E2_OFFSET.in(Degrees));

        turretMotor = new TalonFXControl(TURRET.TURRET_MOTOR_CAN_ID, false, "turretMotor");
        turretMotor.createSlot0();

        turretMotor.overrideBrakeDurNeutral(true);
        turretMotor.inverted(InvertedValue.Clockwise_Positive);
        turretMotor.statorCurrentLimit(Constants.TURRET.CURRENT_LIMIT.in(Amps));

        turretMotor.setForwardSoftLimit(TURRET.FORWARD_LIMIT * CodeConstants.TURRET.DEGREES_TO_MOTOR_ROTATIONS);
        turretMotor.setReverseSoftLimit(TURRET.REVERSE_LIMIT * CodeConstants.TURRET.DEGREES_TO_MOTOR_ROTATIONS);

        configurePid();
        // The gains are tunable (Tunables/TURRET/GAINS, sent with its Apply button); the motor keeps its own copy
        TURRET.onTune(this::configurePid);

        SmartDashboard.putNumber("Turret Voltage", 0);
        SmartDashboard.putNumber("turretAngleOffset", turretAngleOffset);

        Logger.recordOutput("turretAngleOffset", turretAngleOffset);

        this.resetPos();
    }

    private void configurePid() {
        PidGains gains = TURRET.GAINS();
        turretMotor.setPID(gains.kP(), gains.kI(), gains.kD(), gains.kS(), gains.kV(), gains.kA(), 0);
        turretMotor.applyConfig();
    }

    public void TurrettoAngle(Pose2d robotPosition, double angle) {
        double robotAngle = robotPosition.getRotation().getDegrees();
        double target = angle - robotAngle - TURRET.TURRET_ANGLE_OFFSET;
        rawTargetAngle = target;
        if (Math.abs(target) > TURRET.MAX_ROTATION_LIMIT)
            target -= Math.signum(target) * 360;
        logAngle(target);
        turretMotor.setPositionControl(target * CodeConstants.TURRET.DEGREES_TO_MOTOR_ROTATIONS, 0);
    }

    public void basicTurretToPos(double angle) {
        double voltage = SmartDashboard.getNumber("Turret Voltage", 0);
        turretMotor.setVoltage(voltage);
    }

    public Command basicTurretToPosCommand(double angle) {
        return this.runOnce(() -> basicTurretToPos(angle));
    }

    // Not normally used; we want the turret to hold position with the motor
    public void stop() {
        turretMotor.stop();
    }

    // Not normally used; we want the turret to hold position with the motor
    public Command stopTurretCommand() {
        return this.runOnce(() -> stop());
    }

    /**
     * Get the encoder values the define the turret zero position.
     */
    public void resetPos() {
        turretMotor.setPositionControl(0, 0);
    }

    public double getRawTurretAngle() {
        return rawTargetAngle;
    }

    public boolean canShoot() {
        return Math.abs(getAngle() - getTargetAngle()) <= TURRET.TURRET_TOLERANCE;
    }

    public void turretRight() {
        turretAngleOffset -= 5;
        SmartDashboard.putNumber("turretAngleOffset", turretAngleOffset);
        Logger.recordOutput("turretAngleOffset", turretAngleOffset);
    }

    public Command turretRightCommand() {
        return this.runOnce(() -> turretRight());
    }

    public void turretLeft() {
        turretAngleOffset += 5;
        SmartDashboard.putNumber("turretAngleOffset", turretAngleOffset);
        Logger.recordOutput("turretAngleOffset", turretAngleOffset);
    }

    public Command turretLeftCommand() {
        return this.runOnce(() -> turretLeft());
    }

    public double getTurretAngleOffset() {
        return turretAngleOffset;
    }

    /**
     * Command to reset the zero position of the turret. This is used to recalibrate the turret, not for live control
     */
    public Command resetPosCommand() {
        return this.runOnce(() -> resetPos());
    }

    public void holdPosition() {
        double holdPos = turretMotor.getPosition();
        turretMotor.setPositionControl(holdPos, 0);
    }

    public double getAngle() {
        return turretMotor.getPosition() / (CodeConstants.TURRET.DEGREES_TO_MOTOR_ROTATIONS);
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    public void logAngle(double angle) {
        targetAngle = angle;
    }

    @Override
    public void periodic() {

        Logger.recordOutput("E1", E1.get());
        Logger.recordOutput("E2", E2.get());

        Logger.recordOutput(Constants.TURRET.LOG_PATH + "Motor Angle",
                turretMotor.getPosition()
                        * (1 / CodeConstants.TURRET.DEGREES_TO_MOTOR_ROTATIONS));
        Logger.recordOutput(Constants.TURRET.LOG_PATH + "Motor Rotations",
                turretMotor.getPosition()); // rotations per second
        Logger.recordOutput(Constants.TURRET.LOG_PATH + "Motor Voltage",
                turretMotor.getVoltage());

        Logger.recordOutput(Constants.TURRET.LOG_PATH + "Turret Target Angle", targetAngle);

        turretMotor.motorLogging(Constants.TURRET.LOG_PATH);

    }
}
