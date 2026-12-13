package frc.robot.subsystems.IntakeState;

import org.littletonrobotics.junction.Logger;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants.INTAKE;
import frc.robot.helpers.SparkFlexControl;

public class Extension extends SubsystemBase{

    SparkFlexControl extendMotor;
    private ExtensionState wantedState;
    private ExtensionState currentState;
    
    public Extension(){
        extendMotor = new SparkFlexControl(INTAKE.INTAKE_EXTEND_CAN_ID, true, "intakeExtendMotor");

        extendMotor.setCurrentLimit(INTAKE.EXTEND_CURRENT_LIMIT); 

        extendMotor.setPIDF(INTAKE.INTAKE_EXTEND_P, INTAKE.INTAKE_EXTEND_I, INTAKE.INTAKE_EXTEND_D);
        extendMotor.smartMotion(INTAKE.CRUISE_VELOCITY,INTAKE.MAX_ACCELERATION,10);

        extendMotor.setReverseSoftLimit(INTAKE.EXTEND_SOFT_LIMIT);
        extendMotor.setForwardSoftLimit(INTAKE.EXTEND_SOFT_LIMIT_OUT); // Constant named weird, basically max the motor can go out in the forward direction

        wantedState = ExtensionState.STOP;
    }

    public enum ExtensionState{
        IN,
        OUT,
        STOP
    }

    public void setWantedState(ExtensionState wantedState){
        this.wantedState = wantedState;
    }

    private ExtensionState handleStateTransition(){ // Making it easier to handle subsystems in which you cannot go from one to another easily
        
        return switch (wantedState) {
            case IN -> ExtensionState.IN;
            case OUT -> ExtensionState.OUT;
            case STOP -> ExtensionState.STOP;
        };

    }

    private void applyState(){
        switch (currentState) {
            case IN:
                extendMotor.setPosition(INTAKE.EXTEND_SOFT_LIMIT);
                break;
            case OUT:
                extendMotor.setPosition(INTAKE.EXTEND_ROTATIONS);
                break;
            case STOP:
                extendMotor.setVoltage(0);
                break;

        }
    }

    public Command setWantedStateCommand(ExtensionState wantedState){
        return Commands.runOnce(() -> setWantedState(wantedState));
    }

    @Override
    public void periodic(){
        currentState = handleStateTransition();
        Logger.recordOutput("Extension/WantedState", wantedState.toString());
        Logger.recordOutput("Extension/CurrentState", currentState.toString());
        applyState();
    }

    public boolean isIn(){
        return extendMotor.getPosition() <= INTAKE.EXTEND_SOFT_LIMIT + INTAKE.EXTENSION_ALLOWED_ERROR;
    }

    public boolean isOut(){
        return extendMotor.getPosition() >= INTAKE.EXTEND_ROTATIONS - INTAKE.EXTENSION_ALLOWED_ERROR;
    }
}
