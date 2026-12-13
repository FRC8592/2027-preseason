package frc.robot.commands.Intake;

import org.wpilib.command2.Command;
import frc.robot.subsystems.IntakeState.Rollers.RollerState;
import frc.robot.subsystems.IntakeState.Rollers;
import frc.robot.subsystems.IntakeState.Extension.ExtensionState;
import frc.robot.subsystems.IntakeState.Extension;

public class SqueezeShootCommand extends Command{
    private final Extension extension;
    private final Rollers rollers;
    private boolean retracting;

    public SqueezeShootCommand(Extension extension, Rollers rollers){
        this.extension = extension;
        this.rollers = rollers;
        addRequirements(extension, rollers);
    }

    @Override
    public void initialize() {
        extension.setWantedState(ExtensionState.IN);
        rollers.setWantedState(RollerState.FORWARD);
        retracting = true;
    }

    @Override
    public void execute() {
        if(retracting && extension.isIn()){
            extension.setWantedState(ExtensionState.OUT);
            retracting = false;
        } else if(!retracting && extension.isOut()){
            extension.setWantedState(ExtensionState.IN);
            retracting = true;
        }
    }

    @Override
    public boolean isFinished() {
        return false;

    }
    
    @Override
    public void end(boolean interrupted) {
        extension.setWantedState(ExtensionState.STOP);
        rollers.setWantedState(RollerState.STOP);
    }
}
