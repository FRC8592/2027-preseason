    package frc.robot.commands.autonomous;

import java.util.Set;

import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.events.EventTrigger;

import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import frc.robot.commands.Intake.SqueezeShootCommand;
import frc.robot.subsystems.Scoring;
import frc.robot.subsystems.IntakeState.Extension;
import frc.robot.subsystems.IntakeState.Extension.ExtensionState;
import frc.robot.subsystems.IntakeState.Rollers.RollerState;
import frc.robot.subsystems.IntakeState.Rollers;

public final class AutoCommands {
    public static void registerNamedCommands(Scoring scoring, Extension extension, Rollers rollers) {
        NamedCommands.registerCommand("Shoot", scoring.indexer.runIndexerCommand());
        NamedCommands.registerCommand("StopShoot", scoring.indexer.stopCommand());
        NamedCommands.registerCommand("ToggleHubTracking", scoring.toggleTrackingCommand());

        NamedCommands.registerCommand("SqueezeShoot", scoring.indexer.runIndexerCommand().andThen(new SqueezeShootCommand(extension, rollers).withTimeout(0.15)));
        
    }


    public static void registerEventTriggers(Extension extension, Rollers rollers) {
        new EventTrigger("RunIntake").onTrue(rollers.setWantedStateCommand(RollerState.FORWARD));
        new EventTrigger("DeployIntake").onTrue(extension.setWantedStateCommand(ExtensionState.OUT).withTimeout(0.05));
        new EventTrigger("StopIntake")
                .onTrue(rollers.setWantedStateCommand(RollerState.STOP).andThen(extension.setWantedStateCommand(ExtensionState.STOP)));
    }

    public static void registerAll(Scoring scoring, Extension extension, Rollers rollers) {
        registerNamedCommands(scoring, extension, rollers);
        registerEventTriggers(extension, rollers);
    }

    private AutoCommands() {
    }
}