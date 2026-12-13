// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

// import java.security.cert.Extension;

import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.command2.Command;
import org.wpilib.command2.Command.InterruptionBehavior;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;
import frc.robot.Constants.CONTROLLERS;
import frc.robot.Constants.VISION;
import frc.robot.commands.Intake.SqueezeShootCommand;
import frc.robot.commands.autonomous.AutoManager;
import frc.robot.subsystems.IntakeState.Extension;
import frc.robot.subsystems.IntakeState.Extension.ExtensionState;
import frc.robot.subsystems.IntakeState.Rollers;
import frc.robot.subsystems.IntakeState.Rollers.RollerState;
import frc.robot.subsystems.LEDs;
import frc.robot.subsystems.OdometryUpdates;
import frc.robot.subsystems.Scoring;
import frc.robot.subsystems.swerve.CommandSwerveDrivetrain;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.TunerConstants;
import frc.robot.subsystems.vision.Vision;

public class RobotContainer {
  private static final CommandXboxController driverController =
      new CommandXboxController(CONTROLLERS.DRIVER_PORT);
  private static final CommandXboxController operatorController =
      new CommandXboxController(CONTROLLERS.OPERATOR_PORT);

  // Robot subsystems
  private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
  private final Swerve swerve;
  private final Vision visionBack;
  private final Vision visionRight;
  private final Vision visionLeft;
  private final OdometryUpdates odometryUpdatesBack;
  private final OdometryUpdates odometryUpdatesRight;
  private final OdometryUpdates odometryUpdatesLeft;
  public final Scoring scoring;
  public final LEDs leds;


  public final Extension extension;
  public final Rollers rollers;


  // Driver Controls
  private final Trigger RESET_HEADING = driverController.back();
  private final Trigger ROBOT_RELATIVE = driverController.y();
  private final Trigger SLOW_MODE = driverController.a();
  private final Trigger LESS_SLOW_MODE = driverController.povUp();

  private final Trigger INTAKE_RUN = driverController.leftTrigger();
  private final Trigger INTAKE_EXTEND = driverController.leftBumper();
  private final Trigger SHOOT = driverController.rightTrigger();
  private final Trigger HEADING_LOCK = driverController.rightBumper();
  private final Trigger FACE_FIELD_POINT = driverController.start();
  private final Trigger INTAKE_REVERSE = driverController.b();

  // private final Trigger RESET_EXTEND = driverController.b();
  // private final Trigger LOCK_WHEELS = driverController.x();
  private final Trigger SQUEEZE_SHOOT = driverController.x();
  // private final Trigger SHOOT_SQUEEZE = driverController.a();


  // Operator Controls

  private final Trigger SHOOT_REVERSE = operatorController.rightBumper(); //Dyerotor Unjam
  private final Trigger INTAKE_RETRACT = operatorController.leftTrigger();

  // private final Trigger RESET_TURRET = operatorController.a();// originally on button a 
  private final Trigger MANUAL_OVERRIDE = operatorController.a(); // Also known as Turret Lock 

  private final Trigger INCREASE_RPM = operatorController.povUp();
  private final Trigger DECREASE_RPM = operatorController.povDown();
  private final Trigger TURRET_RIGHT = operatorController.povRight();
  private final Trigger TURRET_LEFT = operatorController.povLeft();

  private final Trigger ENABLE_TRACKING = operatorController.rightTrigger();
  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    leds = new LEDs();
    swerve = new Swerve(drivetrain);
    scoring = new Scoring(swerve, leds);
    visionBack = new Vision(VISION.CAMERA_NAME_BACK, Constants.VISION.CAMERA_OFFSETS_BACK);
    visionRight = new Vision(VISION.CAMERA_NAME_RIGHT, Constants.VISION.CAMERA_OFFSETS_RIGHT);
    visionLeft = new Vision(VISION.CAMERA_NAME_LEFT, Constants.VISION.CAMERA_OFFSETS_LEFT);

    odometryUpdatesBack = new OdometryUpdates(visionBack, swerve);
    odometryUpdatesLeft = new OdometryUpdates(visionLeft, swerve);
    odometryUpdatesRight = new OdometryUpdates(visionRight, swerve);

    extension = new Extension();
    rollers = new Rollers();

    configureBindings();
    configureDefaults();
    
    AutoManager.prepare(scoring);
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in
   * {@link org.wpilib.command2.button.CommandGenericHID}'s subclasses for
   * {@link CommandXboxController
   * Xbox}/{@link org.wpilib.command2.button.CommandPS4Controller PS4} controllers or
   * {@link org.wpilib.command2.button.CommandJoystick Flight joysticks}.
   */
  private void configureBindings() {
    RESET_HEADING.onTrue(swerve.runOnce(() -> swerve.resetHeading()));
    SLOW_MODE.onTrue(swerve.runOnce(() -> swerve.setSnailMode()));
    LESS_SLOW_MODE.onTrue(swerve.runOnce(() -> swerve.setLessSlowMode()));

    ROBOT_RELATIVE.onTrue(Commands.runOnce(() -> swerve.setRobotRelative(true)).ignoringDisable(true))
        .onFalse(Commands.runOnce(() -> swerve.setRobotRelative(false)).ignoringDisable(true));
    HEADING_LOCK.whileTrue(swerve.run(() -> {
      ChassisVelocities speeds = swerve.processJoystickInputs(-driverController.getLeftX(),
          -driverController.getLeftY(), 0.0);
      swerve.driveAtHeading(speeds);
    }));

    FACE_FIELD_POINT.whileTrue(swerve.run(() -> {
      ChassisVelocities speeds = swerve.processJoystickInputs(-driverController.getLeftX(),
          -driverController.getLeftY(), 0.0);
      swerve.driveFacingFieldPoint(speeds);
    }));

    INTAKE_RUN.onTrue(rollers.setWantedStateCommand(RollerState.FORWARD))
        .onFalse(rollers.setWantedStateCommand(RollerState.STOP));
    INTAKE_REVERSE.onTrue(rollers.setWantedStateCommand(RollerState.REVERSE))
        .onFalse(rollers.setWantedStateCommand(RollerState.STOP));

    INTAKE_EXTEND.onTrue(extension.setWantedStateCommand(ExtensionState.OUT))
        .onFalse(extension.setWantedStateCommand(ExtensionState.STOP));
    INTAKE_RETRACT.onTrue(extension.setWantedStateCommand(ExtensionState.IN))
        .onFalse(extension.setWantedStateCommand(ExtensionState.STOP));

    // LOCK_WHEELS.onTrue(swerve.run(() -> swerve.brake())).onFalse(swerve.runOnce(() -> swerve.getCurrentCommand().cancel()));

    ENABLE_TRACKING.onTrue(scoring.toggleTrackingCommand());

    SHOOT.onTrue(scoring.indexer.runIndexerCommand()).onFalse(scoring.indexer.stopCommand());
    SHOOT_REVERSE.onTrue(scoring.indexer.runReverseIndexerCommand()).onFalse (scoring.indexer.stopCommand()); 

    // RESET_TURRET.onTrue(scoring.turret.resetPosCommand());

    MANUAL_OVERRIDE.onTrue(scoring.overrideTrackingCommand());
    SQUEEZE_SHOOT.whileTrue(new SqueezeShootCommand(extension, rollers));


    INCREASE_RPM.onTrue(scoring.increaseRPMCommand());
    DECREASE_RPM.onTrue(scoring.decreaseRPMCommand());

    TURRET_RIGHT.onTrue(scoring.turretRightCommand());
    TURRET_LEFT.onTrue(scoring.turretLeftCommand());
  }

  /**
   * Place any default subsystem commands here
   */
  private void configureDefaults() {
    // Set the swerve's default command to drive with joysticks
    setDefaultCommand(swerve, swerve.run(() -> {
      swerve.drive(swerve.processJoystickInputs(-driverController.getLeftX(),
          -driverController.getLeftY(), -driverController.getRightX()));
    }).withInterruptBehavior(InterruptionBehavior.kCancelSelf));

    extension.setWantedStateCommand(ExtensionState.STOP);
    rollers.setWantedStateCommand(RollerState.STOP);
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return AutoManager.getAutonomousCommand();
  }

  public Vision getRightVision() {
    return visionRight;
  }

  public Vision getLeftVision() {
    return visionLeft;
  }

  public Vision getBackVision() {
    return visionBack;
  }

  /**
   * Sets the default command for a subsystem.
   * 
   * @param subsystem
   * @param command
   */
  private void setDefaultCommand(SubsystemBase subsystem, Command command) {
    if (command.getInterruptionBehavior() == InterruptionBehavior.kCancelSelf) {
      subsystem.setDefaultCommand(command);
    } else {
      // If you want to force-allow setting a cancel-incoming default command,
      // directly call subsystem.setDefaultCommand() instead
      throw new UnsupportedOperationException("Can't set a default command that cancels incoming!");
    }
  }
}
