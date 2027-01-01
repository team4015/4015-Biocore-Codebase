// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.SwerveJoystickCommand;
import frc.robot.swerve.Drivetrain;

public class RobotContainer {

  private final Drivetrain swerveSubsystem = new Drivetrain();
  private final CommandXboxController cmdXboxController = new CommandXboxController(0);
  private final boolean fieldOriented = true;

  public RobotContainer() {
    //Set the default command of the robot to be the swerve command. 
    //The default command is automatically scheduled (run) when no other commands are scheduled.
    swerveSubsystem.setDefaultCommand(new SwerveJoystickCommand(
      swerveSubsystem, 
      () -> -cmdXboxController.getLeftY(), 
      () -> -cmdXboxController.getLeftX(), 
      () -> -cmdXboxController.getRightX(), 
      () -> fieldOriented
      ));
    configureBindings();

    //Use Commands.runOnce anytime you want to bind a void method to a button
    cmdXboxController.b().toggleOnTrue(Commands.runOnce(swerveSubsystem::zeroHeading)); 
  }

  private void configureBindings() {}

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
