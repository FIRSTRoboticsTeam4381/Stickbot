// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import frc.robot.RobotContainer;

/** Add your docs here. */
public class AdvancedCommands 
{
    RobotContainer robot;
  
  public AdvancedCommands(RobotContainer r)
  {
    robot = r;
  }

  /**
   * A command that requires all specials subsystems, but does nothing with them
   * This only exists to prevent control returning to the joystick, and hold mechanisms in place
   * (If you want joystick control back, you will need a button to do so)
   * @return
   */
  public Command holdPositionCommand(){
    return new FunctionalCommand(
      ()->{}, ()->{}, (interrupted)->{}, ()->{return false;}, 
      robot.wrist,robot.extender,robot.swingArm,robot.elevator);
  }



  // TODO This is a good spot to put commands that use multiple subsystems.

}
