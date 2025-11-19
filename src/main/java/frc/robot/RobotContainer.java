// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.function.Supplier;

import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.ScheduleCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandGenericHID;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.AdvancedCommands;
import frc.robot.commands.Autos;
import frc.robot.commands.TeleopSwerve;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.SimMechanism;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Extender;
import frc.robot.subsystems.Swerve;
import frc.robot.subsystems.SwingArm;
import frc.robot.subsystems.Wrist;

@Logged
public class RobotContainer 
{
  
  // Controllers
  public final CommandXboxController driver = new CommandXboxController(0);
  //public final CommandXboxController specialist = new CommandXboxController(4);

  // Button Board
  public CommandGenericHID specialGenericHID = new CommandGenericHID(1);

  //Auto Chooser
  SendableChooser<Autos.PreviewAuto> autoChooser = new SendableChooser<>();
  SendableChooser<Autos.PreviewAuto> autoBuilderChooser = new SendableChooser<>(); // Dont believe we use this

  // Subsystems
  public final Swerve swerve = new Swerve();
  public final Intake intake = new Intake();
  public final Extender extender = new Extender();
  public final SwingArm swingArm = new SwingArm(extender);
  public final Wrist wrist = new Wrist();
  public final Elevator elevator = new Elevator();
  public final AdvancedCommands aCommands;
  public static Boolean mode = false;

  public final SimMechanism simMechanism = new SimMechanism();

  // Constructor: set u%p the robot! 
  public RobotContainer() 
  {
    robotReference = this;

    aCommands = new AdvancedCommands(robotReference);

    
    // Add auto controls to the dashboard
    SmartDashboard.putData("Choose Auto:", autoChooser);
    //SmartDashboard.putData("Choose Reef Position:", autoBuilderChooser); // nevermind
    SmartDashboard.putString("Choose Reef Branch", ""); // When changed also change the key in Autos.java

    SmartDashboard.putString("Choose Level:", "");
    SmartDashboard.putData(CommandScheduler.getInstance());
    autoChooser.onChange((listener) -> listener.showPreview());
    SmartDashboard.putNumber("Start Delay",0);
    NamedCommands.registerCommand("Coral", intake.coralInOrOut());
    NamedCommands.registerCommand("Algae In", intake.algaeIntake());
    NamedCommands.registerCommand("Algae Out", intake.algaeEject());
    NamedCommands.registerCommand("Hold", intake.holdAlgae());
    NamedCommands.registerCommand("Up", wrist.algaeHold());
    
    NamedCommands.registerCommand("Algae Intake/Outtake On", aCommands.algaeInOrOut());
    NamedCommands.registerCommand("Coral Station", aCommands.coralStation());
    NamedCommands.registerCommand("Barge", aCommands.barge());

    NamedCommands.registerCommand("BargeR", aCommands.bargeR());
    
    NamedCommands.registerCommand("L1", aCommands.l1());
    NamedCommands.registerCommand("L2", aCommands.l2());
    NamedCommands.registerCommand("L3", aCommands.l3());
    NamedCommands.registerCommand("L4", aCommands.l4A());

    NamedCommands.registerCommand("AlgaeL2", aCommands.algael2());
    NamedCommands.registerCommand("AlgaeL3", aCommands.algael3());
    

    NamedCommands.registerCommand("Level", aCommands.l4()); // Auto Chooser Level // Currently L4L because level is not fully functioning

    NamedCommands.registerCommand("Zero", aCommands.zeroEverything());



    // Set up autonomous picker
    // Add any autos you want to be able to select below
    // NOTE: This needs to be executed AFTER all NamedCommands have been registered!
    autoChooser.setDefaultOption("None", Autos.none());

    
    // Configure button bindings
    configureBindings();
  }

  private void configureBindings() {
    driver.start()
      .onTrue(new InstantCommand(() -> swerve.zeroYaw()).ignoringDisable(true));
    swerve.setDefaultCommand(new TeleopSwerve(swerve, 
            driver::getLeftY,
            driver::getLeftX,
            driver::getRightX,
             true,
            driver.leftBumper()::getAsBoolean/*,
            driver.b()::getAsBoolean*/));

      specialGenericHID.button(7).and(() -> mode).onTrue(aCommands.groundPickup());
      //specialist.a().and(() -> !mode).onTrue(aCommands.coralStationL1()); 
      specialGenericHID.button(8).onTrue(aCommands.coralStation());
      specialGenericHID.button(9).onTrue(aCommands.hang());
      specialGenericHID.button(10).onTrue(aCommands.groundPickup());
      specialGenericHID.button(11).onTrue(aCommands.algaeInOrOut());
      specialGenericHID.button(12).onTrue(aCommands.bargeR());
      specialGenericHID.button(13).onTrue(aCommands.processor());
      
      specialGenericHID.button(2).onTrue(aCommands.l4());
      specialGenericHID.button(3).onTrue(aCommands.l3());
      specialGenericHID.button(4).onTrue(aCommands.l2());
      specialGenericHID.button(5).onTrue(aCommands.l1()); 

      // dunnno intake thing
      //specialGenericHID.button(2).and(new Trigger(intake.hasAlgae)).whileTrue(intake.coralIntake());

      specialGenericHID.button(6).onTrue(aCommands.algael3());
      specialGenericHID.button(7).onTrue(aCommands.algael2());
      
      
      specialGenericHID.button(1).and(()->(swingArm.angle.getPosition() < 0.2)).onTrue(aCommands.proZeroEverything());
      specialGenericHID.button(1).and(()->(swingArm.angle.getPosition() > 0.2)).onTrue(aCommands.zeroEverything());

      //elevator joystick controls
      elevator.setDefaultCommand(elevator.nothing());

      //wrist triggers  
      wrist.setDefaultCommand(wrist.nothing());

      //swing joystick controls
      swingArm.setDefaultCommand(swingArm.nothing());

      //extend joystick
      extender.setDefaultCommand(extender.nothing());

      specialGenericHID.axisGreaterThan(0, Constants.boardStickDeadband).or(specialGenericHID.axisLessThan(0, -Constants.boardStickDeadband)).or(specialGenericHID.axisGreaterThan(1, Constants.boardStickDeadband)).or(specialGenericHID.axisLessThan(1, -Constants.boardStickDeadband)).or(specialGenericHID.axisGreaterThan(2, Constants.boardStickDeadband)).or(specialGenericHID.axisLessThan(2, -Constants.boardStickDeadband)).or(specialGenericHID.axisGreaterThan(3, Constants.boardStickDeadband)).or(specialGenericHID.axisLessThan(3, -Constants.boardStickDeadband)).whileTrue(
        new ParallelCommandGroup(
          elevator.joystickCtrl(interpolateJoystick(() ->specialGenericHID.getRawAxis(0), Constants.stickDeadband)),
          wrist.joystickCtrl(interpolateJoystick(() ->specialGenericHID.getRawAxis(1), Constants.stickDeadband)),
          swingArm.swing(interpolateJoystick(() ->specialGenericHID.getRawAxis(2), Constants.stickDeadband)),
          extender.extend(interpolateJoystick(() ->specialGenericHID.getRawAxis(3), Constants.stickDeadband))
        ));

     
    }

  public Command getAutonomousCommand() 
  {
    double startDelay=SmartDashboard.getNumber("Start Delay", 0);


    return new SequentialCommandGroup( 
      new WaitCommand(startDelay), 
      new ScheduleCommand(autoChooser.getSelected().auto)); 
  }


  /**
   * Smooths joystic input for easier precice control without sacrificing full power.
   * @param in Input from joystic
   * @param deadzone Joystick deadzone
   * @return Transformed output
   */
  public static Supplier<Double> interpolateJoystick(Supplier<Double> in, double deadzone)
  {
      return () -> interpolateNow(in.get(), deadzone);
  }

  public static double interpolateNow(double in, double deadzone)
  {
      if(Math.abs(in) < deadzone)
          return 0.0;
      else if (in>0)
          return Math.pow((in - deadzone)*(1.0/(1.0-deadzone)), 3);
      else 
          return -Math.pow((-in - deadzone)*(1.0/(1.0-deadzone)), 3);
  }

    
  // Static reference to the robot class
  // Previously we used static subsystems, but this appears to break things in 2025
  // Use getRobot() to get the robot object
  private static RobotContainer robotReference;

  /**
   * Get a reference to the RobotContainer object in use
   * @return the active RobotContainer object
   */
  public static RobotContainer getRobot()
  {
    return robotReference;
  }

 
}
