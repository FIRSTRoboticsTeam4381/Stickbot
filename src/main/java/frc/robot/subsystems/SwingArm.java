// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import java.util.function.Supplier;

import com.pathplanner.lib.config.RobotConfig;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.sim.SparkFlexSim;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.BatterySim;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RepeatCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotContainer;
import frc.robot.commands.SparkPosition;
import frc.robot.commands.SparkPositionProfiled;


@Logged
public class SwingArm extends SubsystemBase 
{
  /** Creates a new SwingArm. */

  public SparkFlex rotate1;
  public SparkFlex rotate2;
  
  public RelativeEncoder angle;
  public double curAng;

  private Extender extender;

  private SparkFlexSim simArmController;
  private SingleJointedArmSim armPhysics;

  /** This is the ground intake **/
  public SwingArm(Extender extender)
  {
    rotate1 = new SparkFlex(52, MotorType.kBrushless);
    rotate2 = new SparkFlex(53, MotorType.kBrushless);
    
    angle = rotate1.getEncoder();
    

    this.extender=extender;
    

    SparkMaxConfig rotateConfig1 = new SparkMaxConfig();
    SparkMaxConfig rotateConfig2 = new SparkMaxConfig();

    rotateConfig1
      .smartCurrentLimit(80)
      .idleMode(IdleMode.kBrake)
      .inverted(false)
      .absoluteEncoder.inverted(true);
    
    // Simulation seems to be 1:1 on the arm by default
    rotateConfig1.encoder.positionConversionFactor(360*2);

    rotateConfig1.closedLoop
      //.feedbackSensor(FeedbackSensor.kPrimaryEncoder)
      .p(20.5)
      .i(0)
      .d(0)
      .outputRange(-1, 1);
    rotateConfig2

      .apply(rotateConfig1)
      .follow(rotate1)
      .idleMode(IdleMode.kBrake);
    
      

    rotate1.configure(rotateConfig1, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    rotate2.configure(rotateConfig2, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    
    /*
    this.setDefaultCommand(
      new FunctionalCommand(() -> {}, 
      () -> rotate.set(0), 
      (killed) -> {}, 
      () -> {return false;}, 
      this)
    );
  
    */

    rotate1.getEncoder().getVelocity();
    rotate2.getEncoder().getVelocity();
    angle.getPosition();


    simArmController = new SparkFlexSim(rotate1, DCMotor.getNeoVortex(2));
    armPhysics = new SingleJointedArmSim(DCMotor.getNeoVortex(2),
     50,
      5,
       1,
        -Math.PI * 0.95,
         Math.PI * 0.95,
          false,
           0
          );
    
  }

  

  public Command goToAngle(double angle)
  {
    return new SparkPosition(rotate1, angle, 5, this).withName("Rotating to " + angle); // TODO arbitrary feedforward will need to be included
  }
  

  public Command l1() 
  {
    return goToAngle(90).withName("Level 1");
  }

  public Command l2() 
  {
    return goToAngle(-90).withName("Level 2");
  }

  public Command l3() 
  {
    return goToAngle(45).withName("Level 3");
  }

  public Command l4() 
  {
    return goToAngle(135).withName("Level 4");
  }

  public Command algael2() 
  {
    return goToAngle(90).withName("Algae Level 2");
  }

  public Command algael3() 
  {
    return goToAngle(-90).withName("Algae Level 3");
  }


  public Command coralStation() 
  {
    return goToAngle(45).withName("Coral Station");
  }
  public Command coralStationL1() 
  {
    return goToAngle(-45).withName("Coral Station L1");
  }

  public Command hang() {
    return goToAngle(60).withName("Hang");
  }

  public Command processor()
  {
    return goToAngle(135).withName("Processor");
  }

  public Command groundPickup() {
    return goToAngle(170).withName("Ground Pickup");
  }

  public Command barge() {
    return goToAngle(0).withName("Barge");
  }

  public Command algaeHold() {
    return goToAngle(20).withName("Algae Hold");
  }

  public Command swing(Supplier<Double> joystickValue) 
  {
    return new RepeatCommand(
      new InstantCommand(() -> rotate1.set(-joystickValue.get()), this));
  }
  public Command nothing() 
  {
    return new RepeatCommand(
      new InstantCommand(() -> rotate1.set(0), this));
  }

  public Command zero() 
  {
    return goToAngle(0).withName("Zero");
  }

 
  

   @Override
  public void periodic() 
  {
   
      SmartDashboard.putData(this);
      curAng = angle.getPosition();

      SmartDashboard.putNumber("SwingArm pos", armPhysics.getAngleRads());

    RobotContainer.getRobot().simMechanism.setArm(armPhysics.getAngleRads());
  }


  public void simulationPeriodic() {
    // In this method, we update our simulation of what our arm is doing
    // First, we set our "inputs" (voltages)
    armPhysics.setInput(simArmController.getAppliedOutput() * RoboRioSim.getVInVoltage());

    // Next, we update it. The standard loop time is 20ms.
    armPhysics.update(0.02);

    // Now, we update the Spark Flex
    simArmController.iterate(
        Units.radiansPerSecondToRotationsPerMinute( // motor velocity, in RPM
            armPhysics.getVelocityRadPerSec()),
        RoboRioSim.getVInVoltage(), // Simulated battery voltage, in Volts
        0.02); // Time interval, in Seconds

    // SimBattery estimates loaded battery voltages
    // This should include all motors being simulated
    RoboRioSim.setVInVoltage(
        BatterySim.calculateDefaultBatteryLoadedVoltage(armPhysics.getCurrentDrawAmps()));

    // Update any external GUI displays or values as desired
    // For example, a Mechanism2d Arm based on the simulated arm angle
    //m_arm.setAngle(Units.radiansToDegrees(m_armSim.getAngleRads()));
    //rotate1.getEncoder().setPosition(Units.radiansToDegrees(armPhysics.getAngleRads()));
  }

}
