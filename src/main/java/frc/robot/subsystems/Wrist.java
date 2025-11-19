// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.function.Supplier;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.sim.SparkFlexSim;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.BatterySim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RepeatCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotContainer;
import frc.robot.commands.SparkPosition;

@Logged
public class Wrist extends SubsystemBase 
{
    public SparkFlex wrist1; // Currently assuming one motor on the wrist

    public AbsoluteEncoder position;

    public Supplier<Double> joystickValue;

    public ClosedLoopConfig wristCLC;

    public double value;

    private double initialPos;

    private SparkFlexSim simArmController;
  private SingleJointedArmSim armPhysics;

  //create Wrist
  public Wrist() {
    wrist1 = new SparkFlex(56, MotorType.kBrushless);

    SparkFlexConfig wrist1Config = new SparkFlexConfig();
      wrist1Config
      .smartCurrentLimit(50)
      .idleMode(IdleMode.kBrake)
      .absoluteEncoder.positionConversionFactor(1.5625).inverted(true);


      // Simulation specific!
      wrist1Config.encoder.positionConversionFactor(360*2);

      wrist1Config.closedLoop
      //.feedbackSensor(FeedbackSensor.kAbsoluteEncoder)

      .p(20, ClosedLoopSlot.kSlot0)
      .i(0, ClosedLoopSlot.kSlot0)
      .d(2, ClosedLoopSlot.kSlot0)

      .p(15, ClosedLoopSlot.kSlot1)
      .i(0, ClosedLoopSlot.kSlot1)
      .d(2, ClosedLoopSlot.kSlot1)

      .outputRange(-1,1);

    wrist1.configure(wrist1Config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    
    
    
    
    

    initialPos = wrist1.getAbsoluteEncoder().getPosition();
    initialPos = wrist1.getEncoder().getPosition();


    this.setDefaultCommand( // Stop motor I think
        new FunctionalCommand(() -> {
        },
            () -> wrist1.set(0),
            (killed) -> {
            },
            () -> {
              return false;
            },
            this));

    value = 0;

    wrist1.getAbsoluteEncoder().getPosition();

    simArmController = new SparkFlexSim(wrist1, DCMotor.getNeoVortex(1));
    armPhysics = new SingleJointedArmSim(DCMotor.getNeoVortex(1),
     50,
      1,
       0.3,
        -Math.PI * 0.95,
         Math.PI * 0.95,
          false,
           0
          );
  }

  public Command joystickCtrl(Supplier<Double> JoystickValue) 
  {
    return new RepeatCommand(
      new InstantCommand(() -> wrist1.set(JoystickValue.get()), this));
  }
  public Command nothing() 
  {
    return new RepeatCommand(
      new InstantCommand(() -> wrist1.set(0), this));
  }

 

  public Command wristPosition(double position) 
  {
    return new SparkPosition(wrist1, position, 5, this).withName("Wrist to" + position); // Will add positions later // TODO arbitrary feedforward will need to be included
  }
  public void setPositionReference(double angle)
  {
    wrist1.getClosedLoopController().setReference(angle, ControlType.kPosition); // TODO arbitrary feedforward will need to be included
  }


  // Level commands
  public Command l1() 
  {
    return wristPosition(45).withName("Level 1"); 
  }
  public Command l2() 
  {
    return wristPosition(-45).withName("Level 2");
  }
  public Command l3() 
  {
    return wristPosition(0).withName("Level 3");
  }
  public Command l4() 
  {
    return wristPosition(-90).withName("Level 4");
  }

  public Command algael2() 
  {
    return wristPosition(90).withName("Algae Level 2");
  }
  public Command algael3() 
  {
    return wristPosition(170).withName("Algae Level 3");
  }

  public Command coralStation() 
  {
    return wristPosition(-170).withName("Wrist Coral Station");
  }
  public Command coralStationL1() 
  {
    return wristPosition(45).withName("Wrist Coral Station L1");
  }
  
  public Command hang() {
    return wristPosition(0).withName("Hang");
  }

  public Command processor() 
  {
    return wristPosition(45).withName("Processor Scoring");
  }
  public Command preprocessor() 
  {
    return wristPosition(30).withName("Preprocessor");
  }

  public Command bargeCommand() 
  {
    return wristPosition(60).withName("Barge Scoring");
  }
  
  public Command algaeHold() {
    return wristPosition(-30).withName("Algae Hold");
  }


  
  public Command groundPickup() 
  {
    return wristPosition(90).withName("Wrist Ground Pickup"); // Will need to change #s
  }
  public Command barge() 
  {
    return wristPosition(-90).withName("Barge"); // Will need to change #s
  }

  public Command bargeR() 
  {
    return wristPosition(90).withName("BargeR"); // Will need to change #s
  }
  

  public Command zero() 
  {
    return wristPosition(0).withName("Zero");
  }
  // WILL NEED TO PROGRAM TO MAKE THE WRIST PARALLEL WITH GROUND(?)UNTIL IT IS INTO THE FINAL POSITION TO SCORE


  
  @Override
  public void periodic() 
  {
    // This method will be called once per scheduler run
    
    SmartDashboard.putData(this);

     RobotContainer.getRobot().simMechanism.setWrist(armPhysics.getAngleRads());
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
    //wrist1.getEncoder().setPosition(Units.radiansToDegrees(armPhysics.getAngleRads()));
}

}
