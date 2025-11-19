// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.function.Supplier;

import com.revrobotics.sim.SparkFlexSim;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.pathplanner.lib.config.RobotConfig;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.BatterySim;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RepeatCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotContainer;
import frc.robot.commands.SparkPosition;

@Logged
public class Extender extends SubsystemBase 
{
    public final double MAX_EXTENSION = 103.725; // TODO

    public SparkFlex extend1;

    public static final double extendL4 = 0;
    public static final double extendL3 = 0;
    public static final double extendL2 = 0;
    public static final double extendl1R = 0;

    private SparkFlexSim simElevatorController;
    private ElevatorSim elevatorPhysics;

  // create Extender
  public Extender() 
  {
    extend1 = new SparkFlex(54, MotorType.kBrushless);

    SparkFlexConfig extend1Config = new SparkFlexConfig();

    extend1Config
      .smartCurrentLimit(40)
      .idleMode(IdleMode.kBrake)
      .inverted(false)
      .limitSwitch.forwardLimitSwitchEnabled(true).reverseLimitSwitchEnabled(true);
    extend1Config.closedLoop
      .p(10)
      .i(0)
      .d(0);


    // Only makes sense in sim
    extend1Config.encoder.positionConversionFactor(1400);

    extend1.configure(extend1Config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    extend1.getEncoder().getPosition();

    simElevatorController = new SparkFlexSim(extend1, DCMotor.getNeoVortex(1));
    elevatorPhysics = new ElevatorSim(DCMotor.getNeoVortex(1),
     1,
      10,
      0.0047746482,
        0,
         0.5,
          false,
           0
          );
  }


  public double getExtension()
  {
    return extend1.get();
  }


  //GO TO command
  public Command extenderTo(double distance)
  {
    return new SparkPosition(extend1, distance, 1.0, this).withName("Going to "+ distance);
  }


  public Command extend(Supplier<Double> joystickValue)
  {
    return new RepeatCommand(
      new InstantCommand(() -> extend1.set(-joystickValue.get()), this));
  }
  public Command nothing() 
  {
    return new RepeatCommand(
      new InstantCommand(() -> extend1.set(0), this));
  }


  // GO TO command
  public Command extendTo(double distance) 
  {
    return new SparkPosition(extend1, distance, 1.0, this);
  } 


  // preset reef position commands:
  public Command l1()
  {
    return extendTo(0).withName("Level 1");
  }
  public Command l2()
  {
    return extendTo(0).withName("Level 2");
  }
  public Command l3()
  {
    return extendTo(0).withName("Level 3");
  }
  public Command l4()
  {
    return extendTo(0).withName("Level 4");
  }

  
  
  public Command coralStation()
  {
    return extendTo(0).withName("Coral Station");
  }

  public Command hang() {
    return extendTo(0).withName("Hang");
  }
  
  public Command processor()
  {
    return extendTo(0).withName("Processor");
  }

  public Command barge() 
  {
    return extendTo(90.6).withName("Barge");
  }


  public Command groundPickup()
 {
    return extendTo(0).withName("Ground Pickup");
 }  

  public Command algaeHold() {
    return extendTo(0).withName("Algae Hold");
  }

  public Command zero() 
  {
    return extendTo(0).withName("Zero");
  }

  @Override
  public void periodic() 
  {
    // This method will be called once per scheduler run
      SmartDashboard.putData(this);

      RobotContainer.getRobot().simMechanism.setExtender(elevatorPhysics.getPositionMeters());
  }

  public double getPosition(){
    return extend1.getEncoder().getPosition();
  }

  public void simulationPeriodic() {
    // In this method, we update our simulation of what our arm is doing
    // First, we set our "inputs" (voltages)
    elevatorPhysics.setInput(simElevatorController.getAppliedOutput() * RoboRioSim.getVInVoltage());

    // Next, we update it. The standard loop time is 20ms.
    elevatorPhysics.update(0.02);

    // Now, we update the Spark Flex
    simElevatorController.iterate(
        Units.radiansPerSecondToRotationsPerMinute( // motor velocity, in RPM
            elevatorPhysics.getVelocityMetersPerSecond()),
        RoboRioSim.getVInVoltage(), // Simulated battery voltage, in Volts
        0.02); // Time interval, in Seconds

    // SimBattery estimates loaded battery voltages
    // This should include all motors being simulated
    RoboRioSim.setVInVoltage(
        BatterySim.calculateDefaultBatteryLoadedVoltage(elevatorPhysics.getCurrentDrawAmps()));

    // Update any external GUI displays or values as desired
    // For example, a Mechanism2d Arm based on the simulated arm angle
    //m_arm.setAngle(Units.radiansToDegrees(m_armSim.getAngleRads()));
    //extend1.getEncoder().setPosition(elevatorPhysics.getPositionMeters() * 50 / 1.5);
}

}
