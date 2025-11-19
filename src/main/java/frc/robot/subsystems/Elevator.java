package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.sim.SparkFlexSim;
import com.revrobotics.spark.SparkFlex;

import java.util.function.Supplier;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;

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
public class Elevator extends SubsystemBase
{
    private SparkFlex elevator1;
    private SparkFlex elevator2;

    private SparkFlexSim simElevatorController;
    private ElevatorSim elevatorPhysics;

  // create Elevator
  public Elevator() 
  {
    elevator1 = new SparkFlex(50, MotorType.kBrushless);
    elevator2 = new SparkFlex(51, MotorType.kBrushless);
    SparkFlexConfig elevator1Config = new SparkFlexConfig();
      elevator1Config
        .smartCurrentLimit(80)
        .idleMode(IdleMode.kBrake)
        .limitSwitch.forwardLimitSwitchEnabled(true).reverseLimitSwitchEnabled(true);
    
    SparkFlexConfig elevator2Config = new SparkFlexConfig();
      elevator2Config
        .apply(elevator1Config)
        .follow(elevator1,true)
        .limitSwitch.forwardLimitSwitchEnabled(true).reverseLimitSwitchEnabled(true);

    // SIMULATION ONLY
    elevator1Config.encoder.positionConversionFactor(208.3);

    elevator1Config.closedLoop
      .p(0.09)
      .i(0)
      .d(0)
      .outputRange(-1, 1);
    
    elevator1.configure(elevator1Config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    elevator2.configure(elevator2Config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    elevator1.getEncoder().getPosition();

    simElevatorController = new SparkFlexSim(elevator1, DCMotor.getNeoVortex(2));

    
    elevatorPhysics = new ElevatorSim(DCMotor.getNeoVortex(2),
     1,
      10,
      0.0047746482,
        0,
         1.5,
          false,
           0
          );
  }


  // up/down joystickCtrl
  public Command joystickCtrl(Supplier<Double> joystickValue) 
  {
    return new RepeatCommand(
      new InstantCommand(() -> elevator1.set(-joystickValue.get()), this));
  }
  public Command nothing() 
  {
    return new RepeatCommand(
      new InstantCommand(() -> elevator1.set(0), this));
  }

  // GO TO  command
  public Command elevatorTo(double distance) 
  {
    return new SparkPosition(elevator1, distance, 1.0, this);
  } 


  // preset position commands:
  public Command l1() 
  {
    return elevatorTo(0).withName("Level 1");
  }
  public Command l2() 
  {
    return elevatorTo(0).withName("Level 2");
  }
  public Command l3() 
  {
    return elevatorTo(20.4).withName("Level 3");
  }
  public Command l4() 
  {
    return elevatorTo(51.5).withName("Level 4");
  }

  

  
  public Command coralStation()
  {
    return elevatorTo(0).withName("Coral Station");
  }
  
  
  public Command hang() {
    return elevatorTo(0).withName("Hang");
  }
  public Command processor() {
    return elevatorTo(33).withName("Processor");
  }
  public Command up() {
    return elevatorTo(50).withName("Processor");
  }

  public Command groundPickup() {
    return elevatorTo(11).withName("Ground Pickup");
  }

  public Command barge() {
    return elevatorTo(51.5).withName("Barge");
  }
  public Command algaeHold() {
    return elevatorTo(0).withName("Algae Hold");
  }

  
  public Command zero() {
    return elevatorTo(0).withName("Zeroing");
  }

  @Override 
  public void periodic() 
  {
    // This method will be called once per scheduler run
      SmartDashboard.putData(this);
      SmartDashboard.putNumber("Position", elevator1.get());

      //RobotContainer.getRobot().simMechanism.setElevator(elevator1.getEncoder().getPosition());
      RobotContainer.getRobot().simMechanism.setElevator(elevatorPhysics.getPositionMeters());
    }



  public void simulationPeriodic() {
    // In this method, we update our simulation of what our arm is doing
    // First, we set our "inputs" (voltages)
    elevatorPhysics.setInput(simElevatorController.getAppliedOutput() * RoboRioSim.getVInVoltage());

    // Next, we update it. The standard loop time is 20ms.
    elevatorPhysics.update(0.02);

    // Let's assume 50 rotations = 1 meter

    // Now, we update the Spark Flex
    simElevatorController.iterate(    
      // This does NOT make sense, but for some reason it doesn't work if I try to make it make sense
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
    //elevator1.getEncoder().setPosition(elevatorPhysics.getPositionMeters() * 50 / 1.5);
}
}
