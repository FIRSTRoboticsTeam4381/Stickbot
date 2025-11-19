// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;

/** Add your docs here. */
public class SimMechanism {

    private Mechanism2d mech;
    private MechanismRoot2d root;
    private MechanismLigament2d elevator;
    private MechanismLigament2d arm;
    private MechanismLigament2d wrist;


    public SimMechanism()
    {
        mech = new Mechanism2d(10, 10);
        root = mech.getRoot("main", 5, 0);

        elevator = root.append(new MechanismLigament2d("elevator", 3, 90));
        arm = elevator.append(new MechanismLigament2d("arm", 1, 0));
        wrist = arm.append(new MechanismLigament2d("wrist", 1, 10));

        elevator.setColor(new Color8Bit(Color.kBlue));
        elevator.setLineWeight(30);

        arm.setColor(new Color8Bit(Color.kMagenta));
        arm.setLineWeight(10);

        wrist.setColor(new Color8Bit(Color.kGreen));
        wrist.setLineWeight(5);

        SmartDashboard.putData("sim", mech);
    }



    public void setElevator(double position)
    {
        // Aiming for now for min of 1, max of 5is in sim gui
        // IRL goes from 0 to 51.5
        //elevator.setLength(1 + (position/ 12.0));
        elevator.setLength(1 + (position / 1.5 * 5));
    }

    public void setArm(double position)
    {
       // 0.5 is straight up
       arm.setAngle(Rotation2d.fromRadians(position));
    }

    public void setExtender(double position)
    {
        arm.setLength(1.5 + (position * 1.5));
    }

    public void setWrist(double position)
    {
        wrist.setAngle(Rotation2d.fromRadians(position));
    }

    
}
