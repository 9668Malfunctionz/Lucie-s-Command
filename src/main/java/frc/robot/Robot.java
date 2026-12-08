// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot extends TimedRobot {
  private final RobotContainer container = new RobotContainer();
  private Command autonomous;

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  @Override
  public void autonomousInit() {
    autonomous = container.getAutonomousCommand();
    if (autonomous != null) {
      CommandScheduler.getInstance().schedule(autonomous);
    }
  }

  @Override
  public void autonomousExit() {
    if (autonomous != null) {
      CommandScheduler.getInstance().cancel(autonomous);
    }
  }

  @Override
  public void teleopExit() {
    container.stopClaw();
  }
}
