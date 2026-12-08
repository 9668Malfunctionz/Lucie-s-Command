// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import Subsystems.Arm;
import Subsystems.Claw;
import Subsystems.TankDrive;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class RobotContainer {
  private final XboxController controller = new XboxController(0);
  private final TankDrive drive = new TankDrive();
  private final Arm arm = new Arm();
  private final Claw claw = new Claw();

  private final Command manualDrive;
  private final Command manualArm;
  private final Command manualClaw;

  public RobotContainer() {
    drive.init();
    arm.init();
    claw.init();

    manualDrive = drive.runEnd(
        () -> drive.arcadeDrive(
            -controller.getLeftY(), controller.getLeftX(), controller.getLeftBumperButton()),
        () -> drive.drive(0.0, 0.0)).withName("Manual drive");

    manualArm = arm.runEnd(
        () -> arm.raise(-controller.getRightY(), controller.getRightBumperButton()),
        () -> arm.raise(0.0)).withName("Manual arm");

    manualClaw = claw.runEnd(() -> {
      if (controller.getBButtonPressed()) {
        claw.close();
      } else if (controller.getXButtonPressed()) {
        claw.open();
      }
    }, claw::stop).withName("Manual claw");
  }

  public void startTeleop() {
    CommandScheduler.getInstance().schedule(manualDrive, manualArm, manualClaw);
  }

  public void stopTeleop() {
    CommandScheduler.getInstance().cancel(manualDrive, manualArm, manualClaw);
  }
}
