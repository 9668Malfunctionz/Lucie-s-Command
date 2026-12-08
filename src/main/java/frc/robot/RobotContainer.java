// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import Subsystems.Arm;
import Subsystems.Claw;
import Subsystems.TankDrive;
import Subsystems.Vision;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

public class RobotContainer {
  private final CommandXboxController controller = new CommandXboxController(0);
  private final TankDrive drive = new TankDrive();
  private final Arm arm = new Arm();
  private final Claw claw = new Claw();

  public RobotContainer() {
    drive.init();
    arm.init();
    claw.init();
    new Vision();

    configureDefaultCommands();
    configureBindings();
  }

  private void configureDefaultCommands() {
    drive.setDefaultCommand(drive.runEnd(
        () -> {
          if (RobotState.isTeleop() && RobotState.isEnabled()) {
            drive.arcadeDrive(
                -controller.getLeftY(),
                controller.getLeftX(),
                controller.getHID().getLeftBumperButton());
          } else {
            drive.drive(0.0, 0.0);
          }
        },
        () -> drive.drive(0.0, 0.0)).withName("Manual drive"));

    arm.setDefaultCommand(arm.runEnd(
        () -> {
          if (RobotState.isTeleop() && RobotState.isEnabled()) {
            arm.raise(-controller.getRightY(), controller.getHID().getRightBumperButton());
          } else {
            arm.raise(0.0);
          }
        },
        () -> arm.raise(0.0)).withName("Manual arm"));

    claw.setDefaultCommand(claw.run(() -> {
      if (RobotState.isTeleop() && RobotState.isEnabled()) {
        claw.moveWithTriggers(controller.getLeftTriggerAxis(), controller.getRightTriggerAxis());
      }
    }).withName("Proportional claw"));
  }

  private void configureBindings() {
    // Register close after open so B wins when both buttons are pressed together.
    controller.x().onTrue(claw.runOnce(claw::open)
        .onlyIf(RobotState::isTeleop).withName("Open claw"));
    controller.b().onTrue(claw.runOnce(claw::close)
        .onlyIf(RobotState::isTeleop).withName("Close claw"));
  }

  public void stopClaw() {
    claw.stop();
  }
}
