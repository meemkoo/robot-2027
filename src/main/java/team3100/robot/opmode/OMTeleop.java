// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package team3100.robot.opmode;

import static org.wpilib.units.Units.Meters;

import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;
import team3100.robot.Robot;

@Teleop(name = "Teleoperated", group = "Comp")
public class OMTeleop extends PeriodicOpMode {
  private final Robot robot;

  /** The Robot instance is passed into the opmode via the constructor. */
  public OMTeleop(Robot robot) {
    this.robot = robot;

    // Go to where the elevator starts while the bottom (A) face button is held, and halfway between
    // its limits while the right (B) one is.
    this.robot.driverController.faceDown().whileTrue(robot.elevator.setHeight(Meters.of(0.0)));
    this.robot.driverController.faceRight().whileTrue(robot.elevator.setHeight(Meters.of(7.5)));
    // Drive the elevator with a duty cycle while the left (X) or top (Y) face button is held.
    this.robot.driverController.faceLeft().whileTrue(robot.elevator.set(0.3));
    this.robot.driverController.faceUp().whileTrue(robot.elevator.set(-0.3));
  }

  @Override
  public void disabledPeriodic() {
    /* Called on every robot period while the robot is disabled. */
  }

  @Override
  public void start() {
    /* Called once when the robot is enabled. */
  }

  @Override
  public void periodic() {
    /* Called on every robot period while the robot is enabled. */
  }

  @Override
  public void end() {
    /* Called when the robot is disabled (after previously being enabled). */
  }

  @Override
  public void close() {
    /* Called when the opmode is de-selected / no additional methods will be called. */
  }
}
