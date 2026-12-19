// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package team3100.robot;

import static org.wpilib.units.Units.Meters;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.system.Notifier;
import org.wpilib.telemetry.Telemetry;
import team3100.robot.mechanisms.ElevatorMech;
import team3100.robot.mechanisms.ShoulderMech;
import team3100.robot.opmode.OMAuton;
import team3100.robot.opmode.OMTeleop;

/**
 * The methods in this class are called automatically as described in the OpModeRobot documentation.
 * OpMode classes anywhere in the package (or sub-packages) where this class is located are
 * automatically registered to display in the Driver Station. If you change the name of this class
 * or the package after creating this project, you must also update the Main.java file in the
 * project.
 */
public class Robot extends OpModeRobot {
  private final Scheduler scheduler = Scheduler.getDefault();

  public final ShoulderMech shoulder = new ShoulderMech();
  public final ElevatorMech elevator = new ElevatorMech();
  public final CommandGamepad driverController = new CommandGamepad(0);

  private Notifier simulationNotifier;

  public Robot() {
    clearOpModes();

    addAnnotatedOpMode(OMTeleop.class);
    addAnnotatedOpMode(OMAuton.class);

    publishOpModes();

    elevator.setDefaultCommand(elevator.hold(Meters.of(1)));
  }

  @Override
  public void robotPeriodic() {
    elevator.periodic();
    scheduler.run();

    Telemetry.log("Scheduler", scheduler, Scheduler.proto);
  }

  @Override
  public void simulationInit() {
    // Runs once when the simulation starts. Steps the elevator's simulation in its own
    // Notifier, every robot loop period, as the YAMS examples do.
    simulationNotifier = new Notifier(elevator::simulationPeriodic);
    simulationNotifier.setName("Elevator Simulation");
    simulationNotifier.startPeriodic(getPeriod() / 2);
  }
}
