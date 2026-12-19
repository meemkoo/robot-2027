package team3100.robot.mechanisms;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.controller.ElevatorFeedforward;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Distance;
import yams.commands3.config.SmartMotorControllerConfig;
import yams.commands3.mechanisms.Elevator;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.config.ElevatorConfig;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.remote.TalonFXWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;

public class ElevatorMech implements Mechanism {

  // The vendor motor controller object: a Talon FX with CAN ID 50 on CAN bus CAN_S0.
  private final TalonFX rawMotor = new TalonFX(50, new CANBus(CANPort.CAN_S0));

  // What the motor controller should do: its control mode, gains, gearing and limits.
  private final SmartMotorControllerConfig motorConfig =
      new SmartMotorControllerConfig(this)
          .withControlMode(ControlMode.CLOSED_LOOP)
          .withDrumRadius(Inches.of(0.25), 22)
          .withClosedLoopController(70.0, 0.0, 0.0)
          .withSimClosedLoopController(70.0, 0.0, 0.0)
          .withTrapezoidalProfile(MetersPerSecond.of(20.0), MetersPerSecondPerSecond.of(20.0))
          .withFeedforward(new ElevatorFeedforward(0.0, 0.0, 0.0, 0.0))
          .withSimFeedforward(new ElevatorFeedforward(0.0, 0.0, 0.0, 0.0))
          .withGearing(new MechanismGearing(1.0))
          .withCascadingElevatorStages(2)
          .withMotorInverted(false)
          .withZeroPower(MotorMode.BRAKE)
          .withStatorCurrentLimit(Amps.of(80.0))
          .withSupplyCurrentLimit(Amps.of(40.0))
          .withMomentOfInertia(KilogramSquareMeters.of(15))
          .withStartingPosition(Meters.of(0.0))
          .withSoftLimits(Meters.of(0.0), Meters.of(15.0))
          .withTelemetry("ElevatorMotor", TelemetryVerbosity.HIGH);

  private final SmartMotorController motor =
      new TalonFXWrapper(rawMotor, DCMotor.getKrakenX60(1), motorConfig);

  private final ElevatorConfig elevatorConfig =
      new ElevatorConfig()
          .withHardLimits(Meters.of(0.0), Meters.of(15.0))
          .withCarriageWeight(Kilograms.of(5.0))
          .withTelemetry("Elevator", TelemetryVerbosity.HIGH);

  // The elevator mechanism.
  private final Elevator elevator = new Elevator(elevatorConfig, motor);

  /** Go to a height and hold it. This command does not end on its own. */
  public Command setHeight(Distance height) {
    return elevator.setHeight(height);
  }

  /** Go to a height, and end once the carriage is within the tolerance of it. */
  public Command moveTo(Distance height, Distance tolerance) {
    return elevator.runTo(height, tolerance);
  }

  /** Drive the elevator with a duty cycle from -1 to 1. The closed loop is not used. */
  public Command set(double dutyCycle) {
    return elevator.set(dutyCycle);
  }

  /** True while the carriage is within a tolerance of a height. */
  public Trigger near(Distance height, Distance tolerance) {
    return elevator.near(height, tolerance);
  }

  /** Hold a height at the lowest priority, so that any other elevator command can interrupt it. */
  public Command hold(Distance height) {
    return run(coroutine -> coroutine.await(elevator.setHeight(height)))
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Elevator Hold");
  }

  /** Call this from Robot.robotPeriodic(), before the scheduler runs. */
  public void periodic() {
    // Publishes the elevator's telemetry, and applies anything changed through live tuning.
    elevator.updateTelemetry();
  }

  /** Steps the simulation. Robot runs it in its own Notifier, started in Robot.simulationInit(). */
  public void simulationPeriodic() {
    // Runs the elevator's physics simulation.
    elevator.simIterate();
  }
}
