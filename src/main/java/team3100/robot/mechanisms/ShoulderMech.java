package team3100.robot.mechanisms;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;
import static org.wpilib.units.Units.Rotations;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;
import yams.commands3.config.SmartMotorControllerConfig;
import yams.commands3.mechanisms.Arm;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.config.ArmConfig;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.remote.TalonFXWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;

public class ShoulderMech implements Mechanism {

  // The vendor motor controller object: a Talon FX with CAN ID 40 on CAN bus CAN_S0.
  private final TalonFX rawMotor = new TalonFX(40, new CANBus(CANPort.CAN_S0));
  // The CTRE CANcoder with CAN ID 21 on CAN bus CAN_S0, which knows where the arm is when
  // the robot turns on.
  // A CTRE CANcoder with CAN ID 21 on CAN bus CAN_S0.
  private final CANcoder cancoder = new CANcoder(21, new CANBus(CANPort.CAN_S0));

  // What the motor controller should do: its control mode, gains, gearing and limits.
  private final SmartMotorControllerConfig motorConfig =
      new SmartMotorControllerConfig(this)
          .withControlMode(ControlMode.CLOSED_LOOP)
          // Feedback constants (PID), in volts per rotation of error, on the real robot and in
          // simulation.
          .withClosedLoopController(70.0, 0.0, 0.0)
          .withSimClosedLoopController(70.0, 0.0, 0.0)
          // The fastest the closed loop is allowed to move and accelerate the arm.
          .withTrapezoidalProfile(RadiansPerSecond.of(20.0), RadiansPerSecondPerSecond.of(20.0))
          // Feedforward constants, in volts per rotation per second, on the real robot and in
          // simulation.
          .withFeedforward(new ArmFeedforward(0.0, 0.0, 0.0, 0.0))
          .withSimFeedforward(new ArmFeedforward(0.0, 0.0, 0.0, 0.0))
          // Gearing from the motor rotor to the arm: 1.0 motor rotations per arm rotation.
          .withGearing(new MechanismGearing(1.0))
          // The arm's length and mass, used by the simulation.
          .withMomentOfInertia(Meters.of(1.0), Kilograms.of(3.0))
          .withMotorInverted(false)
          .withZeroPower(MotorMode.BRAKE)
          .withStatorCurrentLimit(Amps.of(80.0))
          .withSupplyCurrentLimit(Amps.of(40.0))
          // Where the arm is when the robot turns on.
          // Simulation has no encoder, so it starts here. The real robot reads the encoder.
          .withSimStartingPosition(Degrees.of(0.0))
          // The closed loop will not take the arm past these angles.
          .withSoftLimits(Degrees.of(0.0), Degrees.of(15.0))
          // The CTRE CANcoder with CAN ID 21 on CAN bus CAN_S0 tells the motor controller where the
          // arm is, and is the closed loop's feedback.
          // YAMS publishes what it reads as ShoulderMotor/externalencoder/position. Set the zero
          // offset to 0, move the arm to zero, and use that reading as the offset. If it goes
          // the opposite way to the motor's position, invert the encoder.
          .withExternalEncoder(cancoder)
          .withUseExternalFeedbackEncoder(true)
          .withExternalEncoderInverted(false)
          // What the encoder reads with the arm at zero.
          .withExternalEncoderZeroOffset(Degrees.of(0.0))
          // The encoder reads -180 to 180 degrees from its zero, so it does not wrap between the
          // hard stops.
          // The closed loop does not wrap, so it never takes the arm the other way round.
          .withWrapping(Rotations.of(-0.5), Rotations.of(0.5))
          // Telemetry name and how much to publish.
          .withTelemetry("ShoulderMotor", TelemetryVerbosity.HIGH);

  // The SmartMotorController applies the config to the Talon FX, which drives one Kraken X60.
  private final SmartMotorController motor =
      new TalonFXWrapper(rawMotor, DCMotor.getKrakenX60(1), motorConfig);

  private final ArmConfig armConfig =
      new ArmConfig()
          // The hard stops, used by the simulation.
          .withHardLimits(Degrees.of(0.0), Degrees.of(90.0))
          // The length of the arm, used by the simulation.
          .withLength(Meters.of(1.0))
          // Telemetry name and how much to publish.
          .withTelemetry("Shoulder", TelemetryVerbosity.HIGH);

  // The arm mechanism.
  private final Arm arm = new Arm(armConfig, motor);

  /** Go to an angle and hold it. This command does not end on its own. */
  public Command setAngle(Angle angle) {
    return arm.setAngle(angle);
  }

  /** Go to an angle, and end once the arm is within the tolerance of it. */
  public Command moveTo(Angle angle, Angle tolerance) {
    return arm.runTo(angle, tolerance);
  }

  /** Drive the arm with a duty cycle from -1 to 1. The closed loop is not used. */
  public Command set(double dutyCycle) {
    return arm.set(dutyCycle);
  }

  /** True while the arm is within a tolerance of an angle. */
  public Trigger near(Angle angle, Angle tolerance) {
    return arm.near(angle, tolerance);
  }

  /** Hold an angle at the lowest priority, so that any other arm command can interrupt it. */
  public Command hold(Angle angle) {
    return run(coroutine -> coroutine.await(arm.setAngle(angle)))
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Shoulder Hold");
  }

  /** Call this from Robot.robotPeriodic(), before the scheduler runs. */
  public void periodic() {
    // Publishes the arm's telemetry, and applies anything changed through live tuning.
    arm.updateTelemetry();
  }

  /** Steps the simulation. Robot runs it in its own Notifier, started in Robot.simulationInit(). */
  public void simulationPeriodic() {
    // Runs the arm's physics simulation.
    arm.simIterate();
  }
}
