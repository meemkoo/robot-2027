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
  private final TalonFX rawMotor = new TalonFX(40, new CANBus(CANPort.CAN_S0));

  private final CANcoder cancoder = new CANcoder(21, new CANBus(CANPort.CAN_S0));

  private final SmartMotorControllerConfig motorConfig =
      new SmartMotorControllerConfig(this)
          .withControlMode(ControlMode.CLOSED_LOOP)
          .withClosedLoopController(70.0, 0.0, 0.0)
          .withSimClosedLoopController(70.0, 0.0, 0.0)
          .withTrapezoidalProfile(RadiansPerSecond.of(20.0), RadiansPerSecondPerSecond.of(20.0))
          .withFeedforward(new ArmFeedforward(0.0, 0.0, 0.0, 0.0))
          .withSimFeedforward(new ArmFeedforward(0.0, 0.0, 0.0, 0.0))
          .withGearing(new MechanismGearing(1.0))
          .withMomentOfInertia(Meters.of(1.0), Kilograms.of(3.0))
          .withMotorInverted(false)
          .withZeroPower(MotorMode.BRAKE)
          .withStatorCurrentLimit(Amps.of(80.0))
          .withSupplyCurrentLimit(Amps.of(40.0))
          .withSimStartingPosition(Degrees.of(0.0))
          .withSoftLimits(Degrees.of(0.0), Degrees.of(15.0))
          //
          .withExternalEncoder(cancoder)
          .withUseExternalFeedbackEncoder(true)
          .withExternalEncoderInverted(false)
          .withExternalEncoderZeroOffset(Degrees.of(0.0))
          .withWrapping(Rotations.of(-0.5), Rotations.of(0.5))
          .withTelemetry("ShoulderMotor", TelemetryVerbosity.HIGH);

  private final SmartMotorController motor =
      new TalonFXWrapper(rawMotor, DCMotor.getKrakenX60(1), motorConfig);

  private final ArmConfig armConfig =
      new ArmConfig()
          .withHardLimits(Degrees.of(0.0), Degrees.of(90.0))
          .withLength(Meters.of(1.0))
          .withTelemetry("Shoulder", TelemetryVerbosity.HIGH);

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
    arm.updateTelemetry();
  }

  /** Steps the simulation. Robot runs it in its own Notifier, started in Robot.simulationInit(). */
  public void simulationPeriodic() {
    arm.simIterate();
  }
}
