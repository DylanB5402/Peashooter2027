package first.robot.mechanisms;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import first.robot.Robot;
import first.robot.simulation.HoodSim;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

/** Hood motor control, using the 2026 robot's TalonFX configuration. */
public class Hood implements Mechanism {
  private final TalonFX motor;
  private final HoodSim sim;
  private final PositionVoltage positionRequest = new PositionVoltage(0).withSlot(0);
  private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withSlot(0);
  private final StatusSignal<Angle> positionSignal;
  private final StatusSignal<AngularVelocity> velocitySignal;
  private final StatusSignal<Voltage> voltageSignal;
  private final StatusSignal<Current> currentSignal;
  private final StatusSignal<Temperature> temperatureSignal;
  private final TelemetryTable table = Telemetry.getTable("Hood");

  public Hood() {
    motor = new TalonFX(21, new CANBus(CANPort.CAN_S1));
    sim = new HoodSim(motor);
    positionSignal = motor.getPosition();
    velocitySignal = motor.getVelocity();
    voltageSignal = motor.getMotorVoltage();
    currentSignal = motor.getStatorCurrent();
    temperatureSignal = motor.getDeviceTemp();

    positionSignal.setUpdateFrequency(20);
    velocitySignal.setUpdateFrequency(20);
    voltageSignal.setUpdateFrequency(10);
    currentSignal.setUpdateFrequency(10);
    temperatureSignal.setUpdateFrequency(5);

    TalonFXConfiguration config = new TalonFXConfiguration();
    config.Slot0.kP = 1.5;
    config.CurrentLimits.StatorCurrentLimit = 60;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 40;
    config.CurrentLimits.SupplyCurrentLimitEnable = false;
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.Feedback.SensorToMechanismRatio = 1.0;
    motor.getConfigurator().apply(config);
    // Like the 2026 subsystem, zero at startup; this assumes a known starting position.
    motor.setPosition(0);
  }

  public void periodic() {
    if (Robot.isSimulation()) {
      sim.periodic();
    }
    BaseStatusSignal.refreshAll(
        positionSignal, velocitySignal, voltageSignal, currentSignal, temperatureSignal);
    table.log("Position", Rotations.of(getPosition()));
    table.log("Velocity", RotationsPerSecond.of(velocitySignal.getValueAsDouble()));
    table.log("Voltage", Volts.of(voltageSignal.getValueAsDouble()));
    table.log("Current", Amps.of(currentSignal.getValueAsDouble()));
    table.log("Temperature", Celsius.of(temperatureSignal.getValueAsDouble()));
    table.log("Active Commands", getRunningCommands().toString());
    table.log("Pose", getPose());
  }

  /** Component pose derived from motor position, using an estimated linkage ratio. */
  public Pose3d getPose() {
    double angle = Math.toRadians(HoodSim.START_ANGLE_DEGREES)
        + Units.rotationsToRadians(getPosition() / HoodSim.MOTOR_TO_HOOD_RATIO);
    return new Pose3d(new Translation3d(0.16, -0.085, 0.4), new Rotation3d(angle, 0, 0));
  }

  /** Returns the configured sensor position in rotations, relative to startup. */
  public double getPosition() {
    return positionSignal.getValueAsDouble();
  }

  public Command setPosition(double position) {
    return run(coro -> {
      motor.setControl(positionRequest.withPosition(position));
      coro.park();
    }).named("Set Hood Position " + position + "rot");
  }

  public Command moveAtVelocity(double velocity) {
    return run(coro -> {
      motor.setControl(velocityRequest.withVelocity(velocity));
      coro.park();
    }).named("Move Hood at " + velocity + "rps");
  }

  public Command setVoltage(double voltage) {
    return run(coro -> motor.setVoltage(voltage)).named("Set Hood Voltage " + voltage + "V");
  }

  public Command stop() {
    return run(coro -> motor.setControl(velocityRequest.withVelocity(0))).named("Stop Hood");
  }

  public Command resetEncoder() {
    return run(coro -> motor.setPosition(0)).named("Reset Hood Encoder");
  }
}
