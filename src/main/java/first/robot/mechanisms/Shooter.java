package first.robot.mechanisms;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import first.robot.Robot;
import first.robot.simulation.ShooterSim;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

/** Shooter configuration based on the 2026 robot. */
public class Shooter implements Mechanism {
  private static final int MOTOR_CAN_ID = 25;
  private final TalonFX motor;
  private final TalonFX follower;
  private final ShooterSim sim;
  private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withSlot(0);
  private final StatusSignal<Angle> positionSignal;
  private final StatusSignal<AngularVelocity> velocitySignal;
  private final StatusSignal<Voltage> voltageSignal;
  private final StatusSignal<Current> currentSignal;
  private final StatusSignal<Temperature> temperatureSignal;
  private final TelemetryTable table = Telemetry.getTable("Shooter");

  public Shooter() {
    CANBus bus = new CANBus(CANPort.CAN_S1);
    motor = new TalonFX(MOTOR_CAN_ID, bus);
    follower = new TalonFX(18, bus);
    sim = new ShooterSim(motor, follower);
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
    config.Slot0.kP = 0.2;
    config.Slot0.kV = 0.127;
    config.CurrentLimits.StatorCurrentLimit = 60;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 40;
    config.CurrentLimits.SupplyCurrentLimitEnable = false;
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.Feedback.SensorToMechanismRatio = 1.0;
    motor.getConfigurator().apply(config);
    motor.setPosition(0);
    follower.setControl(new Follower(MOTOR_CAN_ID, MotorAlignmentValue.Opposed));
    setDefaultCommand(setVoltage(0));
  }

  public void periodic() {
    if (Robot.isSimulation()) {
      sim.periodic();
    }
    BaseStatusSignal.refreshAll(positionSignal, velocitySignal, voltageSignal, currentSignal, temperatureSignal);
    table.log("Position", Rotations.of(positionSignal.getValueAsDouble()));
    table.log("Velocity", RotationsPerSecond.of(velocitySignal.getValueAsDouble()));
    table.log("Voltage", Volts.of(voltageSignal.getValueAsDouble()));
    table.log("Current", Amps.of(currentSignal.getValueAsDouble()));
    table.log("Temperature", Celsius.of(temperatureSignal.getValueAsDouble()));
    table.log("Active Commands", getRunningCommands().toString());
  }

  /** Velocity in mechanism rotations per second. */
  public Command setVelocity(double velocity) {
    return run(coro -> {
      motor.setControl(velocityRequest.withVelocity(velocity));
      coro.park();
    }).named("Set Shooter Velocity " + velocity + "rps");
  }

  public Command setVoltage(double voltage) {
    return run(coro -> motor.setVoltage(voltage)).named("Set Shooter Voltage " + voltage + "V");
  }

  public Command stop() {
    return run(coro -> motor.setVoltage(0)).named("Stop Shooter");
  }
}
