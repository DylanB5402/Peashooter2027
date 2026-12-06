package first.robot.mechanisms;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import first.robot.Robot;
import first.robot.simulation.IntakePivotSim;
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

/** Pivot mechanism using TalonFX with Kraken X60 motor. */
public class IntakePivot implements Mechanism {

  private final int canID = 30;
  // Three stage, 60:16, 70:18, 42:10 reductions (~61:1)
  private final double gearRatio = (60.0 / 16.0) * (70.0 / 18.0) * (42.0 / 10.0);
  private final double kP = 30;
  private final double kI = 0;
  private final double kD = 0;
  private final double kS = 0;
  private final double kV = 0;
  private final double kA = 0;
  private final boolean brakeMode = false;
  private final boolean enableStatorLimit = true;
  private final double statorCurrentLimit = 60;
  private final boolean enableSupplyLimit = false;
  private final double supplyCurrentLimit = 40;

  // pitch 0 to 120 when actuated
  private final Pose3d basePose =
      new Pose3d(new Translation3d(-0.25, 0, 0.21), new Rotation3d());

  private final TalonFX motor;
  private final IntakePivotSim sim;
  private final PositionVoltage positionRequest;
  private final VelocityVoltage velocityRequest;
  private final StatusSignal<Angle> positionSignal;
  private final StatusSignal<AngularVelocity> velocitySignal;
  private final StatusSignal<Voltage> voltageSignal;
  private final StatusSignal<Current> statorCurrentSignal;
  private final StatusSignal<Temperature> temperatureSignal;

  private final TelemetryTable table = Telemetry.getTable("IntakePivot");

  public IntakePivot() {
    motor = new TalonFX(canID, new CANBus(CANPort.CAN_S1));
    sim = new IntakePivotSim(motor);

    positionRequest = new PositionVoltage(0).withSlot(0);
    velocityRequest = new VelocityVoltage(0).withSlot(0);

    positionSignal = motor.getPosition();
    velocitySignal = motor.getVelocity();
    voltageSignal = motor.getMotorVoltage();
    statorCurrentSignal = motor.getStatorCurrent();
    temperatureSignal = motor.getDeviceTemp();

    positionSignal.setUpdateFrequency(20);
    velocitySignal.setUpdateFrequency(20);
    voltageSignal.setUpdateFrequency(10);
    statorCurrentSignal.setUpdateFrequency(10);
    temperatureSignal.setUpdateFrequency(5);

    TalonFXConfiguration config = new TalonFXConfiguration();
    config.Slot0.kP = kP;
    config.Slot0.kI = kI;
    config.Slot0.kD = kD;
    config.Slot0.kS = kS;
    config.Slot0.kV = kV;
    config.Slot0.kA = kA;

    CurrentLimitsConfigs currentLimits = config.CurrentLimits;
    currentLimits.StatorCurrentLimit = statorCurrentLimit;
    currentLimits.StatorCurrentLimitEnable = enableStatorLimit;
    currentLimits.SupplyCurrentLimit = supplyCurrentLimit;
    currentLimits.SupplyCurrentLimitEnable = enableSupplyLimit;

    config.MotorOutput.NeutralMode = brakeMode ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    config.Feedback.SensorToMechanismRatio = gearRatio;

    motor.getConfigurator().apply(config);
    motor.setPosition(0);
  }

  public void periodic() {
    if (Robot.isSimulation()) {
      sim.periodic();
    }

    BaseStatusSignal.refreshAll(
        positionSignal, velocitySignal, voltageSignal, statorCurrentSignal, temperatureSignal);

    table.log("Position", Rotations.of(getPosition()));
    table.log("Angle (degrees)", Units.rotationsToDegrees(getPosition()));
    table.log("Velocity", RotationsPerSecond.of(getVelocity()));
    table.log("Voltage", Volts.of(getVoltage()));
    table.log("Current", Amps.of(getCurrent()));
    table.log("Temperature", Celsius.of(getTemperature()));
    table.log("Pose", getPose());
    table.log("Active Commands", getRunningCommands().toString());
  }

  /**
   * Component pose for AdvantageScope, derived from measured pivot position. Works on real robot
   * and in simulation.
   */
  public Pose3d getPose() {
    double pitch = Units.rotationsToRadians(getPosition());
    return new Pose3d(basePose.getTranslation(), new Rotation3d(0, pitch, 0));
  }

  /** @return Position in rotations */
  public double getPosition() {
    return positionSignal.getValueAsDouble();
  }

  // public double getAngleDegrees() {
  //   return positionSignal.getValue()
  // }

  /** @return Velocity in rotations per second */
  public double getVelocity() {
    return velocitySignal.getValueAsDouble();
  }

  /** @return Applied voltage */
  public double getVoltage() {
    return voltageSignal.getValueAsDouble();
  }

  /** @return Stator current in amps */
  public double getCurrent() {
    return statorCurrentSignal.getValueAsDouble();
  }

  /** @return Motor temperature in Celsius */
  public double getTemperature() {
    return temperatureSignal.getValueAsDouble();
  }

  public void setVelocity(double velocity) {
    motor.setControl(velocityRequest.withVelocity(velocity));
  }

  public Command setPosition(double position) {
    return run(
            coro -> {
              motor.setControl(positionRequest.withPosition(position));
              coro.park();
            })
        .named("Set IntakePivot Position " + position + "rot");
  }

  public Command setVoltage(double voltage) {
    return run(coro -> motor.setVoltage(voltage)).named("Set IntakePivot Voltage " + voltage + "V");
  }

  public Command stop() {
    return run(coro -> setVelocity(0)).named("Stop IntakePivot");
  }

  public Command resetEncoder() {
    return run(coro -> motor.setPosition(0)).named("Reset IntakePivot Encoder");
  }

  public Command moveAtVelocity(double velocity) {
    return run(
            coro -> {
              setVelocity(velocity);
              coro.park();
            })
        .named("Move IntakePivot at " + velocity + "rps");
  }

  public boolean atPosition(double position) {
    return Math.abs(getPosition() - position) < 0.5;
  }
}
