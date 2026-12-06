package first.robot.simulation;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;
import org.wpilib.math.system.DCMotor;

/** Unloaded, continuously rotating indexer motor model. */
public class IndexerSim {
  // Estimates; adjust to match the physical indexer.
  private static final double GEAR_RATIO = 1.0;
  private static final double MOMENT_OF_INERTIA = 0.01;
  private static final double PERIOD_SECONDS = 0.02;

  private final TalonFXSimState motorSim;
  private final DCMotor motorModel = DCMotor.getKrakenX44(1);
  private double velocityRadiansPerSecond;
  private double positionRadians;

  public IndexerSim(TalonFX motor) {
    motorSim = motor.getSimState();
    motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX44);
  }

  public void periodic() {
    motorSim.setSupplyVoltage(12.0);
    double voltage = Math.clamp(motorSim.getMotorVoltage(), -12, 12);
    // Solve the linear DC motor model over one timestep, avoiding Euler instability.
    double stallTorque = motorModel.getTorque(motorModel.getCurrent(0, voltage)) * GEAR_RATIO;
    double damping = -motorModel.getTorque(motorModel.getCurrent(GEAR_RATIO, 0)) * GEAR_RATIO;
    double equilibriumVelocity = stallTorque / damping;
    double decay = Math.exp(-damping * PERIOD_SECONDS / MOMENT_OF_INERTIA);
    double previousVelocity = velocityRadiansPerSecond;
    velocityRadiansPerSecond = equilibriumVelocity + (previousVelocity - equilibriumVelocity) * decay;
    positionRadians += equilibriumVelocity * PERIOD_SECONDS
        + (previousVelocity - equilibriumVelocity) * (1 - decay) * MOMENT_OF_INERTIA / damping;
    motorSim.setRawRotorPosition(positionRadians * GEAR_RATIO / (2 * Math.PI));
    motorSim.setRotorVelocity(velocityRadiansPerSecond * GEAR_RATIO / (2 * Math.PI));
  }
}
