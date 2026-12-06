package first.robot.simulation;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

/** Approximate unloaded single-motor roller model. */
public class RollerSim {
  private static final double GEAR_RATIO = 1.0;
  private static final double INERTIA = 0.01; // Estimate in kg m².
  private final TalonFXSimState motor;
  private final DCMotor gearbox = DCMotor.getKrakenX60(1);
  private final DCMotorSim sim =
      new DCMotorSim(Models.singleJointedArmFromPhysicalConstants(gearbox, INERTIA, GEAR_RATIO), gearbox);

  public RollerSim(TalonFX talon) {
    motor = talon.getSimState();
    motor.setMotorType(TalonFXSimState.MotorType.KrakenX60);
  }

  public void periodic() {
    motor.setSupplyVoltage(12);
    sim.setInputVoltage(Math.clamp(motor.getMotorVoltage(), -12, 12));
    sim.update(0.02);
    motor.setRawRotorPosition(sim.getAngularPosition() * GEAR_RATIO / (2 * Math.PI));
    motor.setRotorVelocity(sim.getAngularVelocity() * GEAR_RATIO / (2 * Math.PI));
  }
}
