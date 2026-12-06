package first.robot.simulation;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

/** Approximate unloaded shooter model with mechanically opposed motors. */
public class ShooterSim {
  private static final double GEAR_RATIO = 1.0;
  private static final double INERTIA = 0.01; // Estimate in kg m².
  private final TalonFXSimState leader;
  private final TalonFXSimState follower;
  private final DCMotor gearbox = DCMotor.getKrakenX60(2);
  private final DCMotorSim sim =
      new DCMotorSim(
          Models.singleJointedArmFromPhysicalConstants(gearbox, INERTIA, GEAR_RATIO), gearbox);

  public ShooterSim(TalonFX motor, TalonFX opposedFollower) {
    leader = motor.getSimState();
    follower = opposedFollower.getSimState();
    leader.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    follower.setMotorType(TalonFXSimState.MotorType.KrakenX60);
  }

  public void periodic() {
    leader.setSupplyVoltage(12);
    follower.setSupplyVoltage(12);
    // Average the two motor voltages in the leader's direction; the follower is opposed.
    double voltage = (Math.clamp(leader.getMotorVoltage(), -12, 12)
        - Math.clamp(follower.getMotorVoltage(), -12, 12)) / 2.0;
    sim.setInputVoltage(voltage);
    sim.update(0.02);
    double position = sim.getAngularPosition() * GEAR_RATIO / (2 * Math.PI);
    double velocity = sim.getAngularVelocity() * GEAR_RATIO / (2 * Math.PI);
    leader.setRawRotorPosition(position);
    leader.setRotorVelocity(velocity);
    follower.setRawRotorPosition(-position);
    follower.setRotorVelocity(-velocity);
  }
}
