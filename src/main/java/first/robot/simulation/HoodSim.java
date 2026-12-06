package first.robot.simulation;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.SingleJointedArmSim;

/** Physics model for the hood. Angles are component roll angles in degrees. */
public class HoodSim {
  // Estimates: adjust after measuring the mechanism and its down position.
  public static final double START_ANGLE_DEGREES = 5.0;
  private static final double MIN_ANGLE_DEGREES = -25.0;
  private static final double MAX_ANGLE_DEGREES = 5.0;
  // Motor rotations per hood rotation; the actual linkage ratio must be measured.
  public static final double MOTOR_TO_HOOD_RATIO = 1.0;
  private static final double MOMENT_OF_INERTIA = 0.01;
  private static final double ARM_LENGTH_METERS = 0.1;

  private final TalonFXSimState motorSim;
  private final SingleJointedArmSim sim;

  public HoodSim(TalonFX motor) {
    motorSim = motor.getSimState();
    motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    sim = new SingleJointedArmSim(
        DCMotor.getKrakenX60(1), MOTOR_TO_HOOD_RATIO, MOMENT_OF_INERTIA, ARM_LENGTH_METERS,
        Units.degreesToRadians(MIN_ANGLE_DEGREES), Units.degreesToRadians(MAX_ANGLE_DEGREES),
        false, Units.degreesToRadians(START_ANGLE_DEGREES));
  }

  public void periodic() {
    motorSim.setSupplyVoltage(12.0);
    sim.setInputVoltage(Math.clamp(motorSim.getMotorVoltage(), -12, 12));
    sim.update(0.02);
    // The 2026 mechanism zeroes its motor encoder at startup.
    motorSim.setRawRotorPosition(
        (sim.getAngle() - Units.degreesToRadians(START_ANGLE_DEGREES)) / (2 * Math.PI)
            * MOTOR_TO_HOOD_RATIO);
    motorSim.setRotorVelocity(sim.getVelocity() / (2 * Math.PI) * MOTOR_TO_HOOD_RATIO);
  }

}
