package first.robot.simulation;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.SingleJointedArmSim;

public class IntakePivotSim {

  private final TalonFXSimState motorSim;
  private final SingleJointedArmSim sim;

  // Three stage, 60:16, 70:18, 42:10 reductions (~61:1)
  private final double gearRatio = (60.0 / 16.0) * (70.0 / 18.0) * (42.0 / 10.0);
  private final double armLength = Units.inchesToMeters(12.0);
  private final double armMassKg = Units.lbsToKilograms(8.0);
  private final double moi = SingleJointedArmSim.estimateMOI(armLength, armMassKg);

  public IntakePivotSim(TalonFX motor) {
    motorSim = motor.getSimState();
    motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);

    // pitch 0 to 120 when actuated
    sim =
        new SingleJointedArmSim(
            DCMotor.getKrakenX60(1),
            gearRatio,
            moi,
            armLength,
            Units.degreesToRadians(0),
            Units.degreesToRadians(120),
            false,
            Units.degreesToRadians(0));
  }

  public void periodic() {
    sim.setInputVoltage(Math.clamp(motorSim.getMotorVoltage(), -12, 12));
    sim.update(0.02);

    double motorPosition = sim.getAngle() / (Math.PI * 2) * gearRatio;
    motorSim.setRawRotorPosition(motorPosition);

    double motorVelocity = sim.getVelocity() / (Math.PI * 2) * gearRatio;
    motorSim.setRotorVelocity(motorVelocity);
  }
}
