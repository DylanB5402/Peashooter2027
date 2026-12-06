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

  private final double initialAngle = Units.degreesToRadians(90);
  // Encoder zero is horizontal, while the sim arm angle is measured from horizontal.
  private final double encoderZeroAngle = Units.degreesToRadians(0);

  public IntakePivotSim(TalonFX motor) {
    motorSim = motor.getSimState();
    motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);

    // Model the full travel around the horizontal zero: 0° is horizontal, 90° is raised.
    sim =
        new SingleJointedArmSim(
            DCMotor.getKrakenX60(1),
            gearRatio,
            moi,
            armLength,
            Units.degreesToRadians(-30),
            Units.degreesToRadians(120),
            false,
            initialAngle);
  }

  public void periodic() {
    sim.setInputVoltage(Math.clamp(motorSim.getMotorVoltage(), -12, 12));
    sim.update(0.02);

    double motorPosition = (sim.getAngle() - encoderZeroAngle) / (Math.PI * 2) * gearRatio;
    motorSim.setRawRotorPosition(motorPosition);

    double motorVelocity = sim.getVelocity() / (Math.PI * 2) * gearRatio;
    motorSim.setRotorVelocity(motorVelocity);
  }
}
