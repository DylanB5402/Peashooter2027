package first.robot.simulation;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.telemetry.Telemetry;

public class HoodSim {
  // roll -25 to 5 when actuated
  private static final Pose3d STATIC_POSE =
      new Pose3d(
          new Translation3d(0.16, -0.085, 0.4),
          new Rotation3d(Math.toRadians(-25), 0, 0));

  public Pose3d getPose() {
    return STATIC_POSE;
  }

  public void periodic() {
    Telemetry.log("HoodPose", STATIC_POSE);
  }
}
