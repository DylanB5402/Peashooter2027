package first.robot.simulation;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.telemetry.Telemetry;

public class IntakeSim {
  // pitch 0 to 120 when actuated
  private static final Pose3d STATIC_POSE =
      new Pose3d(new Translation3d(-0.25, 0, 0.21), new Rotation3d(0, 0, 0));

  public Pose3d getPose() {
    return STATIC_POSE;
  }

  public void periodic() {
    Telemetry.log("IntakePose", STATIC_POSE);
  }
}
