// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import first.robot.mechanisms.Drive;
import first.robot.simulation.HoodSim;
import first.robot.simulation.IntakeSim;
import org.wpilib.command3.Scheduler;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.telemetry.Telemetry;

@Logged
public class Robot extends OpModeRobot {
  public final Drive drive;
  public final HoodSim hoodSim;
  public final IntakeSim intakeSim;

  public Robot() {
    drive = new Drive();
    hoodSim = new HoodSim();
    intakeSim = new IntakeSim();
  }

  @Override
  public void robotPeriodic() {
    drive.periodic();
    hoodSim.periodic();
    intakeSim.periodic();

    // AdvantageScope component order matches assets/Robot_Peashooter (hood, intake)
    Telemetry.log("ComponentPoses", new Pose3d[] {hoodSim.getPose(), intakeSim.getPose()});

    Scheduler.getDefault().run();
    Epilogue.update(this);
  }
}
