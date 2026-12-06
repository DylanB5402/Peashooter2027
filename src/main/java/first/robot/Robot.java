// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import first.robot.mechanisms.Drive;
import first.robot.mechanisms.Hood;
import first.robot.mechanisms.Indexer;
import first.robot.mechanisms.Intake;
import first.robot.mechanisms.Kicker;
import first.robot.mechanisms.Shooter;
import first.robot.mechanisms.IntakePivot;
import org.wpilib.command3.Scheduler;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.telemetry.Telemetry;

@Logged
public class Robot extends OpModeRobot {
  public final Drive drive;
  public final IntakePivot intakePivot;
  public final Hood hood;
  public final Indexer indexer;
  public final Intake intake;
  public final Kicker kicker;
  public final Shooter shooter;

  public Robot() {
    drive = new Drive();
    intakePivot = new IntakePivot();
    hood = new Hood();
    indexer = new Indexer();
    intake = new Intake();
    kicker = new Kicker();
    shooter = new Shooter();
  }

  @Override
  public void robotPeriodic() {
    drive.periodic();
    intakePivot.periodic();
    hood.periodic();
    indexer.periodic();
    intake.periodic();
    kicker.periodic();
    shooter.periodic();

    // AdvantageScope component order matches assets/Robot_Peashooter (hood, intake)
    Telemetry.log("ComponentPoses", new Pose3d[] {hood.getPose(), intakePivot.getPose()});

    Scheduler.getDefault().run();
    Epilogue.update(this);
  }
}
