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
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.command3.Scheduler;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.telemetry.Telemetry;

@Logged
public class Robot extends OpModeRobot {
  private static final double INTAKE_DOWN_ROTATIONS = 0.0;
  private static final double INTAKE_UP_ROTATIONS = 0.25;
  private static final double HOOD_DOWN_ROTATIONS = 0.0;
  private static final double HOOD_UP_ROTATIONS = -30.0 / 360.0;
  private static final double SHOOTER_RPS = 44.0;
  private static final double KICKER_RPS = 50.0;
  private static final double INDEXER_VOLTS = 6.0;
  private static final double INTAKE_VOLTS = -6.0;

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

    CommandXboxController controller = new CommandXboxController(0);
    drive.setDefaultCommand(drive.getDriveCommand(controller));
    // Simulator keyboard: F/A, R/B, G/X, T/Y, C/left bumper.
    controller.a().onTrue(intakePivot.setPosition(INTAKE_DOWN_ROTATIONS));
    controller.b().onTrue(intakePivot.setPosition(INTAKE_UP_ROTATIONS));
    controller.x().onTrue(hood.setPosition(HOOD_DOWN_ROTATIONS));
    controller.y().onTrue(hood.setPosition(HOOD_UP_ROTATIONS));
    controller.leftBumper().whileTrue(
        shooter.setVelocity(SHOOTER_RPS)
            .alongWith(
                kicker.setVelocity(KICKER_RPS),
                indexer.setVoltage(INDEXER_VOLTS),
                intake.setVoltage(INTAKE_VOLTS))
            .withAutomaticName());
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
