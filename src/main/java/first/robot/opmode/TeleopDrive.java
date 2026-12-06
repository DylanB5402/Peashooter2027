/*
 * Copyright 2026 FRCSoftware
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
package first.robot.opmode;

import first.robot.Robot;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

@Teleop
public class TeleopDrive extends PeriodicOpMode {
  private static final double INTAKE_DOWN_ROTATIONS = 0.0;
  private static final double INTAKE_UP_ROTATIONS = 0.25;
  private static final double HOOD_DOWN_ROTATIONS = 0.0;
  private static final double HOOD_UP_ROTATIONS = -30.0 / 360.0;
  private static final double SHOOTER_RPS = 44.0;
  private static final double KICKER_RPS = 50.0;
  private static final double INDEXER_VOLTS = 6.0;
  private static final double INTAKE_VOLTS = -6.0;

  public TeleopDrive(Robot robot) {
    CommandXboxController controller = new CommandXboxController(0);

    robot.drive.setDefaultCommand(robot.drive.getDriveCommand(controller));
    // Simulator keyboard: F/A, R/B, G/X, T/Y, C/left bumper.
    controller.a().onTrue(robot.intakePivot.setPosition(INTAKE_DOWN_ROTATIONS));
    controller.b().onTrue(robot.intakePivot.setPosition(INTAKE_UP_ROTATIONS));
    controller.x().onTrue(robot.hood.setPosition(HOOD_DOWN_ROTATIONS));
    controller.y().onTrue(robot.hood.setPosition(HOOD_UP_ROTATIONS));
    controller.leftBumper().whileTrue(
        robot.shooter.setVelocity(SHOOTER_RPS)
            .alongWith(
                robot.kicker.setVelocity(KICKER_RPS),
                robot.indexer.setVoltage(INDEXER_VOLTS),
                robot.intake.setVoltage(INTAKE_VOLTS))
            .withAutomaticName());
  }
}
