/*
 * Copyright 2026 FRCSoftware
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
package first.robot.opmode;

import first.robot.Robot;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Utility;

@Utility
public class ShooterTest extends PeriodicOpMode {
  private static final double SHOOTER_RPS = 44.0;
  private static final double KICKER_RPS = 50.0;
  private static final double INDEXER_VOLTS = 6.0;
  private static final double INTAKE_VOLTS = -6.0;

  public ShooterTest(Robot robot) {
    CommandXboxController controller = new CommandXboxController(0);

    robot.drive.setDefaultCommand(robot.drive.getDriveCommand(controller));
    // Keyboard R maps to Xbox B in simgui-ds.json.
    controller.b().whileTrue(
        robot.shooter.setVelocity(SHOOTER_RPS)
            .alongWith(
                robot.kicker.setVelocity(KICKER_RPS),
                robot.indexer.setVoltage(INDEXER_VOLTS),
                robot.intake.setVoltage(INTAKE_VOLTS))
            .withAutomaticName());
  }
}
