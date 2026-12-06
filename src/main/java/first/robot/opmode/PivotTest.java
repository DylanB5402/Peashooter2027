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
public class PivotTest extends PeriodicOpMode {
  public PivotTest(Robot robot) {
    CommandXboxController controller = new CommandXboxController(0);

    robot.drive.setDefaultCommand(robot.drive.getDriveCommand(controller));
    controller.a().onTrue(robot.intakePivot.setPosition(0.0));
    controller.b().onTrue(robot.intakePivot.setPosition(0.25));
  }
}
