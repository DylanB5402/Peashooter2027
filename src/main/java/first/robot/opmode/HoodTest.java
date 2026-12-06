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
public class HoodTest extends PeriodicOpMode {
  // Estimated motor rotations relative to the down startup position, for the current sim model.
  private static final double DOWN_POSITION = 0.0;
  private static final double UP_POSITION = -30.0 / 360.0;

  public HoodTest(Robot robot) {
    CommandXboxController controller = new CommandXboxController(0);

    robot.drive.setDefaultCommand(robot.drive.getDriveCommand(controller));
    controller.a().onTrue(robot.hood.setPosition(DOWN_POSITION));
    controller.b().onTrue(robot.hood.setPosition(UP_POSITION));
  }
}
