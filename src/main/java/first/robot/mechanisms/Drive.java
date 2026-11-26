/*
 * Copyright 2026 FRCSoftware
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
package first.robot.mechanisms;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.ParentConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.*;
import org.wpilib.command3.*;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

public class Drive implements Mechanism {

  private final SwerveDrivetrain<TalonFX, TalonFX, CANcoder> swerve;

  private final SwerveDrivetrainConstants constants;
  private final SwerveModuleConstantsFactory<
          ParentConfiguration, ParentConfiguration, ParentConfiguration>
      moduleConstantsFactory;

  private final double DRIVE_WIDTH = Units.inchesToMeters(22.729228);
  private final double DRIVE_LENGTH = Units.inchesToMeters(22.729228);

  private static final double MAX_VELOCITY = Units.feetToMeters(14.9);

  private Pose2d currentPose = new Pose2d();

  private TelemetryTable table = Telemetry.getTable("Drive");

  public Drive() {
    constants =
        new SwerveDrivetrainConstants().withNetwork(new CANBus(CANPort.CAN_S0)).withPigeon2Id(4);

    moduleConstantsFactory =
        new SwerveModuleConstantsFactory<>()
            .withDriveMotorGearRatio((54.0 / 12.0) * (25.0 / 35.0) * (30.0 / 15.0))
            .withSteerMotorGearRatio(287.0 / 11.0)
            .withCouplingGearRatio(3.857142857142857)
            .withWheelRadius(Units.inchesToMeters(2))
            //                .withSteerMotorGains(new Slot0Configs()
            //                        .withKP(0.05).withKD(0)
            //                        .withKS(0.2).withKV(0.72972)
            //
            // .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign))
            .withSteerMotorGains(
                new Slot0Configs()
                    .withKP(100)
                    .withKI(0)
                    .withKD(0.5)
                    .withKS(0.1)
                    .withKV(2.49)
                    .withKA(0)
                    .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign))
            //                .withDriveMotorGains(new Slot0Configs()
            //                        .withKP(8).withKD(0)
            //                        .withKS(0.2))
            .withDriveMotorGains(
                new Slot0Configs().withKP(0.3).withKI(0).withKD(0).withKS(0.2).withKV(0.125))
            //                .withDriveMotorGains(new Slot0Configs()
            //                        .withKP(0.3).withKI(0).withKD(0)
            //                        .withKS(0.1498).withKV(3.16356))
            .withSteerMotorClosedLoopOutput(SwerveModuleConstants.ClosedLoopOutputType.Voltage)
            .withDriveMotorClosedLoopOutput(SwerveModuleConstants.ClosedLoopOutputType.Voltage)
            .withSlipCurrent(Amps.of(45))
            .withSpeedAt12Volts(MAX_VELOCITY)
            .withDriveMotorType(SwerveModuleConstants.DriveMotorArrangement.TalonFX_Integrated)
            .withSteerMotorType(SwerveModuleConstants.SteerMotorArrangement.TalonFX_Integrated)
            .withFeedbackSource(SwerveModuleConstants.SteerFeedbackType.RemoteCANcoder)
            .withDriveMotorInitialConfigs(new TalonFXConfiguration())
            .withSteerMotorInitialConfigs(new TalonFXConfiguration())
            .withEncoderInitialConfigs(new CANcoderConfiguration())
            .withSteerInertia(KilogramSquareMeters.of(0.01))
            .withDriveInertia(KilogramSquareMeters.of(0.03))
            .withSteerFrictionVoltage(Volts.of(0.1))
            .withDriveFrictionVoltage(Volts.of(0.2));

    var moduleConstants =
        new SwerveModuleConstants[] {
          moduleConstantsFactory.createModuleConstants(
              10, 11, 10, 0, DRIVE_LENGTH / 2, DRIVE_WIDTH / 2, false, false, false),
          moduleConstantsFactory.createModuleConstants(
              12, 13, 12, 0, DRIVE_LENGTH / 2, -DRIVE_WIDTH / 2, false, false, false),
          moduleConstantsFactory.createModuleConstants(
              14, 15, 14, 0, -DRIVE_LENGTH / 2, DRIVE_WIDTH / 2, false, false, false),
          moduleConstantsFactory.createModuleConstants(
              16, 17, 16, 0, -DRIVE_LENGTH / 2, -DRIVE_WIDTH / 2, false, false, false)
        };

    swerve =
        new SwerveDrivetrain<>(
            TalonFX::new, TalonFX::new, CANcoder::new, constants, moduleConstants);
  }

  public void periodic() {
    // Update sim 5x per loop for greater PID realism
    swerve.updateSimState(1.0 / 50.0 / 5.0, 12);
    swerve.updateSimState(1.0 / 50.0 / 5.0, 12);
    swerve.updateSimState(1.0 / 50.0 / 5.0, 12);
    swerve.updateSimState(1.0 / 50.0 / 5.0, 12);
    swerve.updateSimState(1.0 / 50.0 / 5.0, 12);

    currentPose = swerve.getState().Pose;

    table.log("Pose", currentPose);
    table.log("ModulesReal", swerve.getState().ModuleVelocities);
    table.log("ModulesTargets", swerve.getState().ModuleTargets);
    table.log("Velocity", swerve.getState().Velocity);
    table.log("Active Commands", getRunningCommands().toString());
  }

  public void setPose(Pose2d pose) {
    swerve.resetPose(pose);
  }

  /**
   * @return the current pose of the drivetrain
   */
  public Pose2d getPose() {
    //        return swerve.getState().Pose;
    return currentPose;
  }

  /**
   * @return the current heading of the drivetrain
   */
  public Rotation2d getHeading() {
    return getPose().getRotation();
  }

  /**
   * @return Field-relative robot velocity
   */
  public ChassisVelocities getVelocity() {
    return swerve.getState().Velocity.toFieldRelative(getHeading());
  }

  /**
   * Creates a teleop drive command
   *
   * @param controller the controller to use for inputs, the left stick controls translation, while
   *     the right stick controls rotation
   * @return a command
   */
  public Command getDriveCommand(CommandXboxController controller) {
    return runRepeatedly(
            () -> {
              double x = -MathUtil.applyDeadband(controller.getLeftY(), 0.1) * MAX_VELOCITY;
              double y = -MathUtil.applyDeadband(controller.getLeftX(), 0.1) * MAX_VELOCITY;
              double rotation = -MathUtil.applyDeadband(controller.getRightX(), 0.10) * 10;

              var request = new SwerveRequest.FieldCentric();
              request.withForwardPerspective(
                  SwerveRequest.ForwardPerspectiveValue.OperatorPerspective);

              // TODO: Remove when fixed
              if (MatchState.getAlliance().isPresent()
                  && MatchState.getAlliance().get() == Alliance.RED) {
                request.withVelocityX(x);
                request.withVelocityY(y);
              } else {
                request.withVelocityX(-x);
                request.withVelocityY(-y);
              }

              request.withRotationalRate(rotation);
              request.withDeadband(0.1 * 4.54);

              swerve.setControl(request);

              table.log(
                  "DesiredVelocity",
                  new ChassisVelocities(x, y, rotation).toRobotRelative(getHeading()));
            })
        .named("Teleop Drive");
  }

  public Command stop() {
    return run((coro) -> swerve.setControl(new SwerveRequest.ApplyRobotVelocity()))
        .named("Stop Drive");
  }
}
