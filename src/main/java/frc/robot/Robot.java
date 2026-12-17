// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

import com.ctre.phoenix6.CANBus;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.flywheel.FlywheelSubsystem;
import frc.robot.subsystems.indexer.IndexerSubsystem;
import frc.robot.subsystems.intake.IntakeSubsystem;
import frc.robot.subsystems.swerve.SwerveSubsystem;
import frc.robot.utils.CommandXboxControllerSubsystem;

public class Robot extends LoggedRobot {
  public enum RobotMode {
    REAL, SIM, REPLAY;
  }
  CANBus canBus = new CANBus("*");
  private FlywheelSubsystem flywheel = new FlywheelSubsystem(canBus);
  private IndexerSubsystem indexer = new IndexerSubsystem(canBus);
  private SwerveSubsystem swerve = new SwerveSubsystem(canBus);

  public static final RobotMode ROBOT_MODE = Robot.isReal() ? RobotMode.REAL : RobotMode.SIM;

  private CANBus canbus = new CANBus("*");


  private CommandXboxControllerSubsystem controller = new CommandXboxControllerSubsystem(0);

  public Robot() {

    Logger.recordMetadata("ProjectName", "John Kitbot"); // props to simon for the beutiful name

    if (ROBOT_MODE == RobotMode.REAL) {
        Logger.addDataReceiver(new WPILOGWriter()); // Log to a USB stick ("/U/logs")
        Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
    } else if (ROBOT_MODE == RobotMode.REPLAY) {
        setUseTiming(false); // Run as fast as possible
        String logPath = LogFileUtil.findReplayLog(); // Pull the replay log from AdvantageScope (or prompt the user)
        Logger.setReplaySource(new WPILOGReader(logPath)); // Read replay log
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim"))); // Save outputs to a new log
    } else {
      Logger.addDataReceiver(new NT4Publisher());
    }

  Logger.start(); // Start logging! No more data receivers, replay sources, or metadata values may be added.
  flywheel.setDefaultCommand(flywheel.stopFlywheel());

  indexer.setDefaultCommand(indexer.stopIndexer());

  // controller.a().whileTrue(flywheel.runAtVoltage(() -> 10.0)); // todo: get controller layour from bora
  
  // triggers

  // unjam
  controller.a().whileTrue(Commands.parallel(flywheel.runAtVoltage(() -> -5.0), indexer.setVelocityCommand(() -> -30.0)));
  // intake
  controller.leftTrigger().whileTrue(Commands.parallel( // intake
    flywheel.intake(),
    indexer.sendToHopper()
  ));
  controller.rightTrigger().whileTrue(
    Commands.sequence(
      flywheel.shoot().until(flywheel::isAtSetpoint),
      Commands.parallel(
        indexer.sendtoFlywheel(),
        flywheel.runAtVelocity(() -> 120).onlyIf(() -> indexer.isDipping()).until(() -> flywheel.isDipping()).andThen(flywheel.runAtVelocity(() -> 65),
        flywheel.runAtVelocity(() -> 65).onlyIf(() -> (flywheel.velSetpoint() != 120)))
        // flywheel.runAtVelocity(() -> 120).onlyIf(()->indexer.isDipping()!=0),
        // flywheel.shoot()
      )
    )
  );
  // controller.getl

  swerve.setDefaultCommand(
        swerve
            .driveOpenLoopFieldRelative(
                () ->
                    new ChassisSpeeds(
                            modifyJoystick(controller.getLeftY())
                                * SwerveSubsystem.SWERVE_CONSTANTS.getMaxLinearSpeed(),
                            modifyJoystick(controller.getLeftX())
                                * SwerveSubsystem.SWERVE_CONSTANTS.getMaxLinearSpeed(),
                            modifyJoystick(controller.getRightX())
                                * SwerveSubsystem.SWERVE_CONSTANTS.getMaxAngularSpeed())
                        .times(-1)
                      .times(0.2))
            .withName("Teleop drive"));

  controller
        .rightStick()
        .and(controller.leftStick())
        .onTrue(Commands.runOnce(() -> swerve.headingReset(Rotation2d.kZero)));
}

/** Scales a joystick value for teleop driving */
  private static double modifyJoystick(double val) {
    return MathUtil.applyDeadband(Math.abs(Math.pow(val, 2)) * Math.signum(val), 0.02);
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  @Override
  public void disabledExit() {}

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void autonomousExit() {}

  @Override
  public void teleopPeriodic() {}

  @Override
  public void teleopExit() {}

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void testExit() {}
}
