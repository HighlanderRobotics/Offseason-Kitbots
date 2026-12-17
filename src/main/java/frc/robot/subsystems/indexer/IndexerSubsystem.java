// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.indexer;

import static edu.wpi.first.units.Units.Volts;

import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
// intake: run flywheel at 5v, run indexer at 5 volts
// shoot: run indexer at -5v, run flywheel at 5v
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Config;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Mechanism;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.Robot;

public class IndexerSubsystem extends SubsystemBase {
  public static final double GEAR_RATIO = 42.0 / 16.0;
  /** Creates a new IndexerSubsystem. */
  public static TalonFXConfiguration getIndexerConfig(){
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

    config.Feedback.SensorToMechanismRatio = 1.0; // TODO: add gear ratio

    config.CurrentLimits.StatorCurrentLimit = 30.0; // Idk if its good its in amps
    config.CurrentLimits.StatorCurrentLimitEnable = true;

    config.CurrentLimits.SupplyCurrentLimit = 30.0; // Idk if its good its in amps
    config.CurrentLimits.SupplyCurrentLimitEnable = true;

    config.Slot0.kA = 0.0032696;
    config.Slot0.kP = 0.0;
    config.Slot0.kI = 0.0;
    config.Slot0.kD = 0.0;
    config.Slot0.kS = 0.24203;
    config.Slot0.kV = 0.12377;
    
    return config;
  }
  IndexerIO io;
  IndexerIOInputsAutoLogged inputs = new IndexerIOInputsAutoLogged();
  private SysIdRoutine indexerSysId = new SysIdRoutine(
    new Config(
      // null = default values
      null, // ramprate
      null, // step voltage
      null, // timeout
      (state) -> Logger.recordOutput("Indexer/SysID State", state.toString())), // lambda takes in the state
    new Mechanism((volts) -> io.setVoltage(volts.in(Volts)), null, this) // takes in volts
  );

  public static final int INDEXER_MOTOR_ID = 9;
  
  public IndexerSubsystem(CANBus canbus) {
    this.io = Robot.isReal() ? new IndexerIO(INDEXER_MOTOR_ID, canbus) : new IndexerIOSim(INDEXER_MOTOR_ID, canbus);
  }

  public Command setVelocityCommand(DoubleSupplier velocity) {
    return this.run(() -> io.setVelocitySetpoint(velocity.getAsDouble()));
  }

  public Command setVoltageCommand(DoubleSupplier voltage) {
      return this.run(() -> io.setVoltage(voltage.getAsDouble()));
  }
  public Command setVoltageWithWeightCommand(DoubleSupplier voltage,DoubleSupplier time) {
    this.run(() -> io.setVoltage(voltage.getAsDouble()));

    return this.run(() -> io.setVoltage(voltage.getAsDouble()));
}
  public Command stopIndexer() {
    return this.run(() -> io.setVoltage(0));
  }

  public Command sendToHopper() {
    return setVelocityCommand(() -> 30.0);
  }

  public Command sendtoFlywheel() {
    return setVelocityCommand(() -> -30.0);
  }
  @AutoLogOutput(key = "Indexer/Is Dipping")
  public boolean isDipping() {
    if(!MathUtil.isNear(io.getSetpointRotPerSecond(), inputs.indexerAngularVelocityRotationsPerSec, 5.0)&&io.getSetpointRotPerSecond()>0){
      return true;
    }
    return false;
  }

  public Command indexerSysId() {
    return Commands.sequence(
      indexerSysId.quasistatic(Direction.kForward), // forward
      indexerSysId.quasistatic(Direction.kReverse), // backwards
      indexerSysId.dynamic(Direction.kForward), // constant forward
      indexerSysId.dynamic(Direction.kReverse) // constant backward
    );
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    io.updateInputs(inputs);
    Logger.processInputs("Indexer", inputs);
  }
  
}
