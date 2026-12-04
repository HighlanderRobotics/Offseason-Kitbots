package frc.robot.subsystems.flywheel;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class FlywheelIOSim extends FlywheelIO {

  // sim timing instance variables
  private double lastSimTime = 0.0;
  private Notifier notifier;

  TalonFXSimState leaderTalonSimState;
  
  // need to create some kind of flywheelSim, but what would a linear system have to do with anything?
  private LinearSystem<N2,N1,N2> flywheelMotorLinearSystem = LinearSystemId.createDCMotorSystem(DCMotor.getKrakenX60Foc(2), 1, 10);
  private DCMotorSim wheelSim = new DCMotorSim(flywheelMotorLinearSystem, DCMotor.getKrakenX60Foc(2)); 

  public FlywheelIOSim(CANBus canBus) {
    super(canBus);
    
    leaderTalonSimState = leader.getSimState();

    notifier = new Notifier(() -> {
      
      //calculate delta
      double currentTime = Timer.getTimestamp();
      double deltaTime = currentTime - lastSimTime;
      lastSimTime = currentTime;

      leaderTalonSimState.setSupplyVoltage(RobotController.getBatteryVoltage());
      wheelSim.setInputVoltage(leaderTalonSimState.getMotorVoltage());
      wheelSim.update(deltaTime);

      // wait i set the velocity to the acceleration oops
      wheelSim.setAngularVelocity(wheelSim.getAngularVelocityRPM());
    });
    notifier.startPeriodic(0.002);
  } 
}