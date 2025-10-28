// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.armModes;

public class ArmSubsystem extends SubsystemBase {

  private SparkFlex armMotor = new SparkFlex(Constants.ArmConstants.kArmMotorID, MotorType.kBrushless);
  private SparkAbsoluteEncoder armEncoder = armMotor.getAbsoluteEncoder();
  private final PIDController armPID = new PIDController(5, 0, 0);
  private double setpoint;
  private double maxVolts;
  armModes mode = armModes.VOLTAGE;
  /** Creates a new ExampleSubsystem. */
  public ArmSubsystem(double maxVolts) {
    this.maxVolts = maxVolts;
    configuration();
    
  }

  public void configuration() {
    SparkFlexConfig config = new SparkFlexConfig();
    config.idleMode(IdleMode.kBrake);
    armMotor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

  }

  @Override
  public void periodic() {
    double currentPos = armEncoder.getPosition();
    if(Math.abs(currentPos - setpoint) > Constants.ArmConstants.kErrorMargin) {
      if(currentPos - setpoint < 0) {
        armMotor.setVoltage(maxVolts);
      }
      else if(currentPos - setpoint > 0){
        armMotor.setVoltage(-maxVolts);
      }
    }
  }

  public void setSetpoint(double position) {

    setpoint = position;
  }
  
  public double updatePID(double position) {
    double voltage = armPID.calculate(position);
    return MathUtil.clamp(voltage, -maxVolts, maxVolts);
  }
  public void setVoltage(double voltage) {
    armMotor.setVoltage(voltage);
  }

  
}
