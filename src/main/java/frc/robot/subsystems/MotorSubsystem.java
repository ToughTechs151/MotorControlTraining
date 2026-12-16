// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.util.datalog.DataLog;
import edu.wpi.first.util.datalog.DoubleLogEntry;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.MotorConstants;

/** Motor with PID plus feedforward speed control. */
public class MotorSubsystem extends SubsystemBase implements AutoCloseable {

  /** Hardware components for the motor subsystem. */
  public static class Hardware {
    SparkMax motor;
    RelativeEncoder encoder;

    public Hardware(SparkMax motor, RelativeEncoder encoder) {
      this.motor = motor;
      this.encoder = encoder;
    }
  }

  private final SparkMax motor;
  private final RelativeEncoder encoder;
  private final SparkMaxConfig motorConfig = new SparkMaxConfig();

  private double motorVoltageCommand = 0.0;

  private DoubleLogEntry positionLog;

  /** Create a new motorSubsystem for open loop voltage control. */
  public MotorSubsystem(Hardware motorHardware) {
    this.motor = motorHardware.motor;
    this.encoder = motorHardware.encoder;

    initializeMotor();

    ShuffleboardTab sbMotorTab = Shuffleboard.getTab("Motor");
    sbMotorTab.addNumber("Motor Voltage", this::getVoltageCommand);

    // Set up custom log entries
    DataLog log = DataLogManager.getLog();
    positionLog = new DoubleLogEntry(log, "/motor/position");
  }

  private void initializeMotor() {
    motorConfig.smartCurrentLimit(MotorConstants.CURRENT_LIMIT);

    // Setup the encoder scale factors and reset encoder to 0. Since this is a relation encoder,
    // motor position will only be correct if the motor is in the starting rest position when
    // the subsystem is constructed.
    motorConfig.encoder.positionConversionFactor(
        MotorConstants.MOTOR_ROTATIONS_PER_ENCODER_ROTATION);
    motorConfig.encoder.velocityConversionFactor(
        MotorConstants.MOTOR_ROTATIONS_PER_ENCODER_ROTATION);

    motor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    encoder.setPosition(0);

    motor.clearFaults();
    // Configure the motor to use EMF braking when idle.
    setBrakeMode(true);

    motor.setVoltage(0.0);
  }

  /**
   * Create hardware devices for the motor subsystem.
   *
   * @return Hardware object containing all necessary devices for this subsystem
   */
  public static Hardware initializeHardware() {
    SparkMax motorMotor = new SparkMax(MotorConstants.MOTOR_PORT, MotorType.kBrushless);
    RelativeEncoder motorEncoder = motorMotor.getEncoder();

    return new Hardware(motorMotor, motorEncoder);
  }

  @Override
  public void periodic() {
    // Put periodic functions like dashboards and data logging here.
    SmartDashboard.putNumber("Motor Voltage", getVoltageCommand());
    SmartDashboard.putNumber("Motor Velocity", getSpeed());
    SmartDashboard.putNumber("Motor Current", getCurrent());

    positionLog.append(encoder.getPosition());
  }

  /** Set the output voltage to the motor. */
  public void setVoltage(double voltage) {
    motor.setVoltage(voltage);
    motorVoltageCommand = voltage; // Save the output for simulation
    // DataLogManager.log("Voltage set: " + voltage);
  }

  /** Returns the motor for simulation. */
  public SparkMax getMotor() {
    return motor;
  }

  /**
   * Factory method to create a command to set motor voltage while runnning and set to 0 when done.
   */
  public Command runWithVoltage(double voltage) {
    return startEnd(() -> setVoltage(voltage), () -> setVoltage(0.0));
  }

  /**
   * Set the motor idle mode to brake or coast.
   *
   * @param enableBrake Enable motor braking when idle
   */
  public void setBrakeMode(boolean enableBrake) {
    SparkMaxConfig brakeConfig = new SparkMaxConfig();
    if (enableBrake) {
      DataLogManager.log("Climber motors set to brake mode");
      brakeConfig.idleMode(IdleMode.kBrake);
    } else {
      DataLogManager.log("Climber motors set to coast mode");
      brakeConfig.idleMode(IdleMode.kCoast);
    }
    motor.configure(
        brakeConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  /** Returns the motor speed for PID control and logging (Units are RPM). */
  public double getSpeed() {
    return encoder.getVelocity();
  }

  /** Returns the motor motor commanded voltage. */
  public double getVoltageCommand() {
    return motorVoltageCommand;
  }

  /** Returns the motor current. */
  public double getCurrent() {
    return motor.getOutputCurrent();
  }

  @Override
  public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);
    builder.addDoubleProperty("Velocity", this::getSpeed, null);
  }

  /** Close any objects that support it. */
  @Override
  public void close() {
    motor.close();
  }
}
