// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.DeferredCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.MotorConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.subsystems.MotorSubsystem;
import frc.robot.util.TunableNumber;
import java.util.Set;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...

  // First we do things that are in all Robots.
  private PowerDistribution pdp = new PowerDistribution();

  // The driver's controller
  private CommandXboxController operatorController =
      new CommandXboxController(OIConstants.OPERATOR_CONTROLLER_PORT);

  // Create the motor subsystem.
  private final MotorSubsystem motor = new MotorSubsystem(MotorSubsystem.initializeHardware());

  // A tunable number for adjusting the motor voltage command for the triggers.
  private TunableNumber adjustableVoltage =
      new TunableNumber("Motor Trigger Voltage", MotorConstants.ADJUSTABLE_VOLTAGE_COMMAND);

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {

    // Configure the button bindings and Shuffleboard
    configureButtonBindings();

    SmartDashboard.putData(motor);
  }

  /** Use this method to define your button->command mappings. */
  private void configureButtonBindings() {

    // Run the motor at the defined voltage (+/-) while the right / left trigger is held.
    operatorController
        .rightTrigger()
        .whileTrue(
            new DeferredCommand(
                    () ->
                        Commands.startEnd(
                            () -> motor.setVoltage(adjustableVoltage.get()),
                            () -> motor.setVoltage(0.0)),
                    Set.of(motor))
                .withName("Motor: Run Forward"));

    operatorController
        .leftTrigger()
        .whileTrue(
            new DeferredCommand(
                    () ->
                        Commands.startEnd(
                            () -> motor.setVoltage(-adjustableVoltage.get()),
                            () -> motor.setVoltage(0.0)),
                    Set.of(motor))
                .withName("Motor: Run Reverse"));

    // Run the motor at the defined voltage (+/-) while the right / left bumper is held.
    operatorController
        .rightBumper()
        .whileTrue(
            motor
                .runWithVoltage(Constants.MotorConstants.VOLTAGE_COMMAND)
                .withName("Motor: Run Forward Factory"));

    operatorController
        .leftBumper()
        .whileTrue(
            motor
                .runWithVoltage(-Constants.MotorConstants.VOLTAGE_COMMAND)
                .withName("Motor: Run Reverse Factory"));

    // Run the motor at the defined voltage (+) while the A button is held up to 5 seconds
    operatorController
        .a()
        .onTrue(
            motor
                .runWithVoltage(Constants.MotorConstants.VOLTAGE_COMMAND)
                .withTimeout(5.0)
                .withName("Motor: Run 5 Seconds"));

    // Run the motor at a sequence of increasing voltages while the B button is held
    operatorController
        .b()
        .onTrue(
            Commands.sequence(
                    Commands.print(
                        "*** Set motor to " + 0.25 * Constants.MotorConstants.VOLTAGE_COMMAND),
                    motor
                        .runWithVoltage(0.25 * Constants.MotorConstants.VOLTAGE_COMMAND)
                        .withTimeout(2.0),
                    Commands.print(
                        "*** Set motor to " + 0.5 * Constants.MotorConstants.VOLTAGE_COMMAND),
                    motor
                        .runWithVoltage(0.5 * Constants.MotorConstants.VOLTAGE_COMMAND)
                        .withTimeout(2.0),
                    Commands.print("*** Set motor to " + Constants.MotorConstants.VOLTAGE_COMMAND),
                    motor.runWithVoltage(Constants.MotorConstants.VOLTAGE_COMMAND).withTimeout(2.0))
                .withName("Step Up"));

    // Run the motor using a custom command while the X button is held
    operatorController.x().whileTrue(new RunFixed(1.0, motor));

    // Run the motor with left joystick Y axis control as the default command
    motor.setDefaultCommand(
        new RunJoystick(
            () ->
                -Constants.MotorConstants.VOLTAGE_COMMAND
                    * MathUtil.applyDeadband(operatorController.getLeftY(), 0.1),
            motor));
  }

  /**
   * Disables all subsystems. This should be called on robot disable to prevent integrator windup in
   * subsystems with PID controllers. It also allows subsystems to setup disabled state so
   * simulation matches RoboRio behavior. Commands are canceled at the Robot level.
   */
  public void disableSubsystems() {}

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // An ExampleCommand will run in autonomous
    return null;
  }

  /**
   * Use this to get the PDP for data logging.
   *
   * @return The PowerDistribution module.
   */
  public PowerDistribution getPdp() {
    return this.pdp;
  }

  /**
   * Use this to get the Motor Subsystem.
   *
   * @return a reference to the Motor Subsystem
   */
  public MotorSubsystem getMotorSubsystem() {
    return motor;
  }
}
