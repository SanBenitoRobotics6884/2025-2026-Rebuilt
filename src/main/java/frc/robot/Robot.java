// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.Constants;

public class Robot extends TimedRobot {
  private Command autonomousCommand;

  private final RobotContainer robotContainer;

  /** Log and replay timestamp and joystick data. */
  private final HootAutoReplay timeAndJoystickReplay = new HootAutoReplay()
      .withTimestampReplay()
      .withJoystickReplay();

  public Robot() {
    // Record every dashboard value, enable/disable and the controller inputs to a .wpilog file on
    // the roboRIO (/home/lvuser/logs), so a test run can be looked at afterwards.
    DataLogManager.start();
    DriverStation.startDataLog(DataLogManager.getLog());
    robotContainer = new RobotContainer();
    // Check the two intake lead screws every kSyncPeriodSeconds, twice as often as the main 20 ms
    // loop, so a jam on one screw stops both quickly. It runs on the same thread as the main loop
    // and never interrupts it: if the main loop runs long, the sync check waits. kSyncOffsetSeconds
    // puts it 5 ms after the main loop's slots, so the two always run in the same order.
    addPeriodic(robotContainer::intakeSyncLoop, Constants.Intake.kSyncPeriodSeconds,
        Constants.Intake.kSyncOffsetSeconds);
  }

  @Override
  public void robotPeriodic() {
    timeAndJoystickReplay.update();
    CommandScheduler.getInstance().run();
  }

  @Override
  public void disabledInit() {
    robotContainer.stopIntakeExtension();
    robotContainer.stopMechanisms();
  }

  @Override
  public void disabledPeriodic() {}

  @Override
  public void disabledExit() {}

  @Override
  public void autonomousInit() {
    autonomousCommand = robotContainer.getAutonomousCommand();
    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    }
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void autonomousExit() {}

  @Override
  public void teleopInit() {
    if (autonomousCommand != null) {
      CommandScheduler.getInstance().cancel(autonomousCommand);
    }
    // Covers going straight from auto to teleop with no disabled period in between, which
    // practice mode can do. An intake extend or retract in progress is left to finish.
    robotContainer.stopMechanisms();
  }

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

  @Override
  public void simulationPeriodic() {
    // Only runs in simulation, never on the real robot. Updates the fake Limelight.
    robotContainer.simulationPeriodic();
  }
}
