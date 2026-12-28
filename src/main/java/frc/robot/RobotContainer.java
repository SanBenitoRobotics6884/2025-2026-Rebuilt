// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;
import static frc.robot.Constants.Constants.OperatorConstants.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.Constants.Constants;
import frc.robot.Constants.TunerConstants;
import frc.robot.commands.ScoreHubCommand;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.OuttakeSubsystem;
import frc.robot.subsystems.vision.VisionSubsystem;

public class RobotContainer {
  private final double maxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  private final double slowSpeed = kSlowDriveScale;
  private final double maxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

  /* Bindings for swerve drive. */
  private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
      .withDeadband(maxSpeed * 0.1)
      .withRotationalDeadband(maxAngularRate * 0.1)
      .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

  private final Telemetry logger = new Telemetry(maxSpeed);

  private final CommandXboxController m_driverController =
      new CommandXboxController(kDriverControllerPort);
  private final CommandXboxController m_operatorController =
      new CommandXboxController(kOperatorControllerPort);

  public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

  private final SendableChooser<Command> autoChooser;
  private final IntakeSubsystem m_intake = new IntakeSubsystem();
  private final OuttakeSubsystem m_outtake = new OuttakeSubsystem();
  // Just constructing this starts vision. Subsystems are polled every robot cycle, so periodic()
  // keeps reading the Limelight without a button, a default command, or an auto step.
  private final VisionSubsystem vision = new VisionSubsystem(drivetrain);

  /** Physical constraints for pathfinding. Linear units are m/s and m/s^2. Angular units are rad/s and rad/s^2. */
  public final PathConstraints pathConstraints = new PathConstraints(
      kMaxVelocity, kMaxAcceleration, kMaxAngularVelocity, kMaxAngularAcceleration);

  public RobotContainer() {
    // While feeding, the storage roller backs up with the indexer when it clears a jam, and stops
    // if the indexer gives up, so it does not keep pushing fuel into the jam.
    m_intake.setStorageFollows(m_outtake::jamMode);

    // Auto names stay as they are so existing PathPlanner files keep resolving.
    // One-shot commands set the motors and end. Held commands are for the driver buttons.
    NamedCommands.registerCommand("runIntakeCommand", m_intake.runOnce(m_intake::intake));
    NamedCommands.registerCommand("runIntakeBackCommand", m_intake.reverseIntakeCommand());
    NamedCommands.registerCommand("stopIntakeCommand", m_intake.stopRollersCommand());
    // Extend/retract start the move and end; the intake's sync loop stops it at the
    // limit sensor. The "AndWait" versions hold the auto until the move is finished.
    NamedCommands.registerCommand("deployIntakeCommand", m_intake.extendCommand());
    NamedCommands.registerCommand("undepolyIntakeCommand", m_intake.retractCommand());
    NamedCommands.registerCommand("extendIntakeAndWait", m_intake.extendAndWaitCommand());
    NamedCommands.registerCommand("retractIntakeAndWait", m_intake.retractAndWaitCommand());
    // This name has always stopped the extension screws in the existing autos.
    NamedCommands.registerCommand("stopStorageCommand", m_intake.stopExtensionCommand());
    NamedCommands.registerCommand("runRollersCommand", m_intake.runOnce(m_intake::runStorage));
    NamedCommands.registerCommand("stopRollersCommand", m_intake.stopStorageCommand());
    NamedCommands.registerCommand("runIndexCommand", m_outtake.startIndexerCommand());
    NamedCommands.registerCommand("stopIndexCommand", m_outtake.stopIndexerCommand());
    // Stow the extension when the shooter starts, and put it back on stop if that shot began
    // deployed. The wait already in the autos is the time the screws have to get in before a ball
    // is fed.
    NamedCommands.registerCommand(
        "runOuttakecommand",
        m_intake.runOnce(m_intake::retractForShot).andThen(m_outtake.startShooterCommand()));
    NamedCommands.registerCommand(
        "stopOuttakeCommand",
        m_outtake.stopShooterCommand().andThen(m_intake.runOnce(m_intake::restoreAfterShot)));

    drivetrain.configurePathPlanner();

    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Auto Chooser", autoChooser);
    // Pit-test buttons, so the intake can be moved without a controller. They do the same as
    // D-pad down / up, and only run while the robot is enabled.
    SmartDashboard.putData("Intake/Extend", m_intake.extendCommand().withName("Extend"));
    SmartDashboard.putData("Intake/Retract", m_intake.retractCommand().withName("Retract"));
    SmartDashboard.putData("Intake/Stop", m_intake.stopExtensionCommand().withName("Stop"));
    // Direction check: both screws turn at a low fixed voltage until you cancel the command.
    SmartDashboard.putData(
        "Intake/Jog Out", m_intake.jogCommand(Constants.Intake.kJogVolts).withName("Jog Out"));
    SmartDashboard.putData(
        "Intake/Jog In", m_intake.jogCommand(-Constants.Intake.kJogVolts).withName("Jog In"));
    configureBindings();
  }

  private void configureBindings() {
    int controllerMode = 0;
    boolean isDriverControllerConnected = DriverStation.isJoystickConnected(kDriverControllerPort);
    boolean isOpControllerConnected = DriverStation.isJoystickConnected(kOperatorControllerPort);
    if (isDriverControllerConnected && isOpControllerConnected) {
      controllerMode = 1;
    } else {
      controllerMode = 0;
    }
    switch (controllerMode) {
      case 1:
        bindMechanismControls(m_operatorController);
        break;
      default:
        bindMechanismControls(m_driverController);
        break;
    }

    // Slow mode.
    m_driverController.leftBumper().whileTrue(
        drivetrain.applyRequest(() ->
            drive.withVelocityX(-m_driverController.getLeftY() * maxSpeed * slowSpeed)
                .withVelocityY(-m_driverController.getLeftX() * maxSpeed * slowSpeed)
                .withRotationalRate(-m_driverController.getRightX() * maxAngularRate * slowSpeed)
        )
    );

    // X is forward and Y is left, per WPILib convention.
    drivetrain.setDefaultCommand(
        drivetrain.applyRequest(() ->
            drive.withVelocityX(-m_driverController.getLeftY() * maxSpeed)
                .withVelocityY(-m_driverController.getLeftX() * maxSpeed)
                .withRotationalRate(-m_driverController.getRightX() * maxAngularRate)
        )
    );

    // Idle while disabled so the configured neutral mode is applied to the drive motors.
    final var idle = new SwerveRequest.Idle();
    RobotModeTriggers.disabled().whileTrue(
        drivetrain.applyRequest(() -> idle).ignoringDisable(true)
    );

    // SysId routines. Each routine should be run once in a single log.
    m_driverController.back().and(m_driverController.y())
        .whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
    m_driverController.back().and(m_driverController.x())
        .whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
    m_driverController.start().and(m_driverController.y())
        .whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
    m_driverController.start().and(m_driverController.x())
        .whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

    // Resetting the field-centric heading moves the tracked pose, so the right trigger stops
    // trusting it (POSE mode) until vision agrees with it again.
    m_driverController.y().onTrue(drivetrain.runOnce(() -> {
      drivetrain.seedFieldCentricFromHere();
      vision.forgetTrustedPose();
    }));

    drivetrain.registerTelemetry(logger::telemeterize);
  }

  private void bindMechanismControls(CommandXboxController controller) {
    // One press starts the move. The intake keeps going until its limit sensor triggers:
    // D-pad down extends to CANdi S2, D-pad up retracts to CANdi S1.
    controller.pov(kPovDown).onTrue(m_intake.extendCommand());
    controller.pov(kPovUp).onTrue(m_intake.retractCommand());
    controller.leftTrigger().whileTrue(m_intake.intakeCommand())
        .onFalse(m_intake.stopRollersCommand());
    // B feeds (storage rollers + indexer) on its own only while the right trigger is not held.
    // The shot needs the intake and outtake, so during a shot it runs the feeder itself while B is
    // held. When the trigger is released with B still held, this starts B's feed again.
    Trigger feedButton = controller.b().and(controller.rightTrigger().negate());
    feedButton.whileTrue(m_intake.runStorageCommand())
        .onFalse(m_intake.stopRollersCommand());
    controller.a().whileTrue(m_intake.reverseStorageCommand())
        .whileFalse(m_intake.stopRollersCommand());
    controller.a().whileTrue(m_intake.reverseIntakeCommand())
        .onFalse(m_intake.stopRollersCommand());

    // Turn toward our hub AprilTag, spin the shooter for the measured distance, and feed a ball
    // only once the wheels reach that RPM. The extension stows for the shot and, if it started
    // deployed, goes back out when the trigger is released. The driver's left stick still drives.
    controller.rightTrigger().whileTrue(
        new ScoreHubCommand(
            drivetrain,
            m_outtake,
            m_intake,
            vision,
            m_driverController,
            maxSpeed,
            maxAngularRate,
            slowSpeed,
            controller.b()));
    feedButton.whileTrue(m_outtake.indexCommand())
        .onFalse(m_outtake.stopIndexerCommand());
    // Reverse the storage rollers with the indexer, so a ball backed out of the indexer isn't
    // pushed against rollers that are still feeding it (or stopped).
    controller.x().whileTrue(m_outtake.reverseIndexCommand())
        .whileFalse(m_outtake.stopIndexerCommand());
    controller.x().whileTrue(m_intake.reverseStorageCommand())
        .onFalse(m_intake.runOnce(m_intake::stopStorage));
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  /** Lead-screw sync check. {@code Robot} runs this every kSyncPeriodSeconds. */
  public void intakeSyncLoop() {
    m_intake.syncLoop();
  }

  /**
   * Stop the shooter, indexer and rollers and forget any unfinished shot. The motor controllers
   * resume their last command when the robot is enabled again, so anything an auto started and
   * never stopped would otherwise start up again at the beginning of teleop.
   */
  public void stopMechanisms() {
    m_outtake.stopShooter();
    m_outtake.stopIndexer();
    m_intake.stopRollers();
    m_intake.clearShotMemory();
  }

  /**
   * Simulation only: stop everything and put the simulated intake back to retracted and homed, so a
   * test can run the next auto from a known start. Does nothing on the real robot.
   */
  public void simResetForAuto() {
    stopMechanisms();
    m_intake.simResetRetracted();
  }

  /** For tests in this package. */
  IntakeSubsystem intake() {
    return m_intake;
  }

  /** Stops any extension move so enabling again never resumes an old one. */
  public void stopIntakeExtension() {
    m_intake.stopExtension();
  }

  /**
   * Simulation only. The real Limelight is not here, so each cycle we tell the fake camera where
   * the simulated robot is. It then pretends to see whatever AprilTags would be in front of that
   * pose. WPILib calls this after the main robot loop.
   */
  public void simulationPeriodic() {
    vision.simulationPeriodic(drivetrain.getPose());
  }
}
