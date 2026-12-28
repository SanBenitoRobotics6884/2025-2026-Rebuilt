// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static frc.robot.Constants.Constants.Outtake.*;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.StrictFollower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.IndexerJamDetector.Output;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class OuttakeSubsystem extends SubsystemBase {
  private final TalonFX m_shooterLeader = new TalonFX(kShooterLeaderId);
  private final TalonFX m_shooterFollower = new TalonFX(kShooterFollowerId);
  private final TalonFX m_indexer = new TalonFX(kIndexerId);

  private final VelocityVoltage m_velocityRequest = new VelocityVoltage(1);
  // The feeder has its own request. Sharing one object with the shooter would let the feeder
  // speed overwrite the shooter speed if both are set in the same cycle.
  private final VelocityVoltage m_indexerRequest = new VelocityVoltage(1);

  /** Indexer speed (rotations per second) and stator current (amps), read every loop for jam detection. */
  private final StatusSignal<AngularVelocity> m_indexerVelocity = m_indexer.getVelocity();
  private final StatusSignal<Current> m_indexerCurrent = m_indexer.getStatorCurrent();

  /** Decides when the indexer is jammed and runs it backward to clear it. */
  private final IndexerJamDetector m_jam =
      new IndexerJamDetector(
          new IndexerJamDetector.Config(
              kIndexerJamSpeedFraction,
              kIndexerJamSeconds,
              kIndexerJamGraceSeconds,
              kIndexerUnjamSeconds,
              kIndexerMaxJams,
              kIndexerJamWindowSeconds,
              kIndexerJamResetSeconds));

  /**
   * True while something wants the indexer feeding forward: set by index(), cleared by
   * stopIndexer(), reverseIndex() and shootSlow(). While true, periodic() runs the jam detector and
   * sets the indexer itself; while false it leaves the indexer to whoever set it last.
   */
  private boolean m_feedRequested;

  /** Simulated wheels. Null on the real robot. */
  private final OuttakeSim m_sim =
      RobotBase.isSimulation() ? new OuttakeSim(m_shooterLeader, m_shooterFollower, m_indexer) : null;

  /** Creates a new OuttakeSubsystem. */
  public OuttakeSubsystem() {
    var shooterGains = new Slot0Configs();
    shooterGains.kP = kP;
    shooterGains.kV = kV;

    m_shooterLeader.getConfigurator().apply(shooterGains);
    m_shooterFollower.getConfigurator().apply(shooterGains);
    m_indexer.getConfigurator().apply(shooterGains);

    // Make every speed here the motor's own shaft speed, whatever was saved on the motor before.
    // Motor 34 had a Sensor To Mechanism Ratio of 60 saved (2026-12-18): it reported 1/60 of its
    // real speed, so the shooter could never reach its target and ran at full voltage on every
    // shot. Applying FeedbackConfigs resets only the feedback settings (ratio, sensor source); the
    // motors' saved direction and current limits are left alone. The shooter wheels are 1:1 with
    // the motor. The indexer is geared (kIndexerGearRatio, 5:1 motor to output shaft) but stays in
    // motor units, so kP, kV and kIndexerVelocityRps mean motor rotations per second (output
    // speed = motor speed / kIndexerGearRatio). The storage rollers are 1:1.
    var motorUnits = new FeedbackConfigs().withSensorToMechanismRatio(1.0);
    m_shooterLeader.getConfigurator().apply(motorUnits);
    m_shooterFollower.getConfigurator().apply(motorUnits);
    m_indexer.getConfigurator().apply(motorUnits);

    // Ask the leader for a fresh speed often enough that "are we at RPM yet?" is not a stale number.
    m_shooterLeader.getVelocity().setUpdateFrequency(50);

    // The jam check reads the indexer every 20 ms loop.
    m_indexerVelocity.setUpdateFrequency(50);
    m_indexerCurrent.setUpdateFrequency(50);
  }

  /**
   * Every loop: watch the indexer for a jam while a feed is requested, and run it forward, backward
   * (to clear a jam) or stop as IndexerJamDetector decides. Also publishes the indexer values used
   * to tune the jam detection.
   */
  @Override
  public void periodic() {
    StatusSignal.refreshAll(m_indexerVelocity, m_indexerCurrent);
    double indexerRps = m_indexerVelocity.getValueAsDouble();
    Output out = m_jam.update(m_feedRequested, indexerRps, kIndexerVelocityRps, Timer.getFPGATimestamp());

    // Only drive the indexer here while a feed is requested. Otherwise stopIndexer() or
    // reverseIndex() (the X button) has already set it, and this must not undo that.
    if (m_feedRequested) {
      applyIndexer(out);
    }
    if (m_jam.justGaveUp()) {
      DriverStation.reportWarning(
          "Indexer jammed: still jammed after " + kIndexerMaxJams + " reverses (up to "
              + kIndexerMaxJams * kIndexerUnjamSeconds + " s). Indexer and storage rollers stopped until"
              + " the feed is released.",
          false);
    }

    SmartDashboard.putNumber("Outtake/IndexerRps", indexerRps);
    SmartDashboard.putNumber("Outtake/IndexerAmps", m_indexerCurrent.getValueAsDouble());
    SmartDashboard.putNumber("Outtake/IndexerJams", m_jam.totalJams());
    SmartDashboard.putString("Outtake/IndexerJamState", m_jam.mode().name());
    SmartDashboard.putNumber("Outtake/IndexerJamLevel", m_jam.jamLevel());
  }

  /**
   * What the jam clearing is doing to a feed right now: UNJAMMING while it runs the indexer backward,
   * GAVE_UP once it has stopped it, FEEDING or IDLE otherwise. The storage rollers follow this, so
   * they back up with the indexer and do not push fuel into it while it is stopped.
   */
  public IndexerJamDetector.Mode jamMode() {
    return m_feedRequested ? m_jam.mode() : IndexerJamDetector.Mode.IDLE;
  }

  /** Set the indexer motor to what the jam detector decided. */
  private void applyIndexer(Output out) {
    switch (out) {
      case FORWARD -> m_indexer.setControl(m_indexerRequest.withVelocity(kIndexerVelocityRps));
      case REVERSE -> m_indexer.setControl(m_indexerRequest.withVelocity(-kIndexerVelocityRps));
      default -> m_indexer.set(0);
    }
  }

  /**
   * Spin the shooter at an exact speed.
   *
   * <p>{@code rpm} is rotations per minute, which is the unit people tune shots in. The motor
   * controller wants rotations per second, so this divides by 60. The follower copies the leader
   * so both wheels match.
   */
  public void setShooterRpm(double rpm) {
    double rotationsPerSecond = rpm / 60.0;
    m_shooterLeader.setControl(m_velocityRequest.withVelocity(rotationsPerSecond));
    m_shooterFollower.setControl(new StrictFollower(kShooterLeaderId));
  }

  /** Simulation only: spin the simulated wheels. Runs after periodic() every robot loop. */
  @Override
  public void simulationPeriodic() {
    if (m_sim != null) {
      m_sim.update(0.02);
    }
  }

  /** Measured indexer speed, in rotations per second. */
  public double getIndexerRps() {
    return m_indexer.getVelocity().getValueAsDouble();
  }

  /** Measured shooter speed, in rotations per minute. */
  public double getShooterRpm() {
    return m_shooterLeader.getVelocity().getValueAsDouble() * 60.0;
  }

  /** Spin the shooter leader. The follower copies it. */
  public void shoot() {
    m_shooterLeader.setControl(m_velocityRequest.withVelocity(kShooterVelocityRps));
    m_shooterFollower.setControl(new StrictFollower(kShooterLeaderId));
  }

  /**
   * Spin the feeder forward. This is what pushes a ball into the shooter. Starts the jam check:
   * from here until stopIndexer(), periodic() runs the indexer and reverses it briefly if it jams.
   * Safe to call every loop.
   */
  public void index() {
    m_feedRequested = true;

    // Start right away, unless the jam detector is in the middle of reversing (or gave up):
    // then periodic() keeps control, so calling this every loop cannot undo the reverse.
    IndexerJamDetector.Mode mode = m_jam.mode();
    if (mode == IndexerJamDetector.Mode.IDLE || mode == IndexerJamDetector.Mode.FEEDING) {
      m_indexer.setControl(m_indexerRequest.withVelocity(kIndexerVelocityRps));
    }
  }

  /** Spin the feeder backward (the X button). Ends any feed, and with it the jam check. */
  public void reverseIndex() {
    m_feedRequested = false;
    m_indexer.setControl(m_indexerRequest.withVelocity(-kIndexerVelocityRps));
  }

  /** Spin the shooter at half speed and the feeder at a quarter speed. */
  public void shootSlow() {
    m_shooterLeader.setControl(
        m_velocityRequest.withVelocity(kShooterVelocityRps * kShooterSlowScale));
    m_shooterFollower.setControl(new StrictFollower(kShooterLeaderId));

    // A slow feed has no jam check: the detector's target is the normal feed speed.
    m_feedRequested = false;
    m_indexer.setControl(m_indexerRequest.withVelocity(kIndexerVelocityRps * kIndexerSlowScale));
  }

  public void stopShooter() {
    m_shooterLeader.set(0);
    m_shooterFollower.set(0);
  }

  /** Stop the feeder. Ends any feed, and with it the jam check. */
  public void stopIndexer() {
    m_feedRequested = false;
    m_indexer.set(0);
  }

  /** Reapplies shooter velocity until the command is interrupted. */
  public Command shootCommand() {
    return run(this::shoot);
  }

  /** Reapplies the slow shot until the command is interrupted. */
  public Command shootSlowCommand() {
    return run(this::shootSlow);
  }

  /** Reapplies indexer velocity until the command is interrupted. */
  public Command indexCommand() {
    return run(this::index);
  }

  /** Reapplies reverse indexer velocity until the command is interrupted. */
  public Command reverseIndexCommand() {
    return run(this::reverseIndex);
  }

  /**
   * Sets shooter velocity once and ends, so an auto step can continue while the wheels stay spun
   * up.
   */
  public Command startShooterCommand() {
    return runOnce(this::shoot);
  }

  /**
   * Sets indexer velocity once and ends, so an auto step can continue while the feeder stays spun
   * up.
   */
  public Command startIndexerCommand() {
    return runOnce(this::index);
  }

  public Command stopShooterCommand() {
    return runOnce(this::stopShooter);
  }

  public Command stopIndexerCommand() {
    return runOnce(this::stopIndexer);
  }
}
