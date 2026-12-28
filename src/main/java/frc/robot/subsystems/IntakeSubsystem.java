// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static frc.robot.Constants.Constants.Intake.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANdiConfiguration;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANdi;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.S1StateValue;
import com.ctre.phoenix6.signals.S2StateValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.ExtensionStateMachine.State;
import java.util.function.Supplier;

/**
 * The intake: two lead screws that slide it out and in, the intake roller on the front, and the
 * storage roller inside.
 *
 * <p>The screws are driven by {@link #syncLoop()}, which {@code Robot} runs every 10 ms. Button
 * presses and autos only <i>request</i> a move ({@link #extend()}, {@link #retract()}); the loop
 * carries it out. The decisions live in {@link ExtensionStateMachine} and {@link ScrewSync}, which
 * have no hardware so they can be unit tested; this class reads the sensors and drives the motors.
 */
public class IntakeSubsystem extends SubsystemBase {
  // Motors.
  // "Left" and "right" are the code's names only: left = motor 20, physically the front-right
  // screw; right = motor 30, physically the front-left screw. See Constants.Intake.kLeftScrewId.
  private final TalonFX m_leftScrew = new TalonFX(kLeftScrewId);
  private final TalonFX m_rightScrew = new TalonFX(kRightScrewId);
  private final TalonFX m_intakeRoller = new TalonFX(kIntakeRollerId);
  private final TalonFX m_storageRoller = new TalonFX(kStorageRollerId);

  /**
   * CANdi with the two extension limit sensors. S1 is fully retracted, S2 is fully extended. The
   * sensors drive their input High when triggered and Low otherwise, so the constructor sets both
   * inputs to count as closed only when High (CTRE's default counts any non-floating level, Low
   * included, as closed). If a sensor ever reads backwards, change kS1CloseState / kS2CloseState.
   */
  private final CANdi m_candi = new CANdi(kCandiId);

  /** S1 closed = fully retracted, S2 closed = fully extended. */
  private final StatusSignal<Boolean> m_retractedSignal = m_candi.getS1Closed();
  private final StatusSignal<Boolean> m_extendedSignal = m_candi.getS2Closed();

  /** Raw pin levels (High / Low / Floating), shown on the dashboard for wiring checks. */
  private final StatusSignal<S1StateValue> m_s1StateSignal = m_candi.getS1State();
  private final StatusSignal<S2StateValue> m_s2StateSignal = m_candi.getS2State();

  /** Screw encoder positions, motor rotations, positive = out. */
  private final StatusSignal<Angle> m_leftPosSignal = m_leftScrew.getPosition();
  private final StatusSignal<Angle> m_rightPosSignal = m_rightScrew.getPosition();

  // Velocities only to correct each position for how old it is (see readSensors).
  private final StatusSignal<AngularVelocity> m_leftVelSignal = m_leftScrew.getVelocity();
  private final StatusSignal<AngularVelocity> m_rightVelSignal = m_rightScrew.getVelocity();

  // Control requests, made once and reused every loop with new values:
  //  - m_leftRequest / m_rightRequest: go to a position (with a velocity feedforward), using the
  //    slot 0 gains from configureScrew. Used during a normal move.
  //  - m_neutral: no output. With brake mode on, the screws hold where they stop.
  //  - m_jog: a fixed voltage, for the pit jog only.
  private final PositionVoltage m_leftRequest = new PositionVoltage(0).withSlot(0);
  private final PositionVoltage m_rightRequest = new PositionVoltage(0).withSlot(0);
  private final NeutralOut m_neutral = new NeutralOut();
  private final VoltageOut m_jog = new VoltageOut(0);

  /**
   * Pit test only: volts to put on both screws, positive = out, or 0 for none. Set by
   * {@link #jogCommand}. Bypasses the sync, fault and homing checks; only the limit sensor in the
   * direction of travel stops it.
   */
  private double m_jogVolts;

  /**
   * Decides what the extension does each loop (see its class comment). The tuning numbers all come
   * from Constants.Intake; the travel limits are the full travel plus a small margin at each end.
   */
  private final ExtensionStateMachine m_extension =
      new ExtensionStateMachine(
          new ScrewSync.Config(
              kSyncSpeedRps,
              kFollowToleranceRot,
              kSyncFaultRot,
              kTrackingFaultRot,
              kFaultDebounceSeconds,
              kNoProgressSeconds,
              -kTravelMarginRot,
              kTravelRotations + kTravelMarginRot),
          kExtensionTimeoutSeconds,
          kUnhomedRetractStepRot);

  // Latest readings, refreshed by syncLoop() through readSensors():
  //  - m_leftPos / m_rightPos: screw positions, rotations, positive = out, corrected for age.
  //  - m_retracted / m_extended: S1 / S2 triggered.
  //  - m_sensorsOk: every one of the readings above arrived fine this loop. When false, the
  //    others may be stale, so nothing is moved on them.
  private double m_leftPos;
  private double m_rightPos;
  private boolean m_retracted;
  private boolean m_extended;
  private boolean m_sensorsOk;

  /**
   * Duty cycle the intake roller has been asked for (0 = off). It only reaches the motor while
   * {@link #intakeRollerAllowed} says the intake is far enough out. See syncLoop().
   */
  private double m_intakeRollerRequest;

  private boolean m_intakeRollerAllowed;  // Whether the intake roller was allowed to run on the last loop. For the dashboard.

  private final IntakeSim m_sim;  // Simulated screws and sensors. Null on the real robot.

  private boolean m_holdingShotRetraction;  // True from the first retract of a shot until that shot puts the screws back.

  /** Latched on the first retract of a shot. True only when that shot started fully extended. */
  private boolean m_restoreExtensionAfterShot;

  /** Creates a new IntakeSubsystem. Every boot starts in {@link State#REST}. */
  public IntakeSubsystem() {
    // The right motor's direction is set relative to the left's: Opposed turns the other way,
    // Aligned the same way. So inverting the left alone would also flip the right.
    InvertedValue rightInverted =
        kRightScrewAlignment == MotorAlignmentValue.Opposed ? flip(kLeftScrewInverted) : kLeftScrewInverted;
    configureScrew(m_leftScrew, kLeftScrewInverted);
    configureScrew(m_rightScrew, rightInverted);
    configureCandi();

    // Soft landing: slow down near S1 (0) and S2 (kTravelRotations) so the nuts are not driven
    // into the ends at full speed. Before homing, every move runs at the landing speed.
    m_extension.setEndApproach(0.0, kTravelRotations, kEndApproachRot, kEndApproachRps);

    // Storage roller direction comes from the code, not from whatever is saved on the motor.
    // Applying MotorOutputConfigs resets only that group (direction, neutral mode, output limits).
    m_storageRoller.getConfigurator().apply(new MotorOutputConfigs().withInverted(kStorageRollerInverted));

    // Fresh readings for every sync check. The screw encoders report faster than the check runs:
    // at the same rate, the two drift in and out of step, so a check sometimes gets the previous
    // report again and the screws look up to half a rotation apart for one loop.
    BaseStatusSignal.setUpdateFrequencyForAll(
        kScrewSignalHz, m_leftPosSignal, m_rightPosSignal, m_leftVelSignal, m_rightVelSignal);
    BaseStatusSignal.setUpdateFrequencyForAll(
        1.0 / kSyncPeriodSeconds, m_retractedSignal, m_extendedSignal);

    // Both encoders start equal, so the screws are compared turn for turn from power-up. The first
    // retract that reaches S1 sets both to 0 again.
    zeroScrews();
    stopScrews();

    // In simulation, fake screws and sensors stand in for the real ones. Created before the S1
    // read below so the simulated sensor already shows where the intake starts.
    m_sim =
        RobotBase.isSimulation()
            ? new IntakeSim(
                m_leftScrew,
                m_rightScrew,
                m_candi,
                kLeftScrewInverted,
                rightInverted,
                IntakeSim.startRotationsFromEnvironment())
            : null;

    // Where the intake is at power-up decides whether the encoders mean anything:
    // - On S1: fully retracted, so 0 is right. Homed.
    // - On S2: fully extended, the usual state after a match. Set both encoders to the full
    //   travel and call it homed, so one retract press brings it all the way in (S1 then sets the
    //   exact 0). kTravelRotations is at the outer end of where S2 sits, so if the intake is
    //   really a little further in, S1 is just reached sooner.
    // - Both closed: a sensor is wrong. Neither, or a sensor can't be read: somewhere in between.
    //   Not homed: extend is refused and retract walks in a few rotations per press until S1.
    // Wait up to 0.25 s for each sensor, and note whether the read worked.
    boolean atRetracted = m_retractedSignal.waitForUpdate(0.25).getValue();
    boolean s1Ok = m_retractedSignal.getStatus().isOK();
    boolean atExtended = m_extendedSignal.waitForUpdate(0.25).getValue();
    boolean s2Ok = m_extendedSignal.getStatus().isOK();

    // Why the intake is not homed, or null when it is. The checks run in priority order; the first
    // match wins:
    //   1. A read failed: the values cannot be trusted, so the rest is not looked at.
    //   2. Both triggered: impossible, so a sensor is wrong.
    //   3. On S2 only: extended. Set the encoders to the full travel. Homed.
    //   4. On neither: somewhere in between.
    //   (On S1 only matches nothing: the encoders were just zeroed, so it is homed as is.)
    String notHomedWhy = null;
    if (!s1Ok || !s2Ok) {
      notHomedWhy = "a limit sensor could not be read at power-up";
    } else if (atRetracted && atExtended) {
      notHomedWhy = "both limit sensors (S1 and S2) read triggered at power-up; check them";
    } else if (atExtended) {
      setScrews(kTravelRotations);
    } else if (!atRetracted) {
      notHomedWhy = "it was between the sensors (S1 and S2) at power-up";
    }
    m_extension.setHomed(notHomedWhy == null);
    if (notHomedWhy != null) {
      DriverStation.reportWarning(
          "Intake not homed: " + notHomedWhy + ". Press retract to walk it in "
              + kUnhomedRetractStepRot + " rotations at a time until S1.",
          false);
    }
  }

  /** S1: the intake is fully retracted. */
  public boolean isRetracted() {
    return m_retracted;
  }

  /** S2: the intake is fully extended. */
  public boolean isExtended() {
    return m_extended;
  }

  /** What the extension is doing now. */
  public State getExtensionState() {
    return m_extension.state();
  }

  /**
   * The lead-screw sync check. {@code Robot} runs this every {@link
   * frc.robot.Constants.Constants.Intake#kSyncPeriodSeconds}. It reads both screw
   * encoders and both limit sensors, checks that each screw really turned as far as it was told,
   * and then either moves both on together or stops both.
   *
   * <p>In order: read the sensors, step the state machine, react to how the state changed
   * (messages, homing), send the screw motors their commands, then gate the intake roller.
   */
  public void syncLoop() {
    if (m_sim != null) {
      // Simulation: move the fake screws once per sync check, the rate the real encoders report at.
      m_sim.update(kSyncPeriodSeconds);
    }
    readSensors();
    double now = Timer.getFPGATimestamp();

    // The state before and after this loop's check, so the code below can see what just changed.
    State before = m_extension.state();
    State state;
    if (m_sensorsOk) {
      state = m_extension.update(m_leftPos, m_rightPos, m_retracted, m_extended, now);
    } else {
      // No trustworthy encoder or sensor data: do not move the screws on a guess.
      m_extension.stop();
      state = m_extension.state();
    }

    // React to what just changed. Only one of these two runs per loop:
    //  - just entered FAULT: tell the drive team which fault, with the numbers.
    //  - just ended a move (anything else to REST): say how it ended, and home if it was a
    //    retract that reached S1.
    if (state == State.FAULT && before != State.FAULT) {
      DriverStation.reportError(
          "Intake screws stopped, " + m_extension.fault() + ": " + m_extension.faultDetail()
              + " (left = motor " + kLeftScrewId + ", front-right screw; right = motor "
              + kRightScrewId + ", front-left screw). Press extend or retract to re-align them.",
          false);
    } else if (before != State.REST && state == State.REST) {
      // How the move ended. Timed out is reported over hit the soft limit; a move that ended on
      // its sensor reports nothing.
      if (m_extension.lastMoveTimedOut()) {
        DriverStation.reportError(
            "Intake move timed out after " + kExtensionTimeoutSeconds + " s without its limit sensor.",
            false);
      } else if (m_extension.lastMoveHitSoftLimit()) {
        DriverStation.reportWarning(
            "Intake reached the travel limit without its CANdi sensor triggering. Check the sensor"
                + " and kTravelRotations.",
            false);
      }
      // Not part of the else-if above: this runs however the move ended. A retract that stopped
      // on S1 is exactly at 0, so set the encoders there and count the intake as homed.
      if (before == State.RETRACTING && m_retracted) {
        zeroScrews();
        m_extension.setHomed(true);
      }
    }
    // Home without a move when ALL of these are true: not homed yet, the readings are good, S1 is
    // triggered, and nothing is moving (zeroing the encoders mid-move would jump the targets).
    if (!m_extension.isHomed() && m_sensorsOk && m_retracted && !m_extension.isDriving()) {
      // Sitting on S1 (e.g. the power-up read failed): that is home, no move needed.
      zeroScrews();
      m_extension.setHomed(true);
    }
    // An extend press was refused since the last loop because the intake is not homed.
    if (m_extension.takeExtendRefused()) {
      DriverStation.reportWarning(
          "Intake not homed: extend ignored. Retract to the S1 sensor first.", false);
    }

    // Send the screw motors their commands. Priority order, first match wins:
    //   1. A jog is running and the state machine is not moving the screws: jog.
    //   2. The state machine is moving the screws: go to its targets.
    //   3. Otherwise: stop.
    // A move started during a jog wins over the jog (case 2), because a jog is only a pit test.
    if (m_jogVolts != 0 && !m_extension.isDriving()) {
      // The sensor in the direction of the jog: S2 jogging out, S1 jogging in.
      boolean atSensor = m_jogVolts > 0 ? m_extended : m_retracted;

      // Jog only while the readings are good and that sensor has not triggered; otherwise stop.
      if (m_sensorsOk && !atSensor) {
        m_leftScrew.setControl(m_jog.withOutput(m_jogVolts));
        m_rightScrew.setControl(m_jog.withOutput(m_jogVolts));
      } else {
        stopScrews();
      }
    } else if (m_extension.isDriving()) {
      m_leftScrew.setControl(
          m_leftRequest
              .withPosition(m_extension.leftTarget())
              .withVelocity(m_extension.leftVelocity()));
      m_rightScrew.setControl(
          m_rightRequest
              .withPosition(m_extension.rightTarget())
              .withVelocity(m_extension.rightVelocity()));
    } else {
      stopScrews();
    }

    // Intake roller: only spin it once the intake is far enough out that the wheels clear, and
    // only on good readings. Otherwise it is held at 0 but the request is kept, so it starts by
    // itself once the intake gets far enough out.
    m_intakeRollerAllowed =
        m_sensorsOk
            && intakeRollerAllowed(m_extension.isHomed(), m_extended, m_leftPos, m_rightPos);
    m_intakeRoller.set(m_intakeRollerAllowed ? m_intakeRollerRequest : 0.0);
  }

  /**
   * Whether the intake is far enough out for the intake roller to spin without rubbing.
   *
   * <p>Fully extended (S2 closed) is always far enough. Otherwise the encoders decide, using the
   * screw that is further in, but only once the intake is homed. Before that, the encoder
   * position is a guess, so the roller waits.
   *
   * <p>Static and hardware-free so the unit tests can call it directly.
   *
   * @param homed the encoders' 0 is known to be fully retracted
   * @param extendedSensor S2 is triggered
   * @param leftPos left screw position, rotations
   * @param rightPos right screw position, rotations
   */
  static boolean intakeRollerAllowed(
      boolean homed, boolean extendedSensor, double leftPos, double rightPos) {
    // Checked in this order; the first that applies decides:
    //   1. S2 triggered: allowed, even when not homed, because the sensor does not need the encoders.
    //   2. Not homed: not allowed, because the encoder positions below are a guess.
    //   3. Otherwise: allowed once the screw that is further in has passed the minimum extension.
    if (extendedSensor) {
      return true;
    }
    if (!homed) {
      return false;
    }
    return Math.min(leftPos, rightPos) >= kIntakeRollerMinExtension * kTravelRotations;
  }

  /**
   * The storage roller follows the indexer's jam clearing (see setStorageFollows): while feeding,
   * it runs forward, backward while the indexer is unjamming, and stops if the indexer gave up.
   */
  private Supplier<IndexerJamDetector.Mode> m_indexerJamMode = () -> IndexerJamDetector.Mode.IDLE;

  private boolean m_storageFeedRequested;  // True between runStorage() and stopStorage() / reverseStorage() / stopRollers().

  /**
   * Make the storage roller follow the indexer's jam clearing while it feeds: backward while the
   * indexer reverses to clear a jam (like the X button), stopped if the indexer gave up, forward
   * otherwise. Without this it always runs forward while feeding.
   *
   * @param jamMode the indexer's jam-clearing mode, for example OuttakeSubsystem::jamMode
   */
  public void setStorageFollows(Supplier<IndexerJamDetector.Mode> jamMode) {
    m_indexerJamMode = jamMode;
  }

  /**
   * Updates the dashboard, and keeps the storage roller in step with the indexer's jam clearing
   * while a storage feed is requested. The screw control work happens in {@link #syncLoop()}.
   */
  @Override
  public void periodic() {
    if (m_storageFeedRequested) {
      applyStorage();
    }

    SmartDashboard.putString("Intake/State", m_extension.state().name());
    SmartDashboard.putString("Intake/Fault", m_extension.fault().name());
    SmartDashboard.putBoolean("Intake/Homed", m_extension.isHomed());
    SmartDashboard.putBoolean("Intake/RollerAllowed", m_intakeRollerAllowed);
    SmartDashboard.putNumber(
        "Intake/ExtendedPercent", 100.0 * Math.min(m_leftPos, m_rightPos) / kTravelRotations);

    // Left = motor 20 (front-right screw), Right = motor 30 (front-left screw).
    SmartDashboard.putNumber("Intake/LeftPos", m_leftPos);
    SmartDashboard.putNumber("Intake/RightPos", m_rightPos);
    SmartDashboard.putNumber("Intake/Apart", m_leftPos - m_rightPos);
    SmartDashboard.putNumber("Intake/LeftTarget", m_extension.leftTarget());
    SmartDashboard.putNumber("Intake/RightTarget", m_extension.rightTarget());

    // Target speed this loop, rot/s: below kSyncSpeedRps when the sync is holding a screw back.
    SmartDashboard.putNumber("Intake/TargetRps", m_extension.leftVelocity());
    SmartDashboard.putBoolean("Intake/RetractedLimit", m_retracted);
    SmartDashboard.putBoolean("Intake/ExtendedLimit", m_extended);
    SmartDashboard.putBoolean("Intake/SensorsOK", m_sensorsOk);
    SmartDashboard.putString("Intake/S1Pin", m_s1StateSignal.refresh().getValue().toString());
    SmartDashboard.putString("Intake/S2Pin", m_s2StateSignal.refresh().getValue().toString());
    SmartDashboard.putBoolean("Intake/RestoreAfterShot", m_restoreExtensionAfterShot);
  }

  /**
   * Simulation only: put the intake back to fully retracted and homed, with everything stopped,
   * so a test can start the next auto from a known state. Does nothing on the real robot.
   */
  public void simResetRetracted() {
    // On the real robot there is no simulation to reset.
    if (m_sim == null) {
      return;
    }
    m_extension.stop();
    m_extension.setHomed(true);
    stopScrews();
    stopRollers();
    clearShotMemory();
    m_sim.setPosition(0.0);
    zeroScrews();
  }

  /** Simulation only: where the simulated intake really is, in rotations. NaN on the robot. */
  public double simPosition() {
    return m_sim == null ? Double.NaN : m_sim.position();
  }

  /** Start extending. The sync loop stops it when S2 triggers. Safe to call from auto. */
  public void extend() {
    m_extension.setSpeedScale(1.0);
    m_extension.requestExtend(m_leftPos, m_rightPos, m_extended, Timer.getFPGATimestamp());
  }

  /** Start retracting at full speed. The sync loop stops it when S1 triggers. Safe to call from auto. */
  public void retract() {
    m_extension.setSpeedScale(1.0);
    m_extension.requestRetract(m_leftPos, m_rightPos, m_retracted, Timer.getFPGATimestamp());
  }

  /** Stop the extension where it is. A fault stays latched until the next extend or retract. */
  public void stopExtension() {
    m_extension.stop();
    stopScrews();
  }

  /**
   * Pull the extension in for a shot, to compact the fuel toward the indexer: at most
   * kShotRetractInches (it stops there, or earlier at S1), at kShotRetractSpeedScale of full
   * speed so the fuel is pushed in gently. The first call remembers whether it was fully extended so
   * {@link #restoreAfterShot()} can send it back out. Further calls during the same shot do
   * nothing, so a retract that stopped early is not restarted every loop.
   */
  public void retractForShot() {
    // Already retracted for this shot.
    if (m_holdingShotRetraction) {
      return;
    }
    // Send it back out after the shot if it is out now, or was on its way out.
    m_restoreExtensionAfterShot = isExtended() || m_extension.state() == State.EXTENDING;
    m_holdingShotRetraction = true;
    m_extension.setSpeedScale(kShotRetractSpeedScale);
    m_extension.requestRetract(
        m_leftPos, m_rightPos, m_retracted, kShotRetractInches * kRotationsPerInch, Timer.getFPGATimestamp());
  }

  /** Extend again when the shot that retracted the intake had started extended. */
  public void restoreAfterShot() {
    // This shot never retracted the intake (or it was already restored): nothing to undo.
    if (!m_holdingShotRetraction) {
      return;
    }
    // Clear the shot memory first, then extend only if the shot started extended.
    m_holdingShotRetraction = false;
    boolean restore = m_restoreExtensionAfterShot;
    m_restoreExtensionAfterShot = false;
    if (restore) {
      extend();
    }
  }

  /**
   * Forget a shot that never finished, e.g. an auto that ended between starting and stopping the
   * shooter. Without this, the next shot would skip its retract and might extend on release
   * because of what the unfinished shot remembered. Does not move the screws.
   */
  public void clearShotMemory() {
    m_holdingShotRetraction = false;
    m_restoreExtensionAfterShot = false;
  }

  /** Ask for the intake roller to pull game pieces in. */
  public void intake() {
    // syncLoop() starts it once the intake is far enough out.
    m_intakeRollerRequest = kIntakeSpeed;
  }

  /** Ask for the intake roller to push game pieces out. Gated the same way as {@link #intake()}. */
  public void reverseIntake() {
    m_intakeRollerRequest = -kIntakeSpeed;
  }

  /**
   * Feed with the storage roller at kStorageSpeed until stopStorage(), stopRollers() or
   * reverseStorage(). While feeding it follows the indexer's jam clearing (see setStorageFollows).
   * Unlike the intake roller, it is not gated by the extension. Safe to call every loop.
   */
  public void runStorage() {
    m_storageFeedRequested = true;
    applyStorage();
  }

  /**
   * Set the storage roller for a feed: forward at kStorageSpeed, backward while the indexer is
   * clearing a jam, stopped if it gave up.
   */
  private void applyStorage() {
    switch (m_indexerJamMode.get()) {
      case UNJAMMING -> m_storageRoller.set(-kStorageSpeed);
      case GAVE_UP -> m_storageRoller.set(0);
      default -> m_storageRoller.set(kStorageSpeed);
    }
  }

  /** Run the storage roller in reverse, at -kStorageSpeed (the X button). Ends any storage feed. */
  public void reverseStorage() {
    m_storageFeedRequested = false;
    m_storageRoller.set(-kStorageSpeed);
  }

  /** Stop the intake roller and the storage roller. */
  public void stopRollers() {
    m_intakeRollerRequest = 0;
    m_intakeRoller.set(0);
    m_storageFeedRequested = false;
    m_storageRoller.set(0);
  }

  /** Stop the storage roller. */
  public void stopStorage() {
    m_storageFeedRequested = false;
    m_storageRoller.set(0);
  }

  /** Start extending and end right away. The sync loop finishes the move. */
  public Command extendCommand() {
    return runOnce(this::extend);
  }

  /** Start retracting and end right away. The sync loop finishes the move. */
  public Command retractCommand() {
    return runOnce(this::retract);
  }

  /** Extend and wait until the move ends (or faults), for auto steps that must not continue early. */
  public Command extendAndWaitCommand() {
    return extendCommand().andThen(waitUntilStopped());
  }

  /** Retract and wait until the move ends (or faults), for auto steps that must not continue early. */
  public Command retractAndWaitCommand() {
    return retractCommand().andThen(waitUntilStopped());
  }

  /**
   * Pit test: turn both screws at a fixed low voltage for as long as this runs, positive = out.
   * For checking motor directions. No syncing or fault checks, so watch it: it only stops itself
   * at the limit sensor in the direction it is going.
   */
  public Command jogCommand(double volts) {
    return startEnd(
        () -> {
          stopExtension();
          m_jogVolts = volts;
        },
        () -> {
          m_jogVolts = 0;
          stopScrews();
        });
  }

  /** Stop the extension where it is, and end right away. */
  public Command stopExtensionCommand() {
    return runOnce(this::stopExtension);
  }

  /** Run the intake roller in for as long as this command runs. Does not stop it on end. */
  public Command intakeCommand() {
    return run(this::intake);
  }

  /** Run the intake roller out for as long as this command runs. Does not stop it on end. */
  public Command reverseIntakeCommand() {
    return run(this::reverseIntake);
  }

  /** Run the storage roller forward for as long as this command runs. Does not stop it on end. */
  public Command runStorageCommand() {
    return run(this::runStorage);
  }

  /** Run the storage roller in reverse for as long as this command runs. Does not stop it on end. */
  public Command reverseStorageCommand() {
    return run(this::reverseStorage);
  }

  /** Stop both rollers, and end right away. */
  public Command stopRollersCommand() {
    return runOnce(this::stopRollers);
  }

  /** Stop the storage roller, and end right away. */
  public Command stopStorageCommand() {
    return runOnce(this::stopStorage);
  }

  /** Does not require the subsystem, so a shot or button can still change the move meanwhile. */
  private Command waitUntilStopped() {
    return Commands.waitUntil(() -> !m_extension.isDriving());
  }

  /**
   * Read every intake sensor in one go and store the results in m_leftPos, m_rightPos,
   * m_retracted, m_extended and m_sensorsOk.
   */
  private void readSensors() {
    StatusCode status =
        BaseStatusSignal.refreshAll(
            m_leftPosSignal,
            m_rightPosSignal,
            m_leftVelSignal,
            m_rightVelSignal,
            m_retractedSignal,
            m_extendedSignal);
    m_sensorsOk = status.isOK();

    // Each position moved on to where the screw is now, from its age and the screw's speed, so the
    // two screws are compared at the same moment even when their reports arrived at different times.
    m_leftPos = BaseStatusSignal.getLatencyCompensatedValueAsDouble(m_leftPosSignal, m_leftVelSignal);
    m_rightPos =
        BaseStatusSignal.getLatencyCompensatedValueAsDouble(m_rightPosSignal, m_rightVelSignal);
    m_retracted = m_retractedSignal.getValue();
    m_extended = m_extendedSignal.getValue();
  }

  /** Stop both screw motors (brake mode holds them). Does not change the state machine. */
  private void stopScrews() {
    // Each screw is stopped on its own; neither follows the other.
    m_leftScrew.setControl(m_neutral);
    m_rightScrew.setControl(m_neutral);
  }

  /** Set both encoders to 0: fully retracted. */
  private void zeroScrews() {
    setScrews(0);
  }

  /** Set both encoders to the same position, in rotations. */
  private void setScrews(double rotations) {
    m_leftScrew.setPosition(rotations);
    m_rightScrew.setPosition(rotations);
    m_leftPos = rotations;
    m_rightPos = rotations;
  }

  /**
   * Brake when stopped, positive = outward, position gains, and torque/battery current caps. Each
   * screw gets the same settings so they behave the same.
   */
  private void configureScrew(TalonFX screw, InvertedValue inverted) {
    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.MotorOutput.Inverted = inverted;
    config.Slot0.kP = kScrewKp;
    config.Slot0.kV = kScrewKv;
    config.CurrentLimits.StatorCurrentLimit = kStatorCurrentLimitAmps;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = kSupplyCurrentLimitAmps;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLowerLimit = kSupplyCurrentLimitAmps;
    config.CurrentLimits.SupplyCurrentLowerTime = 0.0;
    // Send it to the motor, and tell the drive team if that failed.
    StatusCode status = screw.getConfigurator().apply(config);
    if (!status.isOK()) {
      DriverStation.reportError(
          "Intake screw TalonFX " + screw.getDeviceID() + " was not configured: " + status, false);
    }
  }

  /** Tell the CANdi which input level means "sensor triggered". See the m_candi comment. */
  private void configureCandi() {
    var config = new CANdiConfiguration();
    config.DigitalInputs.S1CloseState = kS1CloseState;
    config.DigitalInputs.S2CloseState = kS2CloseState;
    StatusCode status = m_candi.getConfigurator().apply(config);
    if (!status.isOK()) {
      DriverStation.reportError(
          "Intake CANdi " + kCandiId + " was not configured, so its limit sensors may read as"
              + " always triggered: " + status,
          false);
    }
  }

  /** The opposite motor direction. */
  private static InvertedValue flip(InvertedValue value) {
    return value == InvertedValue.Clockwise_Positive
        ? InvertedValue.CounterClockwise_Positive
        : InvertedValue.Clockwise_Positive;
  }
}
