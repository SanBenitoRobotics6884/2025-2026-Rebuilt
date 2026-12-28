// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Constants;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.S1CloseStateValue;
import com.ctre.phoenix6.signals.S2CloseStateValue;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;

public final class Constants {
  /**
   * Numbers that describe the Limelight and how much we trust it.
   *
   * <p>PhotonVision does the image processing on the Limelight. This class is only the robot-side
   * half: which camera to listen to, where that camera is bolted on, which field map to use, and
   * how skeptical to be of a pose before it is allowed to move swerve odometry.
   *
   * <p>Measure the camera from the center of the robot, on the floor. +X is forward, +Y is left,
   * +Z is up. If these inches are wrong, every vision pose is wrong by that same amount.
   */
  public static final class Vision {
    /**
     * Name of the camera in the PhotonVision dashboard (http://photonvision.local:5800). A fresh
     * Limelight 3 image calls the built-in camera {@code Camera_Module_v1}. If someone renames it
     * in the dashboard, this string has to be renamed to the exact same thing or the robot will
     * report {@code Vision/Connected = false} forever.
     */
    public static final String CAMERA_NAME = "Camera_Module_v1";

    /**
     * Which PhotonVision pipeline to run. Pipeline 0 has to be an AprilTag pipeline with 3D
     * tracking turned on. Pipelines are configured on the Limelight, not in this file.
     */
    public static final int APRILTAG_PIPELINE_INDEX = 0;

    /**
     * Lens position relative to the robot origin (center of the robot, on the floor), in inches
     * converted to meters: X forward, Y left, height above the floor. Measured on the robot
     * 2026-12-17 (they were 11.25, 5 and 8.5 in from last season).
     */
    public static final double CAM_XPOSE = Units.inchesToMeters(1.5);
    public static final double CAM_YPOSE = Units.inchesToMeters(0);
    public static final double CAM_HEIGHT = Units.inchesToMeters(19.5);

    /**
     * Which way the lens points, in radians. Zero means the lens faces straight forward, level
     * with the floor. Rotation order is roll (twist), then pitch (tilt up/down), then yaw (turn
     * left/right). Checked on the robot 2026-12-17: the camera is mounted level and straight.
     */
    public static final double CAM_YAW = Units.degreesToRadians(0);
    public static final double CAM_PITCH = Units.degreesToRadians(0);
    public static final double CAM_ROLL = Units.degreesToRadians(0);

    /**
     * The inches and angles above, packed into the one object PhotonVision wants. This is what
     * shifts a "where is the camera" answer into a "where is the robot" answer.
     */
    public static final Transform3d ROBOT_TO_CAMERA =
        new Transform3d(
            new Translation3d(CAM_XPOSE, CAM_YPOSE, CAM_HEIGHT),
            new Rotation3d(CAM_ROLL, CAM_PITCH, CAM_YAW));

    /**
     * Map of every official 2026 AprilTag. The Limelight must be given the same map in its
     * settings, or multi-tag poses will not agree with this one.
     *
     * <p>Most events use the welded field, which is what is loaded here. AndyMark fields are a
     * different map ({@link AprilTagFields#k2026RebuiltAndymark}). Using the wrong one shifts the
     * robot by a few inches in a way that is painful to debug.
     */
    public static final AprilTagFieldLayout FIELD_LAYOUT =
        AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

    /**
     * Starting "how wrong could this be?" for a vision pose, as [x meters, y meters, heading
     * radians].
     *
     * <p>These are not accuracy goals. They are weights. Around half a meter means the pose
     * estimator treats the camera as rough and only nudges odometry. Several meters means it barely
     * trusts the camera at all. Keep the heading value large on purpose (more than 2π rad is more
     * than a full turn of uncertainty) so a noisy camera angle cannot overwrite the Pigeon.
     *
     * <p>One tag starts at SINGLE_TAG_STD_DEVS. Two or more tags start at MULTI_TAG_STD_DEVS.
     * {@code VisionSubsystem} then makes
     * these worse as the tags get farther away. Tune them by comparing {@code Vision Field} to the
     * swerve pose while someone pushes the robot around.
     */
    public static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(4, 4, 8);
    public static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(0.5, 0.5, 1);

    /**
     * Single-tag poses with ambiguity above this are thrown away. 0 is a clean solve. 0.2 is
     * already suspicious. 1 means the tag looks the same in two different 3D positions, and the
     * camera may have picked the wrong one.
     */
    public static final double MAX_SINGLE_TAG_AMBIGUITY = 0.2;

    /**
     * A lone tag farther than this is ignored. At long range, one pixel of camera error is a large
     * position error, and there is no second tag to cross-check it.
     */
    public static final double MAX_SINGLE_TAG_DISTANCE_METERS = 4.0;

    /**
     * Pictures older than this are ignored. The drivetrain only keeps a short history of where it
     * was, and a correction has to land inside that history.
     */
    public static final double MAX_MEASUREMENT_LATENCY_SECONDS = 0.5;

    /**
     * A picture with two or more tags that disagrees with the robot's tracked position by more
     * than this many meters (or POSE_RESET_DEGREES) replaces it outright, while disabled or while
     * the tracked position is not trusted (see POSE_AGREE_METERS). Covers powering up somewhere
     * other than where the robot thinks, a code restart mid-match, and pressing Y. While enabled,
     * the driver's "forward" is kept where it was and eases back (see FORWARD_BLEND_SECONDS). Any
     * picture that disagrees this much also ends trust in the tracked position.
     */
    public static final double POSE_RESET_METERS = 0.5;

    /** Heading disagreement, in degrees, that triggers the reset described at POSE_RESET_METERS. */
    public static final double POSE_RESET_DEGREES = 15.0;

    /**
     * The tracked position only counts as trustworthy (for the right trigger's POSE mode) when a
     * vision pose agrees with it within this many meters and POSE_AGREE_DEGREES.
     */
    public static final double POSE_AGREE_METERS = 0.25;

    /** Heading agreement, in degrees, for POSE_AGREE_METERS. */
    public static final double POSE_AGREE_DEGREES = 5.0;

    /**
     * After a vision reset while enabled, the driver's field-centric "forward" first stays exactly
     * where it was, then eases back to the standard alliance direction at a fixed rate: the largest
     * possible offset (half a turn) takes this many seconds, smaller ones proportionally less, so a
     * few degrees settle before anyone notices. The controls never jump; a large offset is a slow
     * drift the driver steers through.
     */
    public static final double FORWARD_BLEND_SECONDS = 5.0;

    /**
     * Every AprilTag on the blue hub: two on each of its four faces, from the 2026 field map. Any
     * of them can be used to find the middle of the hub, so the robot can aim from any side.
     */
    public static final int[] BLUE_HUB_TAG_IDS = {18, 19, 20, 21, 24, 25, 26, 27};

    /** Every AprilTag on the red hub, two per face, from the 2026 field map. */
    public static final int[] RED_HUB_TAG_IDS = {2, 3, 4, 5, 8, 9, 10, 11};
  }

  public static final class Intake {
    /**
     * The two lead-screw motors. The code calls them "left" and "right" (names from the original
     * code, kept so nothing else has to change), but physically, as Phoenix Tuner names them:
     * <ul>
     *   <li>"left" = motor 20 = the FRONT-RIGHT screw ("Linear Screw FR" in Tuner)
     *   <li>"right" = motor 30 = the FRONT-LEFT screw ("Linear Screw FL" in Tuner)
     * </ul>
     * The same goes for every left/right name in the intake code and the Intake/Left* and
     * Intake/Right* dashboard keys.
     */
    public static final int kLeftScrewId = 20;
    public static final int kRightScrewId = 30;
    public static final int kIntakeRollerId = 10;
    public static final int kStorageRollerId = 40;

    /** CAN ID of the CANdi with the extension limit sensors, on the roboRIO CAN bus. */
    public static final int kCandiId = 11;

    /**
     * Input level that means each limit sensor is triggered. Ours drive High when triggered and
     * Low otherwise (checked in Phoenix Tuner X). CTRE's default, CloseWhenNotFloating, would read
     * Low as triggered too, so both sensors would always look closed.
     */
    public static final S1CloseStateValue kS1CloseState = S1CloseStateValue.CloseWhenHigh;
    public static final S2CloseStateValue kS2CloseState = S2CloseStateValue.CloseWhenHigh;

    /** Duty cycle for the intake roller. Negative pulls a game piece in. */
    public static final double kIntakeSpeed = -0.4;

    /**
     * The intake roller only runs once the intake is at least this far out, as a fraction of
     * kTravelRotations (1.0 = fully extended). Closer in, its wheels rub on internal parts.
     * Holding the button early is fine: the roller waits, starts on its own at this point, and
     * stops again if the intake moves back in past it. The storage roller has no limit.
     */
    public static final double kIntakeRollerMinExtension = 0.75;

    /** Duty cycle for the storage roller. Positive moves fuel toward the indexer. */
    public static final double kStorageSpeed = 0.4;

    /**
     * Storage roller (motor 40) direction, set by the code at startup so it does not depend on
     * what is saved on the motor (motor 40 was replaced 2026-12-17). Checked with B on its own
     * (2026-12-18): Clockwise_Positive ran it backwards, so it is CounterClockwise_Positive, the
     * factory default. B (and the shot's feed) should move fuel toward the indexer; X reverses it.
     */
    public static final InvertedValue kStorageRollerInverted = InvertedValue.CounterClockwise_Positive;

    /**
     * Which way the "left" screw motor (20, physically front-right) counts as positive. Positive must mean the intake moves OUT.
     * The encoder flips with this setting, so the dashboard can't show it wrong: watch the shaft.
     * If it turns inward on extend, flip this. Set on the robot 2026-12-11 (motor 20 ran inward).
     */
    public static final InvertedValue kLeftScrewInverted = InvertedValue.Clockwise_Positive;

    /**
     * How the "right" screw (30, physically front-left) turns relative to the "left" one (20): {@code Aligned} gives it the same
     * kLeftScrewInverted, {@code Opposed} the other one. Checked on the robot 2026-12-11: the
     * right motor (Clockwise_Positive) already turned outward, so flipping the left needed this
     * changed to Aligned to leave the right as it was. Watch the shaft, not the dashboard.
     */
    public static final MotorAlignmentValue kRightScrewAlignment = MotorAlignmentValue.Aligned;

    /**
     * Volts for the pit-test Jog Out / Jog In dashboard buttons. About 1 V turns a free Kraken
     * around 8 rot/s (kScrewKv), slow enough to see which way each shaft turns.
     */
    public static final double kJogVolts = 1.0;

    /** Position gain for each screw, volts per rotation of error. */
    public static final double kScrewKp = 2.0;

    /** Velocity feedforward for each screw, volts per rotation per second. */
    public static final double kScrewKv = 0.12;

    /**
     * How fast the shared target moves while both screws keep up, in motor rotations per second.
     * The intake is slower than this whenever one screw has to wait for the other. Was 15 (a full
     * move about 3.9 s, screws trailing the target by about 0.3 rot); 30 on 2026-12-27 (2.0 s,
     * trailing about 0.43 rot, no extra whip, about 1 rot past S2 at the stop); then 39 the same
     * day (about 1.55 s). Above about 0.5 rot of trailing the sync starts to slow the target.
     */
    public static final double kSyncSpeedRps = 39.0;

    /**
     * Soft landing: within kEndApproachRot of S1 or S2 (moving toward it) the target moves no faster
     * than kEndApproachRps, so the nuts arrive gently. Added 2026-12-27: at 39 rot/s the retract hit
     * S1 at about 32 rot/s and wedged the right screw (motor 30) at its end, so the next extend could
     * not move it (NO_PROGRESS / SCREWS_APART). It never jammed at 15. While not homed the ends are
     * not known, so every move (the walk-in steps) runs at kEndApproachRps. Rotations and rot/s.
     */
    public static final double kEndApproachRot = 4.0;
    public static final double kEndApproachRps = 10.0;

    /**
     * Speed of the pull-in during a shot, in motor rotations per second: 5.25, so the 6.5 in takes
     * about 6.2 s. Tuned 2026-12-18 (35% of the then 15 rot/s). Normal extend and retract use
     * kSyncSpeedRps.
     */
    public static final double kShotRetractRps = 5.25;

    /** kShotRetractRps as a fraction of kSyncSpeedRps, the form the sync takes. Worked out, not tuned. */
    public static final double kShotRetractSpeedScale = kShotRetractRps / kSyncSpeedRps;

    /**
     * How far the intake pulls in during a shot, in inches of travel, to compact the fuel toward
     * the indexer. The screws stop there (or earlier at S1) and the intake stays partly out; on
     * release it goes back out if it was out. Full travel is kSensorTravelInches (11.75 in).
     */
    public static final double kShotRetractInches = 6.5;

    /**
     * Inches the nut moves per turn of the screw. AndyMark am-3262a nut: 1/2-5 ACME, 5 threads
     * per inch, single start, so 1/5 = 0.2 in per turn.
     */
    public static final double kScrewLeadInches = 0.2;

    /** Motor turns per screw turn. The Krakens drive the screws directly. */
    public static final double kScrewGearRatio = 1.0;

    /** Full mechanical travel, hard stop to hard stop, in inches. */
    public static final double kTotalTravelInches = 12.0;

    /** Travel from the retracted sensor (S1) to the extended sensor (S2), in inches. */
    public static final double kSensorTravelInches = 11.75;

    /** Motor rotations per inch of intake travel: kScrewGearRatio / kScrewLeadInches. */
    public static final double kRotationsPerInch = kScrewGearRatio / kScrewLeadInches;

    /** S1 to S2 in motor rotations: kSensorTravelInches x kRotationsPerInch. */
    public static final double kTravelRotations = kSensorTravelInches * kRotationsPerInch;

    /**
     * The hard stops are about this far past each sensor, in motor rotations: half of
     * (kTotalTravelInches - kSensorTravelInches), times kRotationsPerInch. Assumes the extra
     * travel is split evenly between the two ends.
     */
    public static final double kHardStopPastSensorRot =
        (kTotalTravelInches - kSensorTravelInches) / 2.0 * kRotationsPerInch;

    /**
     * The target may go this far past each sensor before the move ends without it, in rotations
     * (divide by kRotationsPerInch for inches). Must stay less than kHardStopPastSensorRot so a
     * dead sensor stops the screws short of the hard stop instead of driving into it.
     */
    public static final double kTravelMarginRot = 0.5;

    /**
     * The shared target moves at full speed while the two screws are within this many rotations of
     * each other, slows as they get further apart, and stops at twice this. (Trailing the target
     * only slows it from kTrackingFaultRot / 3.) Pacing on the target error alone was too strict:
     * a screw that keeps up still reads a loop or two behind (15 rps x 10 ms = 0.15 rot; 0.3 at
     * 30 rps), so moves jittered and took 6-8 s instead of 4.
     */
    public static final double kFollowToleranceRot = 0.25;

    /**
     * How often each screw motor reports its position and velocity, Hz. Must be well above the
     * sync check rate (1 / kSyncPeriodSeconds = 100 Hz) so every check gets a fresh reading.
     */
    public static final double kScrewSignalHz = 250.0;

    /** Stop both screws when they are further apart than this, in rotations. */
    public static final double kSyncFaultRot = 1.0;

    /** Stop both screws when either is further than this from its target, in rotations. */
    public static final double kTrackingFaultRot = 1.5;

    /**
     * A fault condition must last this long before both screws stop, so one noisy reading can't
     * trip it. Should cover a few sync checks (kSyncPeriodSeconds each).
     */
    public static final double kFaultDebounceSeconds = 0.03;

    /** Stop when the target has been unable to move for this long: both screws are stuck. */
    public static final double kNoProgressSeconds = 0.5;

    /**
     * Longest one extend or retract may run, in seconds, as a last resort if every other check is
     * fooled. A full move takes at least kTravelRotations / kSyncSpeedRps seconds, so this leaves
     * room for one screw waiting on the other. Raise it if travel grows or sync speed drops.
     */
    public static final double kExtensionTimeoutSeconds = 12.0;

    /**
     * Furthest one retract press may move the screws before the intake is homed, in rotations.
     * The encoders zero at power-up, so until the retracted sensor (S1) has been seen the robot
     * does not know where the intake really is. Each D-pad-up press walks it in this far, so a
     * dead S1 sensor can never drive it the full travel. Reaching S1 homes it.
     */
    public static final double kUnhomedRetractStepRot = 7.0;

    /** How often the sync check runs, in seconds. Must be 0.02 or less. */
    public static final double kSyncPeriodSeconds = 0.01;

    /**
     * Shifts the sync check this many seconds after the main 20 ms robot loop's time slots, so the
     * two never fall due at the same moment. With 0.005 the sync check runs at 15, 25, 35, 45 ms...
     * and the main loop at 20, 40 ms..., so a button press handled in the main loop reaches the
     * screws 5 ms later. Without an offset they would share a slot every 20 ms, and WPILib does not
     * say which of the two runs first. Must be less than kSyncPeriodSeconds.
     */
    public static final double kSyncOffsetSeconds = 0.005;

    /**
     * Torque cap on each extension screw, in amps. Stator current is the current that makes torque,
     * so this is what keeps a jam from winding the linear actuator up.
     */
    public static final double kStatorCurrentLimitAmps = 40.0;

    /** Battery-current cap on each extension screw, in amps. */
    public static final double kSupplyCurrentLimitAmps = 30.0;
  }

  public static final class Outtake {
    public static final int kShooterLeaderId = 34;
    public static final int kShooterFollowerId = 62;
    /** "Outtake Indexer" in Phoenix Tuner. Was 50 here, which isn't on the bus (2026-12-12). */
    public static final int kIndexerId = 33;

    /** Fixed shooter speed (FIXED shots, passes and autos), in rotations per second, written as RPM / 60. */
    public static final double kShooterVelocityRps = 3000.0 / 60.0;

    /**
     * Indexer gearbox, motor turns per output turn. 3:1 until 2026-12-27, then 5:1 for more torque
     * to push through jams. The indexer is controlled in motor units (rotations per second at the
     * motor), so this only converts between feed speed and motor speed.
     */
    public static final double kIndexerGearRatio = 5.0;

    /**
     * Feed speed at the indexer output shaft, in rotations per second. 16.7 is the feed speed it
     * always had: 50 motor rot/s through the old 3:1. Kept the same after the change to 5:1.
     */
    public static final double kIndexerFeedRps = 50.0 / 3.0;

    /**
     * Indexer motor speed for feeding (and, backward, for clearing a jam), in rotations per second:
     * kIndexerFeedRps x kIndexerGearRatio = 83.3 at 5:1. A Kraken X60 tops out near 100, so there
     * is little headroom left. Worked out, not tuned.
     */
    public static final double kIndexerVelocityRps = kIndexerFeedRps * kIndexerGearRatio;

    /** Shooter and indexer speed gain, volts per rotation per second of speed error. */
    public static final double kP = 0.7;

    /**
     * Shooter and indexer velocity feedforward, volts per rotation per second of target speed.
     * This supplies most of the voltage to hold a speed; without it kP alone always leaves the
     * wheels short of the target. Matches a Kraken X60 (about 12 V at free speed).
     */
    public static final double kV = 0.12;

    /** Multiplier on {@link #kShooterVelocityRps} for the slow shooter. */
    public static final double kShooterSlowScale = 0.5;

    /** Multiplier on {@link #kIndexerVelocityRps} for the indexer during a slow shot. */
    public static final double kIndexerSlowScale = 0.25;

    /**
     * Indexer jam clearing (see IndexerJamDetector). While a feed is requested, the indexer
     * counts as stalled when it turns slower than kIndexerJamSpeedFraction of its target speed.
     * Stalled for kIndexerJamSeconds is a jam. Each jam in a row reverses longer: the first
     * kIndexerUnjamSeconds, the second twice that, the third three times (1, 2, 3 s), and the
     * storage rollers reverse with the indexer. After kIndexerMaxJams reverses, one more jam means
     * it is not clearing: the indexer and storage rollers stop and the Driver Station shows
     * "Indexer jammed" until the feed is released. Jams count for kIndexerJamWindowSeconds, and
     * kIndexerJamResetSeconds of feeding with no jam forgets them. After every start or restart
     * the indexer gets kIndexerJamGraceSeconds to speed up before it is watched. All in seconds
     * except the fraction (0 to 1) and the count.
     *
     * <p>History: starting values 2026-12-18. 2026-12-27: the first real jams were three fuel wedged
     * in an opening made for two. 0.5 s of reverse barely moved them (raised to 1.0 s); then, with the
     * 5:1 gearbox, 2 of 8 reverses ran free (about -85 rot/s, 6-10 A) and cleared it, but 6 fought at
     * the 40 A limit (about -33 rot/s) with the storage rollers still feeding forward, and re-jammed.
     * So the reverse now escalates and the storage rollers reverse too.
     */
    public static final double kIndexerJamSpeedFraction = 0.25;
    public static final double kIndexerJamSeconds = 0.15;
    public static final double kIndexerJamGraceSeconds = 0.5;
    public static final double kIndexerUnjamSeconds = 1.0;
    public static final int kIndexerMaxJams = 3;
    public static final double kIndexerJamWindowSeconds = 10.0;
    public static final double kIndexerJamResetSeconds = 5.0;

    /**
     * Seconds after the shot starts before the intake starts to stow, so the shooter spins up
     * and starts shooting before the intake begins pushing the fuel in. Was 1.0; 4.5 after the
     * first real shots (2026-12-18), where the intake compacted the fuel too soon.
     */
    public static final double kShotStowDelaySeconds = 4.5;
  }

  /**
   * Knobs for scoring on the hub while the right trigger is held.
   *
   * <p>The robot turns toward our hub AprilTag and measures how far away that tag is. That
   * distance picks the shooter RPM. The wheels take time to get there, so a ball is not fed
   * until the measured speed reaches that RPM. The robot does not have to drive to a special
   * distance first.
   *
   * <p>The two distance/RPM pairs define a straight line. A distance between them, closer than
   * the close shot, or farther than the far shot all use that same line. Time a shot at each
   * distance on the field, write down the RPM that scored, and replace these numbers.
   */
  public static final class Score {
    /**
     * The yaw we treat as "centered," in degrees. 0 means the middle of the hub is straight ahead
     * of the robot's center. A positive number means the robot stops turning with the hub that far
     * to the right. Use this if shots consistently land to one side.
     */
    public static final double kAimOffsetDegrees = 0.0;

    /**
     * How hard we turn toward the hub. The unit is "radians per second of turning, per radian the
     * hub is off center." Higher aims faster. Too high and the robot swings past and wobbles. Too
     * low and it aims slowly.
     */
    public static final double kTurnP = 5.0;

    /**
     * Fastest shooter command we will send, in rotations per minute. This is a motor limit. A
     * real distance past the far tune point still uses the line above, until it would ask for
     * more than this.
     */
    public static final double kMaxShooterRpm = 6000.0;

    /**
     * A tuned close shot. Distance is meters along the floor, from the robot center to the MIDDLE
     * of the hub (not to the tag on its face). Measure it that way when tuning.
     */
    public static final double kCloseDistanceMeters = 2.1;

    /** Shooter speed, in rotations per minute, that scored from {@link #kCloseDistanceMeters}. */
    public static final double kCloseRpm = 2200.0;

    /** A tuned far shot, measured the same way as {@link #kCloseDistanceMeters}. */
    public static final double kFarDistanceMeters = 4.1;

    /** Shooter speed, in rotations per minute, that scored from {@link #kFarDistanceMeters}. */
    public static final double kFarRpm = 3800.0;

    /**
     * A ball is fed once the measured shooter speed is within this many RPM below the target. A
     * loaded wheel never quite reaches the exact target, so waiting for it would never feed.
     * Smaller is more consistent but slower to fire.
     */
    public static final double kShooterReadyToleranceRpm = 100.0;

    /**
     * Once feeding has started, it keeps going until the shooter falls more than this many RPM
     * below the target (and starts again at kShooterReadyToleranceRpm). Each fuel going through
     * pulls the shooter down 100-400 RPM; with a single 100 RPM threshold the feed stopped and
     * restarted up to 24 times in 13 s (2026-12-27), bunching the fuel at the indexer between
     * restarts, which looked to cause some of the jams. Bigger means a steadier feed; smaller means
     * every fuel leaves closer to the target speed.
     */
    public static final double kShooterFeedDropToleranceRpm = 500.0;

    /**
     * How long we keep using the last hub picture after the camera misses a frame. The Limelight
     * is slower than the robot loop, so throwing the picture away immediately would pulse the
     * shooter off and on. Make it long enough to cover a few missed frames.
     */
    public static final double kMaxSightingAgeSeconds = 0.25;

    /**
     * With no hub tag in view, the shot distance can come from the robot's tracked field position
     * instead (wheels, corrected by any AprilTag vision). That position is trusted for this long
     * after the last vision pose that agreed with it (Vision.POSE_AGREE_METERS); wheel tracking
     * slowly drifts. After that, or before any agreeing vision pose, the shot falls back to the
     * fixed kShooterVelocityRps.
     */
    public static final double kPoseFallbackMaxAgeSeconds = 10.0;

    /**
     * Depth of each ALLIANCE ZONE from its ALLIANCE WALL, from the 2026 game manual section 5.3.
     * Rule G407 (MAJOR FOUL): a robot may launch into its HUB only with its bumpers partially or
     * fully inside its ALLIANCE ZONE. The right trigger only aims or picks a distance-based RPM
     * while the robot's center is inside, which leaves about half a robot of margin for position
     * error; anywhere else it uses the fixed kShooterVelocityRps (a pass).
     */
    public static final double kAllianceZoneDepthMeters = Units.inchesToMeters(158.6);
  }

  public static final class OperatorConstants {
    public static final double kSlowDriveScale = 0.5;

    public static final int kDriverControllerPort = 0;
    public static final int kOperatorControllerPort = 1;

    /** WPILib POV angles: up = 0, right = 90, down = 180, left = 270. */
    public static final int kPovUp = 0;
    public static final int kPovRight = 90;
    public static final int kPovDown = 180;
    public static final int kPovLeft = 270;

    /** Linear units are meters. Angular units are radians. */
    public static final double kMaxVelocity = 0;
    public static final double kMaxAcceleration = 0;
    public static final double kMaxAngularVelocity = 0;
    public static final double kMaxAngularAcceleration = 0;
  }

  private Constants() {}
}
