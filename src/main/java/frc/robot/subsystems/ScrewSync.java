// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

/**
 * Keeps the two intake lead screws turning together, turn for turn.
 *
 * <p>Both screws are position-controlled to targets that this class moves a small step at a time.
 * Before every step it checks each screw's own encoder. The target slows down, and stops if need
 * be, while the screws get apart or either trails it far, so the faster screw waits for the slower one. If a screw falls too
 * far behind, the two drift too far apart, or nothing moves for too long, {@link #step} reports a
 * {@link Fault} and the caller stops both motors.
 *
 * <p>Positions are motor rotations, positive = outward, and both encoders read 0 when retracted.
 *
 * <p>Two modes:
 *
 * <ul>
 *   <li>{@link Mode#SYNCED}: both screws follow one shared target in one direction.
 *   <li>{@link Mode#REALIGN}: one screw is held still while the other moves alone to match it.
 *       Used after a fault, or before a move when the screws start out of line.
 * </ul>
 *
 * <p>No hardware here, so unit tests can feed it scripted encoder readings.
 */
public final class ScrewSync {
  /** What this class is doing with the targets. */
  public enum Mode {
    IDLE,  // Not moving the targets. step() just returns DONE. Set by stop() and by a fault.
    SYNCED,  // Both targets move together, the same value, in one direction.
    REALIGN  // One target moves to line its screw up with the other; the other target stays put.
  }

  /** What step() tells the caller to do this loop. */
  public enum Result {
    RUNNING,  // Still moving.
    DONE,  // Realign finished, or a synced move reached the soft travel limit.
    FAULT  // Stop both screws now. See fault().
  }

  /** Why the last move was stopped with a fault. */
  public enum Fault {
    NONE,  // No fault (yet).
    SCREWS_APART,  // The two screws are further apart than the sync limit.
    LEFT_OFF_TARGET,  // The left screw is too far from where it was told to be.
    RIGHT_OFF_TARGET,  // The right screw is too far from where it was told to be.
    NO_PROGRESS  // The target could not advance for too long: something is holding the screws.
  }

  /** Tuning numbers. All distances are motor rotations. */
  public static final class Config {
    // See the constructor below for what each one means.
    final double speedRps;
    final double followTolerance;
    final double syncFault;
    final double trackingFault;
    final double debounceSeconds;
    final double noProgressSeconds;
    final double minTarget;
    final double maxTarget;

    /**
     * @param speedRps how fast the target moves while both screws keep up
     * @param followTolerance the target moves at full speed while the screws are within this of
     *     each other, slows as they get further apart, and stops at twice this
     * @param syncFault fault when the screws are further apart than this
     * @param trackingFault fault when a screw is further than this from its target
     * @param debounceSeconds a fault condition must last this long, so one noisy reading can't trip it
     * @param noProgressSeconds fault when the target has not moved for this long
     * @param minTarget lowest target ever commanded (a little past retracted)
     * @param maxTarget highest target ever commanded (a little past extended)
     */
    public Config(
        double speedRps,
        double followTolerance,
        double syncFault,
        double trackingFault,
        double debounceSeconds,
        double noProgressSeconds,
        double minTarget,
        double maxTarget) {
      this.speedRps = speedRps;
      this.followTolerance = followTolerance;
      this.syncFault = syncFault;
      this.trackingFault = trackingFault;
      this.debounceSeconds = debounceSeconds;
      this.noProgressSeconds = noProgressSeconds;
      this.minTarget = minTarget;
      this.maxTarget = maxTarget;
    }
  }

  /** Never step further than this many seconds' worth at once, e.g. after a loop overrun. */
  private static final double kMaxStepSeconds = 0.05;

  private final Config m_config;  // The tuning numbers this instance was built with. Never changes.

  /** Current travel limits. Start as the config's; narrowed while the intake is not homed. */
  private double m_minTarget;
  private double m_maxTarget;

  private Mode m_mode = Mode.IDLE;  // What this class is doing now. See Mode.
  private Fault m_fault = Fault.NONE;  // Why the last move faulted, or NONE. Cleared when the next move starts.
  private String m_faultDetail = "";  // Positions and targets at the moment of the last fault, for the Driver Station message.

  /**
   * Where each screw is told to be, in rotations. In SYNCED mode both are the same value. In
   * REALIGN mode only the moving screw's target changes.
   */
  private double m_leftTarget;
  private double m_rightTarget;

  /**
   * Feedforward speed for each screw this loop, rotations per second, sent to the motor along with
   * the target so it does not have to fall behind before it pushes. 0 when the target is not moving.
   */
  private double m_leftVelocity;
  private double m_rightVelocity;

  private int m_direction;  // +1 out, -1 in. In REALIGN, the direction the moving screw travels.
  private boolean m_realignMovesLeft;  // REALIGN only: true when the left screw moves and the right is held.
  private double m_realignGoal;  // REALIGN only: where the moving screw is headed (the held screw's position).

  private double m_lastTime = Double.NaN;  // Time of the previous step(), in seconds, to work out how far to move the target.

  private double m_lastAdvanceTime;  // When the target last moved a full follow tolerance. No-progress counts from here.
  private double m_advancedSince;  // How far the target has moved since m_lastAdvanceTime was last set, in rotations.
  private double m_badSince = Double.NaN;  // When the current fault condition was first seen; NaN while all is well.

  private double m_speedScale = 1.0;  // Fraction of the config's speedRps that moves use, 0 to 1. See setSpeedScale().

  private double m_speedCapRps = Double.POSITIVE_INFINITY;  // Highest target speed for every move, rot/s. See setSpeedCap().

  /**
   * Soft landing (see setEndApproach): within m_approachZoneRot of an end, in the direction of
   * travel, the target moves no faster than m_approachRps. The ends are the sensor positions, in
   * rotations. A zone of 0 turns it off (the default).
   */
  private double m_approachLowEnd;
  private double m_approachHighEnd;
  private double m_approachZoneRot;
  private double m_approachRps = Double.POSITIVE_INFINITY;

  /** Starts IDLE with the config's travel limits. */
  public ScrewSync(Config config) {
    m_config = config;
    resetTravelLimits();
  }

  /**
   * Use these travel limits instead of the config's until {@link #resetTravelLimits()}. Takes
   * effect on the next {@link #step}, so set it before starting a move.
   */
  public void setTravelLimits(double minTarget, double maxTarget) {
    m_minTarget = minTarget;
    m_maxTarget = maxTarget;
  }

  /**
   * Run moves at a fraction of the config's speed, for example 0.75 for three-quarter speed. Takes
   * effect on the next {@link #step}, and stays until changed again, so set it before starting a
   * move. Values outside 0 to 1 are clamped.
   */
  public void setSpeedScale(double scale) {
    m_speedScale = Math.max(0, Math.min(1, scale));
  }

  /**
   * Turn on the soft landing: once the target is within {@code zoneRot} of an end, moving toward
   * it, it moves no faster than {@code capRps}, so the screws arrive gently instead of driving
   * the nuts into the end at full speed. Applies to synced moves and realigns. Stays until changed.
   *
   * @param lowEnd where the retracted end is, rotations (S1)
   * @param highEnd where the extended end is, rotations (S2)
   * @param zoneRot how far before an end the slow-down starts, rotations; 0 turns it off
   * @param capRps the target speed inside the zone, rotations per second
   */
  public void setEndApproach(double lowEnd, double highEnd, double zoneRot, double capRps) {
    m_approachLowEnd = lowEnd;
    m_approachHighEnd = highEnd;
    m_approachZoneRot = Math.max(0, zoneRot);
    m_approachRps = capRps;
  }

  /**
   * Cap the target speed of every move, in rotations per second, wherever the screws are; infinity
   * for no cap. Used while not homed, when the ends are not known. Stays until changed.
   */
  public void setSpeedCap(double capRps) {
    m_speedCapRps = capRps;
  }

  /** Go back to the config's travel limits. */
  public void resetTravelLimits() {
    m_minTarget = m_config.minTarget;
    m_maxTarget = m_config.maxTarget;
  }

  /** Lowest target a move may command now, in rotations. */
  public double minTarget() {
    return m_minTarget;
  }

  /** Highest target a move may command now, in rotations. */
  public double maxTarget() {
    return m_maxTarget;
  }

  /** What this class is doing now. */
  public Mode mode() {
    return m_mode;
  }

  /** Why the last move faulted, or NONE. */
  public Fault fault() {
    return m_fault;
  }

  /** The numbers behind the last fault, for the Driver Station message. */
  public String faultDetail() {
    return m_faultDetail;
  }

  /** Where the left screw should be this loop, in rotations. */
  public double leftTarget() {
    return m_leftTarget;
  }

  /** Where the right screw should be this loop, in rotations. */
  public double rightTarget() {
    return m_rightTarget;
  }

  /** Feedforward for the left screw this step, in rotations per second. */
  public double leftVelocity() {
    return m_leftVelocity;
  }

  /** Feedforward for the right screw this step, in rotations per second. */
  public double rightVelocity() {
    return m_rightVelocity;
  }

  /** True when the screws are within the follow tolerance of each other. */
  public boolean inLine(double leftPos, double rightPos) {
    return Math.abs(leftPos - rightPos) <= m_config.followTolerance;
  }

  /**
   * Start (or reverse) a synced move. The shared target starts at the screw that is further
   * behind in the new direction, so neither screw is ever pushed ahead of the other.
   *
   * @param direction +1 extend, -1 retract
   */
  public void startSynced(double leftPos, double rightPos, int direction, double now) {
    m_direction = direction > 0 ? 1 : -1;

    // Extending: the screw further in (smaller position) is behind. Retracting: the one further
    // out (larger position) is behind.
    double start = m_direction > 0 ? Math.min(leftPos, rightPos) : Math.max(leftPos, rightPos);
    m_leftTarget = start;
    m_rightTarget = start;
    begin(Mode.SYNCED, now);
  }

  /**
   * Start re-aligning. The screw that is ahead in {@code aheadDirection} is moved back alone to
   * the other screw's position. The other screw is held where it is, because it may be the one
   * that jammed.
   *
   * @param aheadDirection +1 if the failed move was extending, -1 if it was retracting
   */
  public void startRealign(double leftPos, double rightPos, int aheadDirection, double now) {
    int ahead = aheadDirection >= 0 ? 1 : -1;

    // "Ahead" when extending means further out; when retracting, further in. Multiplying the gap
    // by the direction turns both cases into one test: positive means the left screw is ahead.
    // On a tie (gap 0) the left one moves, which is harmless: it is already at its goal.
    m_realignMovesLeft = ahead * (leftPos - rightPos) >= 0;
    double moving = m_realignMovesLeft ? leftPos : rightPos;
    m_realignGoal = m_realignMovesLeft ? rightPos : leftPos;

    // The moving screw goes toward the goal, which is usually backwards from the failed move.
    m_direction = m_realignGoal >= moving ? 1 : -1;

    // Both targets start where the screws are now, so neither screw jumps.
    m_leftTarget = leftPos;
    m_rightTarget = rightPos;
    begin(Mode.REALIGN, now);
  }

  /** Stop following without a fault. */
  public void stop() {
    m_mode = Mode.IDLE;
    m_leftVelocity = 0;
    m_rightVelocity = 0;
  }

  /**
   * One check. Call every sync check (kSyncPeriodSeconds) with fresh encoder readings.
   *
   * <p>Each call does two things, in this order:
   *
   * <ol>
   *   <li><b>Check.</b> Compare each screw with the target it was given last loop, and with the
   *       other screw. Anything wrong for longer than the debounce time ends the move with FAULT.
   *   <li><b>Move the target on.</b> In SYNCED mode, both targets advance together at a speed that
   *       drops as the screws get apart or fall behind (see {@link #pace}). In REALIGN mode,
   *       {@link #stepRealign} moves only one screw's target.
   * </ol>
   *
   * <p>The check comes first so a target is never moved on past a screw that did not follow.
   *
   * @param leftPos left screw encoder, rotations, positive = out
   * @param rightPos right screw encoder, rotations, positive = out
   * @param now current time, seconds
   * @return what the caller should do with the motors
   */
  public Result step(double leftPos, double rightPos, double now) {
    if (m_mode == Mode.IDLE) {
      return Result.DONE;
    }
    // Seconds since the last step: 0 on the first step of a move, never negative, and capped at
    // kMaxStepSeconds so a slow loop cannot throw the target far ahead of the screws in one jump.
    double dt = Double.isNaN(m_lastTime) ? 0 : Math.max(0, Math.min(now - m_lastTime, kMaxStepSeconds));
    m_lastTime = now;

    // No feedforward unless the target actually moves below, so a paused target never pushes.
    m_leftVelocity = 0;
    m_rightVelocity = 0;

    // 1. Verify: did each screw actually get to where it was told?
    //    Errors are screw minus target: positive means the screw is further out than its target.
    double leftErr = leftPos - m_leftTarget;
    double rightErr = rightPos - m_rightTarget;
    double apart = leftPos - rightPos;  // Positive means the left screw is further out than the right.

    // Look for one problem, in priority order. The first test that matches is the one reported,
    // even if later ones would match too:
    //   1. SCREWS_APART, but only in SYNCED mode. In REALIGN the screws start apart on purpose.
    //   2. LEFT_OFF_TARGET, then 3. RIGHT_OFF_TARGET: a screw is not where it was told to be.
    //   4. NO_PROGRESS: both screws are fine, but the target has not got anywhere for too long.
    Fault bad = Fault.NONE;
    if (m_mode == Mode.SYNCED && Math.abs(apart) > m_config.syncFault) {
      bad = Fault.SCREWS_APART;
    } else if (Math.abs(leftErr) > m_config.trackingFault) {
      bad = Fault.LEFT_OFF_TARGET;
    } else if (Math.abs(rightErr) > m_config.trackingFault) {
      bad = Fault.RIGHT_OFF_TARGET;
    } else if (now - m_lastAdvanceTime > m_config.noProgressSeconds) {
      bad = Fault.NO_PROGRESS;
    }

    // Debounce: a problem must last debounceSeconds before it stops the move.
    if (bad != Fault.NONE) {
      // Something is wrong this loop. Remember when it started, unless it was already wrong last loop.
      if (Double.isNaN(m_badSince)) {
        m_badSince = now;
      }
      // Wrong for long enough: stop with a fault. Only this loop's problem is reported, even if a
      // different one was seen first.
      if (now - m_badSince >= m_config.debounceSeconds) {
        m_fault = bad;
        m_faultDetail =
            String.format(
                "left %.2f (target %.2f), right %.2f (target %.2f), apart %.2f rotations",
                leftPos, m_leftTarget, rightPos, m_rightTarget, apart);
        m_mode = Mode.IDLE;
        return Result.FAULT;
      }
      // Not long enough yet: carry on normally below, as if nothing were wrong.
    } else {
      // A clean loop restarts the debounce timer.
      m_badSince = Double.NaN;
    }

    // "Arrived" means close enough to the target that a finished move can be called done.
    boolean leftArrived = Math.abs(leftErr) <= m_config.followTolerance;
    boolean rightArrived = Math.abs(rightErr) <= m_config.followTolerance;

    // 2. Move the target on. Realigning moves only one screw, so it has its own method.
    if (m_mode == Mode.REALIGN) {
      return stepRealign(leftPos, rightPos, leftArrived, rightArrived, dt, now);
    }

    // SYNCED from here on.
    // 2. Advance at a speed set mainly by how far apart the two screws are: full speed while they
    //    are within the follow tolerance of each other, slowing to a stop at twice that, so the
    //    faster screw waits for the slower one. Trailing the target only slows it once a screw is
    //    a third of the way to the tracking fault (stopping at two thirds): a screw that keeps up
    //    still trails a little, because its reading is a loop old and kP needs some error to push.
    //    Smooth slowing, not stop and start, so the motors don't jerk.

    // The end of travel in the direction of the move. Both targets are equal in SYNCED mode, so
    // checking the left one is enough.
    double limit = m_direction > 0 ? m_maxTarget : m_minTarget;
    boolean atLimit = m_direction > 0 ? m_leftTarget >= limit : m_leftTarget <= limit;
    if (atLimit) {
      // The target can go no further. Wait for both screws to catch up to it, then report DONE.
      // (Normally the limit sensor ends the move before this; see ExtensionStateMachine.update.)
      return leftArrived && rightArrived ? Result.DONE : Result.RUNNING;
    }
    // A screw may trail its target this far before the target starts to slow down for it.
    double lagStart = m_config.trackingFault / 3;

    // Full speed times the worse (smaller) of two fractions, each from 0 to 1:
    //  - how far apart the two screws are (full speed up to followTolerance, 0 at twice that)
    //  - how far the slower screw trails the target (full speed up to lagStart, 0 at twice that)
    double speed =
        m_config.speedRps
            * m_speedScale
            * Math.min(
                pace(Math.abs(apart), m_config.followTolerance),
                pace(Math.max(behind(leftErr), behind(rightErr)), lagStart));

    // Never faster than the speed cap or, near an end, the soft landing. Judged from where a
    // full-speed step would put the target, so it slows before entering the zone, not one step in.
    speed = Math.min(speed, speedLimit(m_leftTarget + m_direction * speed * dt, m_direction));

    // Move only when there is a speed and some time has passed (dt is 0 on the first step).
    if (speed > 0 && dt > 0) {
      double next = m_leftTarget + m_direction * speed * dt;

      // Never past the end of travel: min when extending, max when retracting.
      next = m_direction > 0 ? Math.min(next, limit) : Math.max(next, limit);
      m_leftTarget = next;
      m_rightTarget = next;
      m_leftVelocity = m_direction * speed;
      m_rightVelocity = m_leftVelocity;
      advanced(speed * dt, now);
    }
    return Result.RUNNING;
  }

  /**
   * The REALIGN half of {@link #step}, called after the fault checks have passed. Moves the target
   * of the screw that is ahead back toward the held screw's position, a step at a time, and leaves
   * the held screw's target alone.
   *
   * <p>The moving screw's target slows down if that screw falls behind it, the same way a synced
   * move does, so the screw is never dragged. The no-progress timer still runs, so a screw that
   * will not move ends in NO_PROGRESS.
   *
   * @param leftPos left screw encoder, rotations
   * @param rightPos right screw encoder, rotations
   * @param leftArrived left screw is within the follow tolerance of its target (unused here)
   * @param rightArrived right screw is within the follow tolerance of its target (unused here)
   * @param dt seconds since the last step, already capped
   * @param now current time, seconds
   * @return DONE once the moving screw is lined up, otherwise RUNNING
   */
  private Result stepRealign(
      double leftPos, double rightPos, boolean leftArrived, boolean rightArrived, double dt, double now) {
    // Pick out the screw that is moving and its target; the held screw does not matter here.
    double movingPos = m_realignMovesLeft ? leftPos : rightPos;
    double movingTarget = m_realignMovesLeft ? m_leftTarget : m_rightTarget;

    // Finished when BOTH are true:
    //  - the moving screw itself is within the follow tolerance of the goal, and
    //  - its target has been walked all the way to the goal (equal, allowing for rounding).
    // The second test stops it calling DONE early when the screw starts close to the goal but the
    // target has not caught up yet.
    if (Math.abs(movingPos - m_realignGoal) <= m_config.followTolerance
        && Math.abs(movingTarget - m_realignGoal) < 1e-9) {
      m_mode = Mode.IDLE;
      return Result.DONE;
    }
    // Full speed while the moving screw keeps up with its target, slowing to 0 as it falls behind
    // by twice the follow tolerance.
    double speed =
        m_config.speedRps * m_speedScale * pace(behind(movingPos - movingTarget), m_config.followTolerance);

    // Never faster than the speed cap or, near an end, the soft landing. Judged from where a
    // full-speed step would put the target, so it slows before entering the zone, not one step in.
    speed = Math.min(speed, speedLimit(movingTarget + m_direction * speed * dt, m_direction));

    // Move only when there is a speed and some time has passed (dt is 0 on the first step).
    if (speed > 0 && dt > 0) {
      double next = movingTarget + m_direction * speed * dt;

      // Never past the goal: min when moving out, max when moving in.
      next = m_direction > 0 ? Math.min(next, m_realignGoal) : Math.max(next, m_realignGoal);
      double velocity = m_direction * speed;

      // Update only the moving screw. The held screw keeps its target and gets no feedforward.
      if (m_realignMovesLeft) {
        m_leftTarget = next;
        m_leftVelocity = velocity;
      } else {
        m_rightTarget = next;
        m_rightVelocity = velocity;
      }
      advanced(speed * dt, now);
    }
    return Result.RUNNING;
  }

  /**
   * The fastest a target at {@code target}, moving in {@code direction}, may go this step: the
   * speed cap, and the soft-landing speed once it is within the approach zone of the end it is
   * heading for.
   *
   * @param target where the target would be after this step at full speed, rotations
   * @param direction +1 out (toward the high end), -1 in (toward the low end)
   * @return the speed limit, rotations per second (infinity for none)
   */
  private double speedLimit(double target, int direction) {
    double limit = m_speedCapRps;

    // Distance left to the end it is moving toward. Inside the zone, also cap at the landing speed.
    double toEnd = direction > 0 ? m_approachHighEnd - target : target - m_approachLowEnd;
    if (m_approachZoneRot > 0 && toEnd < m_approachZoneRot) {
      limit = Math.min(limit, m_approachRps);
    }
    return limit;
  }

  /**
   * Count a move of the target toward progress. Only a full follow tolerance of movement resets
   * the no-progress timer: a target slowed to a crawl behind a jammed screw keeps creeping by ever
   * smaller amounts, and that must still end in NO_PROGRESS.
   *
   * @param distance how far the target moved this step, rotations (never negative)
   * @param now current time, seconds
   */
  private void advanced(double distance, double now) {
    m_advancedSince += distance;

    // Enough movement since the timer last reset: reset it again and start a new count.
    if (m_advancedSince >= m_config.followTolerance) {
      m_advancedSince = 0;
      m_lastAdvanceTime = now;
    }
  }

  /**
   * How far a screw trails its target in the direction of travel. 0 if it is level or ahead.
   *
   * <p>The error is screw minus target. Extending, a screw behind has a negative error; retracting,
   * a positive one. Multiplying by -direction makes "behind" positive either way.
   */
  private double behind(double error) {
    return Math.max(0, -m_direction * error);
  }

  /**
   * Fraction of full speed: 1 while {@code amount} is up to {@code start}, falling to 0 at twice that.
   *
   * <p>For example with start 0.25: amount 0.25 gives 1, 0.375 gives 0.5, 0.5 and more give 0.
   */
  private static double pace(double amount, double start) {
    return Math.max(0, Math.min(1, (2 * start - amount) / start));
  }

  /** Common start of every move: set the mode and clear the fault, timers and feedforward. */
  private void begin(Mode mode, double now) {
    m_mode = mode;
    m_fault = Fault.NONE;
    m_faultDetail = "";
    m_lastTime = now;
    m_lastAdvanceTime = now;
    m_advancedSince = 0;
    m_badSince = Double.NaN;
    m_leftVelocity = 0;
    m_rightVelocity = 0;
  }
}
