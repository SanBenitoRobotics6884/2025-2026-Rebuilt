// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

/**
 * Decides what the intake extension is doing, and where each lead screw should be.
 *
 * <p>This class has no hardware in it. {@link IntakeSubsystem} reads both screw encoders and the
 * two CANdi limit sensors every sync check (kSyncPeriodSeconds), hands them to {@link #update},
 * and drives the screws to {@link #leftTarget()} / {@link #rightTarget()} while
 * {@link #isDriving()} is true. The screws are kept turning together by {@link ScrewSync}.
 *
 * <ul>
 *   <li>{@link State#REST}: screws stopped. This is where every reboot starts.
 *   <li>{@link State#EXTENDING}: both screws move out together until S2 (extended) triggers.
 *   <li>{@link State#RETRACTING}: both screws move in together until S1 (retracted) triggers.
 *   <li>{@link State#REALIGNING}: one screw moves alone to line up with the other, then the
 *       requested move starts.
 *   <li>{@link State#FAULT}: a screw jammed or the two got out of step. Both are stopped. The next
 *       extend or retract request re-aligns them first.
 * </ul>
 *
 * <p><b>Homing.</b> The encoders zero at power-up, so "0" only means retracted if the intake was
 * retracted then. Until S1 has been seen, the intake is <i>not homed</i>: extend requests are
 * refused, and each retract request moves the screws in at most {@code unhomedStepRot}. The pit
 * crew walks the intake in one press at a time, and a broken S1 can never drive it the full
 * travel. The caller marks it homed (and zeroes the encoders) when a retract reaches S1.
 */
public final class ExtensionStateMachine {
  /** What the extension is doing. See the class comment for each one. */
  public enum State {
    REST,
    EXTENDING,
    RETRACTING,
    REALIGNING,
    FAULT
  }

  private final ScrewSync m_sync;  // Moves the two screw targets and checks the screws follow them.
  private final double m_timeoutSeconds;  // Longest one move (or one realign) may take before it is stopped, in seconds.
  private final double m_unhomedStepRot;  // Furthest one retract request may move the screws while not homed, in rotations.

  private boolean m_homed = true;  // False until S1 has been seen since power-up. See the class comment.
  private boolean m_extendRefused;  // Set when an extend was refused because the intake is not homed. Cleared when read.

  private State m_state = State.REST;  // The current state. Every boot starts at REST.
  private int m_pendingDirection;  // Direction to move once re-aligned: +1 extend, -1 retract.
  private int m_lastDirection = 1;  // Direction of the last move, used to decide which screw is "ahead" after a fault.
  private double m_moveStartSeconds;  // When the current move (or realign) started, for the timeout.
  private boolean m_timedOut;  // True when the last move ended on the timeout. Cleared by the next request.

  /** True when the last move ran out of travel without its sensor. Cleared by the next request. */
  private boolean m_softLimitReached;

  /**
   * Furthest the requested retract may move the screws, in rotations, measured from where it
   * starts. Infinity means all the way to S1. Set by every retract request.
   */
  private double m_retractDistanceRot = Double.POSITIVE_INFINITY;

  private boolean m_shortRetract;  // True while the running retract stops short of S1 on purpose (m_retractDistanceRot).

  private double m_approachRps = Double.POSITIVE_INFINITY;  // Soft-landing speed, rot/s; also the cap while not homed.

  /**
   * @param config tuning numbers for the {@link ScrewSync} this class drives
   * @param timeoutSeconds last-resort cap on one move, in case every other check is fooled
   * @param unhomedStepRot furthest one retract request may move the screws while not homed
   */
  public ExtensionStateMachine(
      ScrewSync.Config config, double timeoutSeconds, double unhomedStepRot) {
    m_sync = new ScrewSync(config);
    m_timeoutSeconds = timeoutSeconds;
    m_unhomedStepRot = unhomedStepRot;
  }

  /** Whether the encoders' 0 is known to be fully retracted. Starts true. */
  public boolean isHomed() {
    return m_homed;
  }

  /**
   * Mark the intake homed (the encoders were just zeroed at S1) or not homed (powered up away
   * from S1). Takes effect on the next request.
   */
  public void setHomed(boolean homed) {
    m_homed = homed;
  }

  /** True once after an extend was refused because the intake is not homed. */
  public boolean takeExtendRefused() {
    boolean refused = m_extendRefused;
    m_extendRefused = false;
    return refused;
  }

  /** The current state. */
  public State state() {
    return m_state;
  }

  /** True when the screws should be position-controlled to the targets this loop. */
  public boolean isDriving() {
    return m_state == State.EXTENDING
        || m_state == State.RETRACTING
        || m_state == State.REALIGNING;
  }

  /**
   * Turn on the soft landing (see {@link ScrewSync#setEndApproach}): within {@code zoneRot} of S1
   * or S2 the screws move no faster than {@code capRps}. While not homed the ends are not known,
   * so every move is capped at {@code capRps} instead.
   *
   * @param lowEnd S1's position once homed, rotations (0)
   * @param highEnd S2's position once homed, rotations (the full travel)
   * @param zoneRot how far before an end to slow down, rotations; 0 turns it off
   * @param capRps the landing speed, rotations per second
   */
  public void setEndApproach(double lowEnd, double highEnd, double zoneRot, double capRps) {
    m_sync.setEndApproach(lowEnd, highEnd, zoneRot, capRps);
    m_approachRps = capRps;
  }

  /**
   * Run the next moves at this fraction of full speed (0 to 1). Stays until changed, so set it
   * before every request that needs a particular speed.
   */
  public void setSpeedScale(double scale) {
    m_sync.setSpeedScale(scale);
  }

  /** Where the left screw should be this loop, in rotations. Only meaningful while driving. */
  public double leftTarget() {
    return m_sync.leftTarget();
  }

  /** Where the right screw should be this loop, in rotations. Only meaningful while driving. */
  public double rightTarget() {
    return m_sync.rightTarget();
  }

  /** Feedforward for the left screw this loop, rotations per second. */
  public double leftVelocity() {
    return m_sync.leftVelocity();
  }

  /** Feedforward for the right screw this loop, rotations per second. */
  public double rightVelocity() {
    return m_sync.rightVelocity();
  }

  /** Why the last move faulted, or NONE. */
  public ScrewSync.Fault fault() {
    return m_sync.fault();
  }

  /** The positions and targets at the last fault, for the Driver Station message. */
  public String faultDetail() {
    return m_sync.faultDetail();
  }

  /** True when the last move ended on the overall timeout instead of a sensor. */
  public boolean lastMoveTimedOut() {
    return m_timedOut;
  }

  /** True when the last move stopped at the travel limit without its sensor triggering. */
  public boolean lastMoveHitSoftLimit() {
    return m_softLimitReached;
  }

  /** Start moving out. Does nothing when S2 says it is already extended (unless faulted). */
  public void requestExtend(
      double leftPos, double rightPos, boolean extendedLimit, double nowSeconds) {
    request(1, leftPos, rightPos, extendedLimit, nowSeconds);
  }

  /** Start moving in, to S1. Does nothing when S1 says it is already retracted (unless faulted). */
  public void requestRetract(
      double leftPos, double rightPos, boolean retractedLimit, double nowSeconds) {
    requestRetract(leftPos, rightPos, retractedLimit, Double.POSITIVE_INFINITY, nowSeconds);
  }

  /**
   * Start moving in, but no further than {@code maxDistanceRot} from where the screws are now. The
   * move ends at REST when it has gone that far, or earlier at S1. Stopping short is the plan, so
   * it does not count as a missed sensor ({@link #lastMoveHitSoftLimit} stays false).
   *
   * @param maxDistanceRot furthest to move in, rotations; infinity means all the way to S1
   */
  public void requestRetract(
      double leftPos, double rightPos, boolean retractedLimit, double maxDistanceRot, double nowSeconds) {
    m_retractDistanceRot = maxDistanceRot;
    request(-1, leftPos, rightPos, retractedLimit, nowSeconds);
  }

  /** Stop where the screws are. A fault stays a fault, so the next move still re-aligns first. */
  public void stop() {
    m_sync.stop();

    // Leave FAULT alone: stopping does not fix whatever caused it.
    if (m_state != State.FAULT) {
      m_state = State.REST;
    }
  }

  /**
   * Run one check. Called every sync check while the robot runs.
   *
   * <p>This never starts a move; only {@link #requestExtend} and {@link #requestRetract} do. It
   * moves a running move on, or ends it. The checks run in priority order, and the first one that
   * ends the move wins:
   *
   * <ol>
   *   <li>Not moving (REST or FAULT): nothing to do.
   *   <li>The limit sensor for the direction of travel triggered: done, REST.
   *   <li>ScrewSync found a fault: FAULT.
   *   <li>The move took too long: REST, with {@link #lastMoveTimedOut()} set.
   *   <li>ScrewSync finished: a realign hands on to the requested move; a move ends in REST.
   *   <li>Otherwise: keep going.
   * </ol>
   *
   * @param leftPos left screw encoder, rotations, positive = out
   * @param rightPos right screw encoder, rotations, positive = out
   * @param retractedLimit S1 is triggered
   * @param extendedLimit S2 is triggered
   * @param nowSeconds current time
   * @return the state for this loop
   */
  public State update(
      double leftPos,
      double rightPos,
      boolean retractedLimit,
      boolean extendedLimit,
      double nowSeconds) {
    // 1. Not moving: nothing to check. A FAULT stays a FAULT until the next request.
    if (!isDriving()) {
      return m_state;
    }

    // 2. The sensors end a move before anything else, so a move that arrives counts as arrived
    //    even if the screws drifted apart on the same loop. Only the sensor ahead counts: S2 while
    //    extending, S1 while retracting. REALIGNING is never stopped here: it only moves one screw
    //    a little, often while sitting on a sensor.
    if ((m_state == State.EXTENDING && extendedLimit)
        || (m_state == State.RETRACTING && retractedLimit)) {
      m_sync.stop();
      m_state = State.REST;
      return m_state;
    }

    // 3. Let ScrewSync check the screws and move the targets on.
    ScrewSync.Result result = m_sync.step(leftPos, rightPos, nowSeconds);
    if (result == ScrewSync.Result.FAULT) {
      m_state = State.FAULT;
      return m_state;
    }

    // 4. Last resort: the move has run too long. Checked after the fault, so a move that faults
    //    and times out on the same loop is reported as the (more useful) fault.
    if (nowSeconds - m_moveStartSeconds > m_timeoutSeconds) {
      m_sync.stop();
      m_timedOut = true;
      m_state = State.REST;
      return m_state;
    }

    // 5. ScrewSync finished. What that means depends on what was running:
    //    - REALIGNING: the screws are lined up, so start the move that was asked for, unless its
    //      sensor already shows it is there.
    //    - EXTENDING / RETRACTING: the target reached the end of travel without the sensor.
    if (result == ScrewSync.Result.DONE) {
      if (m_state == State.REALIGNING) {
        // The sensor for the requested direction: S2 for extend, S1 for retract.
        boolean alreadyThere = m_pendingDirection > 0 ? extendedLimit : retractedLimit;
        if (alreadyThere) {
          m_state = State.REST;
        } else {
          startSynced(m_pendingDirection, leftPos, rightPos, nowSeconds);
        }
      } else {
        // Before homing, stopping at the step limit is the plan, not a missed sensor. So is a
        // short retract stopping at its distance.
        m_softLimitReached = m_homed && !m_shortRetract;
        m_state = State.REST;
      }
    }
    // 6. Still moving.
    return m_state;
  }

  /**
   * Shared body of {@link #requestExtend} and {@link #requestRetract}. Decides whether to ignore
   * the request, realign first, or start the move. The checks run in priority order:
   *
   * <ol>
   *   <li>Extend while not homed: refused.
   *   <li>Already moving that way: ignored (holding a button calls this every loop).
   *   <li>Already at the sensor, and not faulted or realigning: nothing to do, REST.
   *   <li>Faulted, or the screws are out of line: realign first, then move.
   *   <li>Already realigning (and now in line): keep realigning, then go the new way.
   *   <li>At the sensor: REST. (A safety net; the checks above already catch this today.)
   *   <li>Otherwise: start the move.
   * </ol>
   *
   * @param direction +1 extend, -1 retract
   * @param leftPos left screw encoder, rotations
   * @param rightPos right screw encoder, rotations
   * @param alreadyThere the sensor for this direction is triggered (S2 for extend, S1 for retract)
   * @param nowSeconds current time
   */
  private void request(
      int direction, double leftPos, double rightPos, boolean alreadyThere, double nowSeconds) {
    if (direction > 0 && !m_homed) {
      // The travel limit means nothing until S1 has zeroed the encoders.
      m_extendRefused = true;
      return;
    }
    State target = direction > 0 ? State.EXTENDING : State.RETRACTING;  // The state this request is asking for.

    // Already doing exactly this: leave the running move alone.
    if (m_state == target) {
      return;
    }
    // A new request: forget how the last move ended.
    m_timedOut = false;
    m_softLimitReached = false;

    // Already at the sensor this request heads for: nothing to do, not even line the screws up.
    // They often settle a few tenths of a rotation apart after a move, and realigning here would
    // turn one of them by that much for a press that should do nothing. A fault still realigns.
    if (alreadyThere && m_state != State.FAULT && m_state != State.REALIGNING) {
      m_sync.stop();
      m_state = State.REST;
      return;
    }

    // Realign first when either is true:
    //  - FAULT: the screws may be well apart, and the cause is unknown.
    //  - the screws are further apart than the follow tolerance, which would slow the move from
    //    its first step.
    boolean outOfLine = !m_sync.inLine(leftPos, rightPos);
    if (m_state == State.FAULT || outOfLine) {
      m_pendingDirection = direction;
      m_moveStartSeconds = nowSeconds;
      applySpeedCap();
      m_sync.startRealign(leftPos, rightPos, m_lastDirection, nowSeconds);
      m_state = State.REALIGNING;
      return;
    }
    if (m_state == State.REALIGNING) {
      // Finish lining up first, then go the newly requested way.
      m_pendingDirection = direction;
      return;
    }
    // Safety net only: the checks above already cover this. Getting here means the state is not
    // FAULT or REALIGNING (both returned above), and in any other state "already there" returned
    // at the first sensor check. Kept so that a future change to those checks cannot start a move
    // into a sensor that is already triggered.
    if (alreadyThere) {
      m_sync.stop();
      m_state = State.REST;
      return;
    }
    startSynced(direction, leftPos, rightPos, nowSeconds);
  }

  /**
   * Start a synced move in one direction, setting how far it may go.
   *
   * @param direction +1 extend, -1 retract
   * @param leftPos left screw encoder, rotations
   * @param rightPos right screw encoder, rotations
   * @param nowSeconds current time
   */
  private void startSynced(int direction, double leftPos, double rightPos, double nowSeconds) {
    m_lastDirection = direction;
    m_moveStartSeconds = nowSeconds;

    // How far in this move may go. Extends always use the full travel limits. A retract may go
    // the smaller of:
    //  - m_retractDistanceRot: a short retract asked for by the caller (infinity = to S1);
    //  - m_unhomedStepRot, while not homed: the encoders' 0 is a guess, so only one short step.
    // Both measured from the screw that is further out (the start point ScrewSync uses for a retract).
    m_sync.resetTravelLimits();
    m_shortRetract = false;
    if (direction < 0) {
      double distance = m_homed ? m_retractDistanceRot : Math.min(m_unhomedStepRot, m_retractDistanceRot);
      double stopAt = Math.max(leftPos, rightPos) - distance;

      // Which limit applies, in priority order:
      //   1. Not homed: always the step, even below the normal travel limit. The positions are only
      //      a guess (0 at power-up), so the normal limit means nothing yet; S1 ends the walk-in.
      //   2. Homed, stopping short of the normal limit: the short retract, which ends at REST
      //      without a missed-sensor warning.
      //   3. Homed, the distance reaches past the normal limit: keep the normal limit (S1 stops it).
      if (!m_homed) {
        m_sync.setTravelLimits(stopAt, m_sync.maxTarget());
      } else if (stopAt > m_sync.minTarget()) {
        m_sync.setTravelLimits(stopAt, m_sync.maxTarget());
        m_shortRetract = true;
      }
    }
    applySpeedCap();
    m_sync.startSynced(leftPos, rightPos, direction, nowSeconds);
    m_state = direction > 0 ? State.EXTENDING : State.RETRACTING;
  }

  /**
   * Before homing the encoders' 0 is a guess, so the soft landing cannot know where the ends are:
   * cap every move at the landing speed instead. Once homed there is no overall cap.
   */
  private void applySpeedCap() {
    m_sync.setSpeedCap(m_homed ? Double.POSITIVE_INFINITY : m_approachRps);
  }
}
