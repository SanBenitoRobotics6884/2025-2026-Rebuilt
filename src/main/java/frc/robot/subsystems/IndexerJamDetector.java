// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.ArrayDeque;

/**
 * Spots an indexer jam and clears it by running the indexer (and the storage rollers) backward.
 *
 * <p>A jam looks like this: the indexer is told to feed, but it barely turns (the motor stalls
 * and squeals). Reversing it usually frees the fuel; a stubborn jam needs a longer reverse. So each
 * jam close after another gets a longer reverse: the first unjamSeconds, the second twice that, the
 * third three times, and so on up to maxJams. One more jam after that means reversing is not
 * clearing it, so the indexer stops until the feed is released.
 *
 * <p>Which jams count as "close together": jams inside the last windowSeconds, and only since the
 * indexer last fed cleanly (no jam) for resetSeconds. Releasing the feed does not reset the count,
 * so pulling the trigger again after a jam carries on where it left off.
 *
 * <p>This class decides, every robot loop, whether the indexer should go forward, backward or stop.
 * It has no hardware in it, so it can be unit tested; {@link OuttakeSubsystem} feeds it the
 * measured speed and applies the answer to the motor, and the storage rollers follow its mode.
 *
 * <p>The rules, checked in this order each loop:
 *
 * <ol>
 *   <li>No feed requested: stop. After a give-up, also forget the jams, so the next feed starts fresh.
 *   <li>Gave up: stay stopped until the feed is released.
 *   <li>Unjamming: run backward until this jam's reverse time is up, then feed forward again.
 *   <li>Feeding: during the grace period after a start (or restart), just feed; the indexer is
 *       still speeding up. After that, if it stays slower than speedFraction of its target for
 *       jamSeconds, that is a jam: reverse for (number of jams counted) x unjamSeconds, or give up
 *       if that number is more than maxJams. resetSeconds of feeding with no jam forgets the jams.
 * </ol>
 */
public class IndexerJamDetector {
  /** What the indexer motor should do this loop. */
  public enum Output {
    STOP,  // Not feeding, or gave up.
    FORWARD,  // Feeding.
    REVERSE  // Clearing a jam.
  }

  /** Where the detector is in its cycle. */
  public enum Mode {
    IDLE,  // No feed requested.
    FEEDING,  // Running forward and watching for a jam.
    UNJAMMING,  // Running backward to clear a jam.
    GAVE_UP  // Jammed again after maxJams reverses; stopped until the feed is released.
  }

  /**
   * The tuning numbers (from Constants.Outtake).
   *
   * @param speedFraction slower than this fraction of the target speed counts as stalled (0 to 1)
   * @param jamSeconds how long it must stay stalled before it counts as a jam
   * @param graceSeconds after every start or restart, how long to wait before watching for a jam
   * @param unjamSeconds the first reverse; the n-th jam in a row reverses n times this long
   * @param maxJams how many reverses to try before giving up (the next jam gives up)
   * @param windowSeconds jams older than this no longer count
   * @param resetSeconds this long feeding with no jam forgets the jams counted so far
   */
  public record Config(
      double speedFraction,
      double jamSeconds,
      double graceSeconds,
      double unjamSeconds,
      int maxJams,
      double windowSeconds,
      double resetSeconds) {}

  private final Config m_config;  // The tuning numbers this instance was built with.

  private Mode m_mode = Mode.IDLE;  // What the detector is doing now. See Mode.
  private double m_phaseStart;  // When the current FEEDING or UNJAMMING phase started, in seconds.
  private double m_unjamDuration;  // How long the current reverse lasts, in seconds.
  private double m_slowSince = Double.NaN;  // When the indexer was first seen stalled; NaN while it is turning.
  private double m_lastUpdate = Double.NaN;  // Time of the previous update(), in seconds; NaN before the first.
  private double m_cleanFeedSeconds;  // Time spent FEEDING since the last jam, in seconds. resetSeconds forgets the jams.
  private final ArrayDeque<Double> m_recentJams = new ArrayDeque<>();  // Times of the jams counted now, oldest first.
  private int m_totalJams;  // Every jam since the robot code started, for the dashboard.
  private boolean m_justGaveUp;  // True for the one update() that gave up, so the caller can warn once.

  /** Starts IDLE. */
  public IndexerJamDetector(Config config) {
    m_config = config;
  }

  /**
   * Decide what the indexer should do this loop.
   *
   * @param feedRequested true while something (trigger, B, an auto) wants the indexer feeding
   * @param measuredRps the indexer's measured speed, rotations per second, positive = feeding
   * @param targetRps the feed speed it was told to run at, rotations per second (positive)
   * @param now the current time, in seconds
   * @return forward, reverse or stop
   */
  public Output update(boolean feedRequested, double measuredRps, double targetRps, double now) {
    m_justGaveUp = false;

    // Seconds since the last update, for the clean-feeding time; 0 on the first call.
    double dt = Double.isNaN(m_lastUpdate) ? 0 : Math.max(0, now - m_lastUpdate);
    m_lastUpdate = now;

    // Jams older than the window no longer count.
    while (!m_recentJams.isEmpty() && now - m_recentJams.peekFirst() > m_config.windowSeconds()) {
      m_recentJams.removeFirst();
    }

    // 1. No feed: stop. A give-up is forgotten here, so the next feed starts fresh; otherwise the
    //    jams still count, so re-pulling the trigger keeps escalating.
    if (!feedRequested) {
      if (m_mode == Mode.GAVE_UP) {
        m_recentJams.clear();
        m_cleanFeedSeconds = 0;
      }
      m_mode = Mode.IDLE;
      m_slowSince = Double.NaN;
      return Output.STOP;
    }

    // A new feed starts in FEEDING, with a fresh grace period.
    if (m_mode == Mode.IDLE) {
      startFeeding(now);
    }

    // 2. Gave up: stay stopped until the feed is released (rule 1 resets it).
    if (m_mode == Mode.GAVE_UP) {
      return Output.STOP;
    }

    // 3. Unjamming: backward until this jam's reverse time is up, then forward again.
    if (m_mode == Mode.UNJAMMING) {
      if (now - m_phaseStart < m_unjamDuration) {
        return Output.REVERSE;
      }
      startFeeding(now);
      return Output.FORWARD;
    }

    // 4. Feeding. Long enough without a jam forgets the jams counted so far.
    m_cleanFeedSeconds += dt;
    if (m_cleanFeedSeconds >= m_config.resetSeconds()) {
      m_recentJams.clear();
    }

    // During the grace period the indexer is still speeding up, so do not judge it.
    if (now - m_phaseStart < m_config.graceSeconds()) {
      m_slowSince = Double.NaN;
      return Output.FORWARD;
    }

    // Stalled means turning slower than speedFraction of the target (or backward).
    boolean stalled = measuredRps < m_config.speedFraction() * targetRps;
    if (!stalled) {
      m_slowSince = Double.NaN;
      return Output.FORWARD;
    }
    if (Double.isNaN(m_slowSince)) {
      m_slowSince = now;
    }
    if (now - m_slowSince < m_config.jamSeconds()) {
      return Output.FORWARD;
    }

    // It is a jam. Count it; the n-th jam in a row reverses n x unjamSeconds, and one more than
    // maxJams gives up.
    m_totalJams++;
    m_recentJams.addLast(now);
    m_cleanFeedSeconds = 0;
    int jamNumber = m_recentJams.size();
    if (jamNumber > m_config.maxJams()) {
      m_mode = Mode.GAVE_UP;
      m_justGaveUp = true;
      return Output.STOP;
    }
    m_mode = Mode.UNJAMMING;
    m_phaseStart = now;
    m_unjamDuration = jamNumber * m_config.unjamSeconds();
    m_slowSince = Double.NaN;
    return Output.REVERSE;
  }

  /** What the detector is doing now. */
  public Mode mode() {
    return m_mode;
  }

  /** How many jams count toward the next reverse's length right now (0 after a clean reset). */
  public int jamLevel() {
    return m_recentJams.size();
  }

  /** How long the current (or last) reverse lasts, in seconds. */
  public double unjamDuration() {
    return m_unjamDuration;
  }

  /** Every jam seen since the robot code started. */
  public int totalJams() {
    return m_totalJams;
  }

  /** True only for the update() that gave up, so the caller can report it once. */
  public boolean justGaveUp() {
    return m_justGaveUp;
  }

  /** Begin (or resume) feeding forward, with a fresh grace period. */
  private void startFeeding(double now) {
    m_mode = Mode.FEEDING;
    m_phaseStart = now;
    m_slowSince = Double.NaN;
  }
}
