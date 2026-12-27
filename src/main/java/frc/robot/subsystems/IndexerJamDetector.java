// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.ArrayDeque;

/**
 * Spots an indexer jam and clears it by running the indexer backward for a moment.
 *
 * <p>A jam looks like this: the indexer is told to feed, but it barely turns (the motor stalls
 * and squeals). Reversing it briefly almost always frees the fuel. This class decides, every
 * robot loop, whether the indexer should go forward, backward or stop. It has no hardware in it,
 * so it can be unit tested; {@link OuttakeSubsystem} feeds it the measured speed and applies the
 * answer to the motor.
 *
 * <p>The rules, checked in this order each loop:
 *
 * <ol>
 *   <li>No feed requested: stop, and forget any earlier jams.
 *   <li>Gave up (too many jams close together): stay stopped until the feed is released.
 *   <li>Unjamming: run backward until the unjam time is up, then feed forward again.
 *   <li>Feeding: during the grace period after a start (or restart), just feed; the indexer is
 *       still speeding up. After that, if it stays slower than speedFraction of its target for
 *       jamSeconds, that is a jam: start unjamming, or give up if it is the maxJams-th jam inside
 *       windowSeconds.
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
    GAVE_UP  // Jammed maxJams times inside windowSeconds; stopped until the feed is released.
  }

  /**
   * The tuning numbers (from Constants.Outtake).
   *
   * @param speedFraction slower than this fraction of the target speed counts as stalled (0 to 1)
   * @param jamSeconds how long it must stay stalled before it counts as a jam
   * @param graceSeconds after every start or restart, how long to wait before watching for a jam
   * @param unjamSeconds how long to run backward to clear a jam
   * @param maxJams this many jams inside windowSeconds means give up
   * @param windowSeconds the time window for maxJams
   */
  public record Config(
      double speedFraction,
      double jamSeconds,
      double graceSeconds,
      double unjamSeconds,
      int maxJams,
      double windowSeconds) {}

  private final Config m_config;  // The tuning numbers this instance was built with.

  private Mode m_mode = Mode.IDLE;  // What the detector is doing now. See Mode.
  private double m_phaseStart;  // When the current FEEDING or UNJAMMING phase started, in seconds.
  private double m_slowSince = Double.NaN;  // When the indexer was first seen stalled; NaN while it is turning.
  private final ArrayDeque<Double> m_recentJams = new ArrayDeque<>();  // Times of jams inside the last windowSeconds.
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

    // 1. No feed: stop and start fresh next time.
    if (!feedRequested) {
      m_mode = Mode.IDLE;
      m_slowSince = Double.NaN;
      m_recentJams.clear();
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

    // 3. Unjamming: backward until the time is up, then forward again with a fresh grace period.
    if (m_mode == Mode.UNJAMMING) {
      if (now - m_phaseStart < m_config.unjamSeconds()) {
        return Output.REVERSE;
      }
      startFeeding(now);
      return Output.FORWARD;
    }

    // 4. Feeding. During the grace period the indexer is still speeding up, so do not judge it.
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

    // It is a jam. Count it, dropping jams older than the window.
    m_totalJams++;
    m_recentJams.addLast(now);
    while (!m_recentJams.isEmpty() && now - m_recentJams.peekFirst() > m_config.windowSeconds()) {
      m_recentJams.removeFirst();
    }
    if (m_recentJams.size() >= m_config.maxJams()) {
      m_mode = Mode.GAVE_UP;
      m_justGaveUp = true;
      return Output.STOP;
    }
    m_mode = Mode.UNJAMMING;
    m_phaseStart = now;
    m_slowSince = Double.NaN;
    return Output.REVERSE;
  }

  /** What the detector is doing now. */
  public Mode mode() {
    return m_mode;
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
