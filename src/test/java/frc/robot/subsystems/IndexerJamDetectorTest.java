// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.subsystems.IndexerJamDetector.Mode;
import frc.robot.subsystems.IndexerJamDetector.Output;
import org.junit.jupiter.api.Test;

/** Checks the jam rules with a made-up indexer speed. Target 50 rot/s, so stalled is below 12.5. */
class IndexerJamDetectorTest {
  static final double kDt = 0.02;  // One robot loop, in seconds.
  static final double kTarget = 50.0;  // Feed speed, rotations per second.
  static final double kLoop = 2 * kDt + 1e-9;  // Timing tolerance: up to two loops.

  // 25% stall threshold, 0.15 s to count as a jam, 0.5 s grace, 1 s first reverse (2 s, 3 s after),
  // 3 reverses before giving up, jams count for 10 s, 5 s of clean feeding forgets them.
  final IndexerJamDetector m_detector =
      new IndexerJamDetector(new IndexerJamDetector.Config(0.25, 0.15, 0.5, 1.0, 3, 10.0, 5.0));

  double m_now;

  /** Runs for {@code seconds} at {@code measuredRps} with a feed requested; returns the last output. */
  Output feedFor(double seconds, double measuredRps) {
    Output out = Output.STOP;
    for (int i = 0; i < Math.round(seconds / kDt); i++) {
      m_now += kDt;
      out = m_detector.update(true, measuredRps, kTarget, m_now);
    }
    return out;
  }

  /** Runs until the output is {@code wanted} (or {@code limit} seconds); returns the seconds it took. */
  double feedUntil(Output wanted, double measuredRps, double limit) {
    double start = m_now;
    while (m_now - start < limit) {
      m_now += kDt;
      if (m_detector.update(true, measuredRps, kTarget, m_now) == wanted) {
        break;
      }
    }
    return m_now - start;
  }

  /** Stalls until a jam is called, then reverses until it feeds forward; returns the reverse time. */
  double jamAndReverse() {
    feedUntil(Output.REVERSE, 0.0, 3.0);
    return feedUntil(Output.FORWARD, -kTarget, 5.0);
  }

  /** Releases the feed for one loop. */
  void release() {
    m_now += kDt;
    assertEquals(Output.STOP, m_detector.update(false, 0.0, kTarget, m_now));
  }

  @Test
  void feedsForwardWhileTheIndexerTurns() {
    assertEquals(Output.FORWARD, feedFor(3.0, kTarget));
    assertEquals(0, m_detector.totalJams());
  }

  @Test
  void slowStartInsideTheGracePeriodIsNotAJam() {
    assertEquals(Output.FORWARD, feedFor(0.46, 0.0));
    assertEquals(Mode.FEEDING, m_detector.mode());
  }

  @Test
  void aStallIsCalledAJamAfterJamSeconds() {
    feedFor(1.0, kTarget);

    // Called jamSeconds after the first stalled loop (so up to two loops more than 0.15 s).
    double toJam = feedUntil(Output.REVERSE, 0.0, 1.0);
    assertEquals(0.15, toJam, kLoop);
    assertEquals(1, m_detector.totalJams());
  }

  @Test
  void eachJamInARowReversesLonger() {
    feedFor(1.0, kTarget);
    assertEquals(1.0, jamAndReverse(), kLoop);
    assertEquals(2.0, jamAndReverse(), kLoop);
    assertEquals(3.0, jamAndReverse(), kLoop);
    assertEquals(3, m_detector.jamLevel());
  }

  @Test
  void aJamAfterTheLastReverseGivesUpUntilReleased() {
    feedFor(1.0, kTarget);
    jamAndReverse();
    jamAndReverse();
    jamAndReverse();

    // The fourth jam: three reverses did not clear it, so stop instead of reversing again.
    double toStop = feedUntil(Output.STOP, 0.0, 2.0);
    assertTrue(toStop < 1.0, "should give up on the fourth jam");
    assertEquals(Mode.GAVE_UP, m_detector.mode());
    assertEquals(Output.STOP, feedFor(2.0, kTarget));

    // Releasing the feed after a give-up starts fresh: the next jam reverses 1 s again.
    release();
    assertEquals(Output.FORWARD, feedFor(1.0, kTarget));
    assertEquals(1.0, jamAndReverse(), kLoop);
  }

  @Test
  void fiveSecondsOfCleanFeedingResetsTheReverseLength() {
    feedFor(1.0, kTarget);
    assertEquals(1.0, jamAndReverse(), kLoop);
    assertEquals(2.0, jamAndReverse(), kLoop);

    // Feeds cleanly for longer than resetSeconds: the next jam starts over at 1 s.
    feedFor(5.5, kTarget);
    assertEquals(0, m_detector.jamLevel());
    assertEquals(1.0, jamAndReverse(), kLoop);
  }

  @Test
  void jamsOlderThanTheWindowStopCounting() {
    feedFor(1.0, kTarget);
    assertEquals(1.0, jamAndReverse(), kLoop);

    // Released for longer than the 10 s window (no clean feeding, so only the window can reset it).
    for (int i = 0; i < Math.round(10.5 / kDt); i++) {
      release();
    }
    feedFor(1.0, kTarget);
    assertEquals(1.0, jamAndReverse(), kLoop);
  }

  @Test
  void releasingTheFeedKeepsEscalating() {
    feedFor(1.0, kTarget);
    assertEquals(1.0, jamAndReverse(), kLoop);

    // Let go and pull again a moment later: still the same jam, so the next reverse is longer.
    release();
    feedFor(0.6, kTarget);
    assertEquals(2.0, jamAndReverse(), kLoop);
  }

  @Test
  void noFeedMeansStop() {
    release();
    assertEquals(Mode.IDLE, m_detector.mode());
  }
}
