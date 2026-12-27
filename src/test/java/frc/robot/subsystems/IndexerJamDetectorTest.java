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

  // 25% stall threshold, 0.15 s to count as a jam, 0.5 s grace, 0.5 s reverse, 3 jams in 5 s.
  final IndexerJamDetector m_detector =
      new IndexerJamDetector(new IndexerJamDetector.Config(0.25, 0.15, 0.5, 0.5, 3, 5.0));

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
  void stallAfterTheGracePeriodReversesThenFeedsAgain() {
    feedFor(1.0, kTarget);

    // Stalls: a jam is called jamSeconds after the first stalled loop (so up to two loops more
    // than 0.15 s from the start of the stall), and the indexer reverses.
    double toJam = feedUntil(Output.REVERSE, 0.0, 1.0);
    assertEquals(0.15, toJam, 2 * kDt + 1e-9);
    assertEquals(1, m_detector.totalJams());

    // Backward for about unjamSeconds, then forward again.
    double reversing = feedUntil(Output.FORWARD, -kTarget, 2.0);
    assertEquals(0.5, reversing, 0.03);
    assertEquals(Mode.FEEDING, m_detector.mode());
  }

  @Test
  void aRestartGetsAFreshGracePeriod() {
    feedFor(1.0, kTarget);
    feedUntil(Output.REVERSE, 0.0, 1.0);
    feedUntil(Output.FORWARD, -kTarget, 2.0);

    // Still slow right after restarting forward: not a new jam until the grace period is over.
    assertEquals(Output.FORWARD, feedFor(0.46, 0.0));
    assertEquals(1, m_detector.totalJams());
  }

  @Test
  void threeJamsInsideTheWindowGiveUpUntilReleased() {
    feedFor(1.0, kTarget);
    for (int jam = 1; jam <= 2; jam++) {
      feedUntil(Output.REVERSE, 0.0, 2.0);
      feedUntil(Output.FORWARD, -kTarget, 2.0);
    }
    // The third jam (about 2.6 s after the first) gives up instead of reversing.
    double toStop = feedUntil(Output.STOP, 0.0, 2.0);
    assertTrue(toStop < 1.0, "should give up on the third jam");
    assertEquals(Mode.GAVE_UP, m_detector.mode());
    assertEquals(Output.STOP, feedFor(2.0, kTarget));

    // Releasing the feed resets it; the next feed starts fresh.
    m_now += kDt;
    assertEquals(Output.STOP, m_detector.update(false, 0.0, kTarget, m_now));
    assertEquals(Output.FORWARD, feedFor(1.0, kTarget));
    assertEquals(Mode.FEEDING, m_detector.mode());
  }

  @Test
  void jamsFarApartNeverGiveUp() {
    feedFor(1.0, kTarget);
    for (int jam = 1; jam <= 4; jam++) {
      feedUntil(Output.REVERSE, 0.0, 2.0);
      feedUntil(Output.FORWARD, -kTarget, 2.0);
      feedFor(6.0, kTarget);  // Runs cleanly longer than the 5 s window before the next jam.
    }
    assertEquals(4, m_detector.totalJams());
    assertEquals(Mode.FEEDING, m_detector.mode());
  }

  @Test
  void noFeedMeansStop() {
    m_now += kDt;
    assertEquals(Output.STOP, m_detector.update(false, 0.0, kTarget, m_now));
    assertEquals(Mode.IDLE, m_detector.mode());
  }
}
