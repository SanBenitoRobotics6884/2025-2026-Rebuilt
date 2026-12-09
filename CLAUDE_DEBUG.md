# Intake bring-up debug notes (handoff)

Written 2026-12-09 to hand off an intake debugging session to a new Claude session.
State is as of the last robot test on 2026-12-04, unless noted.

## Context

- Repo: `SanBenitoRobotics6884/2025-2026-Rebuilt`, branch **`quadecnm/intake_sensors_test`**.
  This is FRC team 6884 work, done on personal accounts only (keep it off work machines and
  work resources).
- Robot code is built and deployed from a team Windows laptop (WPILib 2026, Phoenix 6
  26.3.1.0 firmware, Phoenix Tuner X 2026.4.2.0). Edits get to that laptop by pushing to
  this branch and running `git pull` there.
- Status: the CANdi limit sensors are fixed. **The open problem is that the right screw
  motor (TalonFX 30) won't turn.** See "Open problem".

## Intake hardware and code, in brief

| Part | ID / value | Notes |
|---|---|---|
| Left screw Kraken (TalonFX) | CAN **20**, rio bus | `kLeftScrewInverted = CounterClockwise_Positive` |
| Right screw Kraken (TalonFX) | CAN **30**, rio bus, named "Liner screw FR" in Tuner | `kRightScrewAlignment = Opposed`, so the code sets Clockwise_Positive |
| CANdi | CAN **11** | S1 = fully retracted, S2 = fully extended |
| Screw gains | kP 2.0 V/rot, kV 0.12 V/rps | Position control in `IntakeSubsystem.configureScrew` |
| Current limits | stator 40 A, supply 30 A | |
| Travel | 11.75 in between sensors, 0.2 in lead, direct drive, so 58.75 motor rot | Soft limit is 0.5 rot past that |
| Speed | 15 rps | About 4 s end to end |

Files: `subsystems/IntakeSubsystem.java` (hardware, dashboard, 10 ms `syncLoop`),
`subsystems/ExtensionStateMachine.java` (REST / EXTENDING / RETRACTING / REALIGNING / FAULT),
`subsystems/ScrewSync.java` (moves both targets in lock-step and checks the result),
`subsystems/IntakeSim.java`, constants in `Constants/Constants.java` (`Constants.Intake`).

Controls: D-pad **down = extend**, D-pad **up = retract**. If a second controller is plugged
in when the code starts, mechanism controls move to the operator controller (port 1).

How a move works: every 10 ms `ScrewSync` advances one shared target, but only once both
screws are within 0.25 rot (`kFollowToleranceRot`) of it. It stops both motors and latches
FAULT on any of:
- `SCREWS_APART`: more than 1.0 rot apart
- `LEFT_OFF_TARGET` / `RIGHT_OFF_TARGET`: more than 1.5 rot from target
- `NO_PROGRESS`: the target hasn't advanced for 0.5 s

Each check is debounced 30 ms. Nothing moves while `SensorsOK` is false (any of the
4 CAN reads failing). Extend is refused until homed on S1. Encoders are zeroed at code
start if S1 is closed.

## What happened, in order

1. **Build failed on Windows with "Cannot snapshot ...Telemetry.java: not a regular file".**
   The repo was in `C:\Users\dsr68\Documents\...`, which OneDrive syncs. Attributes 0x80420
   included ReparsePoint, so Gradle refused the file. Fixed by cloning to `C:\code\2025-2026-Rebuilt`.
   **Never build from a OneDrive folder.**
2. **Deploy couldn't find the roboRIO** in the same run, because the laptop wasn't properly
   connected. Resolved once it was.
3. **D-pad did nothing.** Tuner showed the sensors drive High when triggered and Low otherwise.
   The CANdi was left at CTRE's default `CloseWhenNotFloating`, which also counts Low as
   closed, so both limits always read triggered. **Fixed in `bed0f8b` (pushed):** the CANdi
   now uses `CloseWhenHigh` for S1 and S2 (`kS1CloseState` / `kS2CloseState`), the sim
   matches, and the dashboard shows raw `Intake/S1Pin` and `Intake/S2Pin`.
   Confirmed on the robot: retracted gives S1 High / `RetractedLimit` true; extended gives
   S2 High / `ExtendedLimit` true.
4. **`SensorsOK` was false** because one screw motor had no power (`LeftPos` stuck at
   exactly 0.000000). Fixed by the team, after which `SensorsOK` went true and `LeftPos`
   read live.
5. **The screw motors are currently NOT coupled to the screws.** They spin free, so S1/S2
   don't change during a move. With motors free, D-pad down should spin both out about
   59 rot and stop at the soft limit with a warning; D-pad up then does nothing, because
   S1 still reads closed. **Restart robot code between tries** so the encoders re-zero.
6. **Motors "jump, whine and stop".** Dashboard on a fresh try (synced extend):
   - Left: pos 0.508, target 0.556. Following.
   - Right: pos 0.055, target 0.556. Barely moved.
   - Result: `NO_PROGRESS` → FAULT.

   An earlier try showed the same thing during a re-align: left exactly on target, right
   about 0.5 rot off.

## Open problem: right screw TalonFX 30 doesn't turn

Already checked:
- TalonFX 30 config in Tuner matches the code: kP 2, kV 0.12, Clockwise_Positive, Brake.
  So the config was applied, and a missing config isn't the cause.
- Inversion can't cause this. A reversed motor still tracks its own target, because the
  encoder flips with it.
- TalonFX 30 sticky faults: **Bridge Brownout, Stator Current Limit, Supply Current Limit**.
  None were active when read. These were read before faults were cleared, so they may
  include the earlier power trouble.

Interpretation: the right motor is commanded (about 1 V from 0.5 rot of error × kP 2), draws
current up to the 40 A stator limit, and doesn't rotate. A stalled Kraken reaches 40 A at
about 1 V. That points to hardware: something holding the shaft (coupling, collar, rubbing),
a bad power connection (the brownout), or a bad motor.

Next steps, which hadn't been done yet:
1. In Tuner, **Clear Faults** on TalonFX 30, restart robot code, press D-pad down once,
   then **Refresh** Self Test.
   - Brownout returns: fix the power path (crimps/connector at the motor, breaker, wire gauge).
   - Only Stator Current Limit returns: the shaft is held.
2. With the robot disabled, turn the right shaft by hand and compare it with the left.
3. Tuner Control tab, Voltage Out about ±1.5 V, on TalonFX 30 and then 20 for comparison.
   Restart robot code first and don't touch the controller, since the code sends neutral to
   these motors every 10 ms. The robot must be enabled.
4. If the motor is bad: swap in a spare. Set CAN ID 30; the code applies the rest at startup.

Before coupling the motors to the screws:
- Verify each motor turns the outward direction on D-pad down. Fix with `kLeftScrewInverted`
  or `kRightScrewAlignment`.
- Put the intake fully retracted and square, and restart robot code so both encoders start
  at 0 on S1.

## Not pushed: diagnostic dashboard entries

There is a commit that was written but not approved to push. It only adds dashboard entries
and doesn't change behavior. It hasn't been compiled. To use it, add these lines in
`IntakeSubsystem.periodic()` right after the `Intake/S2Pin` line:

```java
    // Why SensorsOK is false: each read's last status ("OK", or e.g. "RxTimeout" when that
    // device is not answering on CAN).
    SmartDashboard.putString(
        "Intake/Status/LeftScrew" + kLeftScrewId, m_leftPosSignal.getStatus().toString());
    SmartDashboard.putString(
        "Intake/Status/RightScrew" + kRightScrewId, m_rightPosSignal.getStatus().toString());
    SmartDashboard.putString(
        "Intake/Status/CandiS1", m_retractedSignal.getStatus().toString());
    SmartDashboard.putString(
        "Intake/Status/CandiS2", m_extendedSignal.getStatus().toString());
```

## Useful how-tos for the team laptop (Windows)

- **Dashboard:** in WPILib VS Code, Ctrl+Shift+P → `WPILib: Start Tool` → Glass. In Glass,
  set NetworkTables Settings → Client (NT4), team 6884, then open NetworkTables →
  SmartDashboard → Intake.
- **Intake dashboard keys:** `SensorsOK`, `Homed`, `State`, `Fault`, `RetractedLimit`,
  `ExtendedLimit`, `S1Pin`, `S2Pin`, `LeftPos` / `RightPos`, `LeftTarget` / `RightTarget`,
  `Apart`, `ExtendedPercent`, `RollerAllowed`.
- **Driver Station messages tab:** fault lines start with "Intake screws stopped" and give
  both positions and targets.
- **Updating code:** `cd C:\code\2025-2026-Rebuilt` then `git pull`, then build, then deploy
  from WPILib VS Code.
- The cloud session couldn't run Gradle (downloads blocked). `bed0f8b` is known to compile
  because it was deployed and ran on 12/04 (the dashboard showed the new `S1Pin`/`S2Pin` keys).
