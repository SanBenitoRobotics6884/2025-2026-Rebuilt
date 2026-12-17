# Intake bring-up debug notes (handoff)

Handoff notes for the next Claude session working on the intake. First written 2026-12-09,
rewritten 2026-12-12 after a full day of robot testing.

## Context

- Repo: `SanBenitoRobotics6884/2025-2026-Rebuilt`, branch **`quadecnm/intake_sensors_test`**.
  This is FRC team 6884 work, done on personal accounts only (keep it off work machines and
  work resources).
- WPILib 2026, Phoenix 6 26.3 (library 26.3.0, firmware 26.3.1.0), Phoenix Tuner X 2026.4.2.0.
- **Status: the intake works.** Extend and retract each take 3.9 s (full speed), run smoothly
  with the two screws within about 0.2 rot of each other, and home correctly from S1, from
  S2, and from in between. See "Open items" for what is left.

## How we work (important)

- **Develop, build and deploy from the Mac.** The district locks down Windows laptops, so
  Claude can't be used there. `JAVA_HOME=~/wpilib/2026/jdk ./gradlew deploy --offline` works
  from the Mac, or `WPILib: Deploy Robot Code` in VS Code.
- **Run the Driver Station on the Windows laptop**, with a wired Xbox controller in USB slot 0.
  Both laptops sit on the robot network at once. Don't deploy from Windows: it would put its
  own, possibly older, copy on the robot. `git pull` there before anyone does.
- **Don't use Open DS (`~/frc/ds/open-ds-v0.3.1.jar`) to drive.** Found the hard way:
  - It has no D-pad (POV) support at all, on any platform.
  - It E-stops the robot on Space from anywhere on the Mac (global hook, keycode 57), and with
    a Bluetooth controller connected it E-stopped at random. `--disable-hotkeys` stops that
    but also stopped the controller working.
  - With it plus the Bluetooth controller, the robot's main loop ran 140-550 ms instead of
    20 ms (slow in `buttons.run()` and the drive command, both of which read the controller).
    With the Windows DS the overruns stopped.
- After an E-stop, the roboRIO must be rebooted before it can be enabled again.
- Robot code picks up controllers only at startup: Driver Station → Diagnostics → **Restart
  Robot Code** after plugging one in.

## Debugging from the Mac

- **Robot console log** (same messages as the DS Messages tab):
  `ssh lvuser@10.68.84.2 'tail -n 200 /var/local/natinst/log/FRC_UserProgram.log'`
  (blank password; add `-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null`). The
  NI login banner prints on stdout, so filter it out.
- **Run recordings:** `Robot()` starts `DataLogManager`, so every run is saved to
  `/home/lvuser/logs/FRC_*.wpilog` with all `NT:/SmartDashboard/...` values and DS state
  (enable, E-stop, joysticks). A new file starts each time robot code starts. Download with
  `scp -O ...` (plain `scp` failed against the roboRIO). The .wpilog format is simple to parse
  in Python; a small reader was enough to get per-move duration, gap and lag.
- zsh doesn't word-split `$VAR`, so put ssh options inline, not in a variable.
- **Glass** is at `~/wpilib/2026/tools/Glass.app`: NetworkTables Settings → Client (NT4),
  team 6884; then NetworkTables → SmartDashboard → Intake. macOS may need Glass and Tuner X
  allowed under Privacy & Security → Local Network.

## Intake hardware and code

| Part | ID / value | Notes |
|---|---|---|
| "Left" screw Kraken (TalonFX) | CAN **20**, physically the **front-right** screw ("Linear Screw FR" in Tuner) | `kLeftScrewInverted = Clockwise_Positive` |
| "Right" screw Kraken (TalonFX) | CAN **30**, physically the **front-left** screw ("Linear Screw FL" in Tuner) | `kRightScrewAlignment = Aligned`, so also Clockwise_Positive |
| CANdi | CAN **11** | S1 = fully retracted, S2 = fully extended, both `CloseWhenHigh` |
| Screw gains | kP 2.0 V/rot, kV 0.12 V/rps | Position control in `IntakeSubsystem.configureScrew` |
| Screw signals | position and velocity at 250 Hz (`kScrewSignalHz`) | Latency-compensated in `readSensors` |
| Travel | 58.75 motor rot designed; S2 actually triggers at about 58.0 | Soft limit is 0.5 rot past each end |
| Speed | 15 rps, 3.9 s end to end | `kSyncSpeedRps` |

"Left" and "right" in the intake code, including the `Intake/Left*` and `Intake/Right*` dashboard
keys, are the code's names only: left = motor 20 (front-right), right = motor 30 (front-left).

Files: `subsystems/IntakeSubsystem.java` (hardware, dashboard, 10 ms `syncLoop`),
`subsystems/ExtensionStateMachine.java` (REST / EXTENDING / RETRACTING / REALIGNING / FAULT),
`subsystems/ScrewSync.java` (moves both targets together and checks the result),
`subsystems/IntakeSim.java`, constants in `Constants/Constants.java` (`Constants.Intake`).
Tests in `src/test/.../subsystems/` cover the sync, the state machine and the roller gate.

Controls: D-pad **down = extend**, D-pad **up = retract** (operator controller on port 1 if two
controllers are connected at startup). Dashboard buttons under `SmartDashboard/Intake`:
**Extend**, **Retract**, **Stop**, and **Jog Out** / **Jog In**, which run both screws at a fixed
`kJogVolts` (1 V) until cancelled. Jog skips sync, faults and homing and stops only at the limit
sensor ahead; it's for checking directions and debugging.

How a move works now:
- `ScrewSync` moves one shared target every 10 ms. It runs at full speed while the screws are
  within 0.25 rot of each other, slowing to a stop at 0.5 rot apart. Trailing the target only
  slows it from 0.5 rot (`kTrackingFaultRot / 3`), stopping at 1.0.
- Faults (stop both, latch FAULT): `SCREWS_APART` > 1.0 rot, `LEFT/RIGHT_OFF_TARGET` > 1.5 rot,
  `NO_PROGRESS` (the target moved less than 0.25 rot in 0.5 s). Debounced 30 ms. 12 s timeout.
- Extend at S2 and retract at S1 are ignored outright (no realign), unless faulted.
- Homing at startup: on S1 → 0, homed. On S2 → both encoders set to `kTravelRotations`
  (58.75), homed, so one retract press brings it in (that's the usual state after a match).
  Both sensors closed, neither, or a sensor read failure → not homed: extend refused, each
  retract press walks in at most 7 rot (`kUnhomedRetractStepRot`) until S1 homes it.
- After a move the screws settle up to about 0.3 rot apart; the next move in the other
  direction realigns them first (about 0.02 s).

## What was found and fixed (2026-12-11 and 12)

1. **Right screw motor (30) wouldn't turn** (jumped and whined, `NO_PROGRESS`). Swapping CAN
   IDs showed the problem followed the motor. Its controller board had a bad motor driver; a
   board swapped in earlier had a bad CAN transceiver. Replaced with a spare motor. **Both bad
   boards should be marked so they don't go back into spares.**
2. **Left motor (20) turned the wrong way.** Fixed with `kLeftScrewInverted =
   Clockwise_Positive` and `kRightScrewAlignment = Aligned` (the right motor's direction is set
   relative to the left, so the left fix alone would have reversed it). The encoder flips with
   the motor, so check direction by watching the shaft, not the dashboard.
3. **Stop-and-go motion, 6-8 s moves.** Three causes, fixed in turn:
   - Open DS made the main loop 140-550 ms; `addPeriodic` runs on the same thread, so the
     10 ms sync stalled too (switching to the Windows DS fixed it).
   - The target only moved while both screws were within 0.25 rot of it, and dropped the
     velocity feedforward whenever it paused. Now it paces on the gap between the screws.
   - Encoders reported at 100 Hz, the same rate as the check, so some checks got a stale
     reading and the screws looked up to 0.5 rot apart. Now 250 Hz plus latency compensation.
4. **Extend at S2 moved a screw half a turn** (a realign ran before the sensor check). Fixed.
5. **After a match, retract took about 9 presses.** Fixed by homing from S2 at startup.

## Open items

- **Storage roller motor 40 ("Rollers Motor") doesn't turn**, from Tuner or from the code (B
  runs the indexer but not the rollers). It is on the CAN bus and blinks from Tuner. Nothing in
  the code limits it, and the code never applies a config to it, so whatever settings are saved
  on the motor apply. Next: watch its LEDs while holding B, run Self Test in Tuner, check its
  saved soft limits / limit switches / peak duty cycle (or factory-default it), and check it
  turns by hand.
- **Rollers with the indexer (committed 2026-12-13, not yet tested on the robot):** the
  right-trigger shot now runs the storage rollers while the indexer feeds, and X reverses them
  with the indexer. B and the autos already ran both. Deployed 2026-12-16; test once motor 40
  works.
- **B feeds independently of the shot, and the shot waits 1 s to stow (deployed 2026-12-17, not
  yet tested):** the shot needs the intake and outtake, so pulling the trigger used to cancel B
  and hold the indexer and rollers off until the shooter reached its RPM. Now B's own commands
  run only while the trigger is not held, and during a shot `ScoreHubCommand` feeds whenever B is
  held (`feedButton`); releasing the trigger with B held restarts B's feed. The shot now starts
  stowing the intake `kShotStowDelaySeconds` (1.0) after the trigger, so the shooter spins up
  first. Side effect: a ball can be fed (at RPM, or with B) before the intake starts moving in.
- **Button mapping issues (2026-12-13):** `Docs/Controls/button-map.md` lists them (A reverses
  only the intake roller, the intake roller can restart after a shot, roller buttons cancel each
  other, the operator controller is probably never used, misleading auto command names). Not
  fixed yet: wait until motor 40 works so the fixes can be checked on the robot.
- **Indexer (33):** coupler being installed; not yet run.
- **Spin direction** and the first floor drive (see the swerve alignment note below).
- **Lead screws whip and rattle when fully retracted**, because the free ends aren't supported.
  Mechanical fix (bearing or bushing at the free end). Could slow the last few rotations of a
  retract in code if needed.
- `addPeriodic` still shares the main thread (the `Robot.java` comment now says so, 2026-12-13).
  The sync runs 5 ms after the main loop's slots (`kSyncOffsetSeconds`), so the two never fall
  due together and always run in the same order; deployed 2026-12-16, not yet checked in a log. Fine while the main
  loop is fast; moving the sync to its own thread would make it independent of loop overruns.
- `DriverStation.silenceJoystickConnectionWarning(true)` was considered (the joystick
  "not available" warnings) but not added.
- kP is still 2.0. Motion is smooth now, so it hasn't been raised.

## Other fixes (2026-12-12)

- Swerve steer motors 1, 4, 6 and 8 logged `UsingProFeatureOnUnlicensedDevice` at every startup:
  `kSteerFeedbackType` was `FusedCANcoder`, which needs Pro. Now `RemoteCANcoder` (what the
  motors were already falling back to).
- Phoenix errors 1003 (`RxTimeout`) and 10021 (`CouldNotRetrieveV6Firmware`) in the Driver
  Station mean the code is talking to a CAN ID that isn't on the bus. Two causes found: the
  front-left steer motor (ID 2) was off the bus (hardware, fixed), and the indexer was 50 in the
  code but 33 on the bus (code now 33).
- The front-left Talons' names were swapped in Phoenix Tuner (fixed there). The code was right:
  FL drive = 2, steer = 1, which breaks the odd-drive / even-steer pattern of the other modules.
  `SWERVE-DEBUG.md` lists FL as drive 1, steer 2, which is out of date.
- **Swerve alignment (2026-12-12).** With all wheels straight and every bevel gear facing the
  same side, the recorded module angles (`NT:/DriveState/ModuleStates` in the .wpilog, a
  `SwerveModuleState[]` struct array: 16 bytes per module, speed then angle in radians, order
  FL, FR, BL, BR) were FL 0.0°, FR -81.9°, BL -0.2°, BR -180.2°. New offset = old offset -
  measured angle (in rotations): FR 0.134765 → 0.362304, BR 0.021240 → -0.478271. On blocks,
  both left wheels then ran backwards: `kInvertLeftSide` false → true. All four now run forward.
  On blocks the log then showed sideways left/right with all four wheels within 1° of their
  targets, and a clockwise spin with each wheel tangent to its corner (FL 315°, FR 225°, BL 45°,
  BR 135°). Still to confirm: which way the right stick was twisted for that spin. A left twist
  should turn the robot counterclockwise; if it turned clockwise, the turn sign in the drive
  command is backwards. Not yet driven on the floor.
- To list every device on the CAN bus from the Mac:
  `curl -s "http://10.68.84.2:1250/?action=getdevices"` (Phoenix diagnostic server, JSON).

## Vision camera (2026-12-17)

- **Hardware:** a Limelight 3 flashed with PhotonVision v2026.3.4 (same version as the vendordep).
  PhotonVision reports it as a Raspberry Pi with an OV5647 "Camera Module v1", which is what a
  Limelight 3 is inside. Address 10.68.84.3 (`photonvision.local`), static, team 6884. Web UI:
  `http://10.68.84.3:5800`.
- **Fixed:** the camera was named "Julio" in PhotonVision, but the code looks for
  `Camera_Module_v1` (`Constants.java`, `CAMERA_NAME`), so `Vision/Connected` stayed false and
  the robot got no results. Renamed in PhotonVision; PhotonVision now publishes under
  `/photonvision/Camera_Module_v1/` and `Vision/Status` reads "no targets" / "no new frames"
  instead of "disconnected". Not yet checked with a tag in view (`Vision/TagCount` > 0).
- Pipeline 0 ("New Pipeline") is an AprilTag pipeline, using PhotonVision's default field layout.
- **Checking it from the Mac:** the web UI is a single-page app, so curl can't read its settings.
  `curl http://10.68.84.3:5800/api/utils/photonvision-journalctl.txt` returns a zip of
  PhotonVision's own log (camera nickname, pipeline type, NT connection); open it with `bsdtar`.
  On the roboRIO, `grep -a -o "NT:/photonvision/[A-Za-z0-9_ ./-]*" <log>` lists the camera names
  PhotonVision is publishing.
- **Log size (fixed 2026-12-17):** DataLogManager records every NT topic. The .wpilog was growing
  about 53 KB/s (190 MB an hour). Measured per topic, about 85% was the swerve telemetry:
  `Telemetry.telemeterize()` runs on every odometry update (about 250 Hz) and published
  `DriveState/*` and `Pose/robotPose` each time. PhotonVision was only 9%. `telemeterize()` now
  publishes to NT at 50 Hz (`kPublishPeriodSeconds`) and still writes every update to the .hoot
  log through SignalLogger. Now about 18 KB/s (65 MB an hour): drive data and pose about 59%,
  PhotonVision 26%, the module Mechanism2d widgets about 12% (could be dropped).
- **Disk space is not a problem:** the roboRIO has 238 GB, 166 GB free. The .wpilogs total about
  0.5 GB; the 58 GB in `/home/lvuser/logs` is almost all CTRE .hoot logs (one folder per
  session, from `SignalLogger.start()` in `Telemetry`), including last season's match logs
  (`CAPIN_*`, `CASAC_*`, `cacg_*`, `sunshow_*`). Copy those off before any cleanup.
- **Finding the newest log:** if the Driver Station hasn't set the roboRIO's clock, the current
  log is named `FRC_TBD_*.wpilog` with the roboRIO's wrong date, so `ls -t` (and `find -newer`)
  do not find it. `ls -l /home/lvuser/logs/*.wpilog | grep TBD` does.

## Useful how-tos

- **Driver Station messages:** fault lines start with "Intake screws stopped" and give both
  positions and targets.
- **Intake dashboard keys:** `SensorsOK`, `Homed`, `State`, `Fault`, `RetractedLimit`,
  `ExtendedLimit`, `S1Pin`, `S2Pin`, `LeftPos` / `RightPos`, `LeftTarget` / `RightTarget`,
  `Apart`, `TargetRps` (15 = full speed), `ExtendedPercent`, `RollerAllowed`.
- **Never build from a OneDrive folder** on Windows: Gradle refuses the synced files. The
  Windows clone is at `C:\code\2025-2026-Rebuilt`.
- **Talon FX LEDs:** both blinking orange together = good CAN, robot disabled (normal).
  Alternating red = no CAN. Alternating red/orange = damaged hardware.
