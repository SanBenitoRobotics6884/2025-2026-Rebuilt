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

- **Storage roller motor 40 and the indexer (33) work (2026-12-17):** fixed and checked on the
  robot by the mentor. Motor 40 was a bad motor (it was on CAN and answered Blink in Tuner, but
  wouldn't turn) and was replaced. The indexer motor wasn't coupled to the indexing wheels;
  a shaft coupler was added. Nothing in the code was wrong for either.
- **Rollers with the indexer (committed 2026-12-13, not yet tested on the robot):** the
  right-trigger shot now runs the storage rollers while the indexer feeds, and X reverses them
  with the indexer. B and the autos already ran both. Deployed 2026-12-16; motor 40 now works,
  so this can be tested.
- **B feeds independently of the shot (2026-12-17):** B's own commands run only while the
  trigger is not held; during a shot `ScoreHubCommand` feeds whenever B is held (`feedButton`).
  B skips the speed check, so with fuel, hold it only once the shooter is at speed.
- **Shot intake pull-in (tuned 2026-12-18 from real shots):** the shot waits
  `kShotStowDelaySeconds` (4.5 s), then pulls the intake in `kShotRetractInches` (6.5 in) at
  `kShotRetractRps` (5.25 rot/s, about 6.2 s), and the screws stop there (or at S1). It compacts the fuel; it
  no longer stows fully. On release it goes back out to S2 at full speed if it was out. Autos use
  the same pull-in but with no delay.
- **Button mapping issues (2026-12-13):** `Docs/Controls/button-map.md` lists them (A reverses
  only the intake roller, the intake roller can restart after a shot, roller buttons cancel each
  other, the operator controller is probably never used, misleading auto command names). Not
  fixed yet; motor 40 works now (2026-12-17), so the fixes can be checked on the robot.
- **Autos faced the wrong way (fixed 2026-12-17, deployed, not yet run on the robot):** the
  shooter fires from the front and the intake is on the back, but every PathPlanner path was
  drawn the other way round, so every auto shot went toward our own wall and the collecting legs
  led with the front. This is why the autos weren't used last season. Every rotation in every
  `.path` file (start, mid-path targets, end) was turned 180°; the angled shooting ends now face
  the blue hub centre (4.63, 4.03) exactly (-46.9° at (2.76, 6.03), 47.8° at (2.24, 1.40)), and
  the side starts are ±90° (square to the side wall, front toward the hub). The drive team
  places the robot front-to-hub; each auto resets the heading to its first path's start, so the
  placement must match. `./gradlew autoTiming` still passes (times within 0.15 s); it does not
  check headings. The PLAYOFFS auto now starts the intake roller before its collecting leg (it
  started after it). Still to do (later): autos shoot at a fixed 3000 RPM after a fixed 1 s wait
  with no speed check and no auto-aim; "Middle start shoot" extends and runs the intake at the
  shooting spot, then the shot retracts it (collects nothing, about 4 s); the collecting legs
  turn 30-45° off the travel line near their ends; the auto names don't match their starting
  paths ("Left start ..." starts from the right-start path and the PLAYOFFS "RightStart" auto
  from the left-start path).
- **Paths renamed, new "Mid Shoot and Return" auto (2026-12-27, not yet run on the
  robot):** every path is now named "<from> to <to>" after its linked
  waypoints, and the autos were updated to match (the auto names themselves are unchanged):

  | Old path name | New path name |
  |---|---|
  | middle start to shoot | Hub to Mid Shot |
  | Right start to middle ready to collect | Right Start to Mid Right |
  | LeftStart to Mid Ready to collect | Left Start to Mid Left |
  | MidRight collect to pass | Mid Right Collect to Pass |
  | LeftMid collect to pass | Mid Left Collect to Pass |
  | from collecting to pass | Mid Right Pass to Left Pass |
  | From MidLeft Collect over hump to shoot | Mid Left over Hump to Shot |
  | From Collecting in Mid to Right start | Mid Right Pass to Teamside Shot (old name was wrong) |
  | From shooting to right start | Teamside Shot to Right Start (no auto uses it) |

  "New Path" was deleted (no auto used it). New path "Mid Shot to Hub" goes from the "Middle
  facing hub" waypoint (2.28, 4.05) straight back to (3.40, 4.05), 0° throughout. That is about
  10 cm short of the "middle start" hub-base spot (3.51, 4.05), so it shouldn't hit the hub; its
  end point is not a linked waypoint. New auto "Mid Shoot and Return": Hub to Mid Shot, start the
  shooter (fixed 3000 RPM), wait 1.0 s, rollers and indexer together, wait 2.0 s, stop indexer,
  rollers and shooter, then Mid Shot to Hub. It does not extend or run the intake (the old
  "Middle start shoot" does, which costs about 1.7 s at the 39 rot/s intake speed and collects
  nothing). `./gradlew autoTiming`: 5.74 s (Middle start shoot 6.20 s). Still a fixed 1 s spin-up wait with no speed check.
  Waypoint name to check: "Midleft pass" is at (6.41, 5.78), on the right-start half of the field
  (y > 4.03), so "Mid Right Pass to Left Pass" follows its label, not where it is.
- **Offline build broke (2026-12-27):** `./gradlew build --offline` failed with "No cached version
  available for offline mode" for GradleRIO and its plugins. Gradle's cache still had their
  metadata but the jars were gone, probably removed by Gradle's own cache cleanup. One online
  `./gradlew build` fetched them again; `--offline` works after that.
- **Auto-aim audit (2026-12-17):** `Docs/auto_score_code_audit.md`, written by a separate session
  from the code alone. Not yet acted on except the wrong-end finding above. Confirmed by reading
  the code: `CommandSwerveDrivetrain.poseAt()` converts the timestamp to CTRE time twice (the
  `samplePoseAt` override converts again), and `HubMath.shooterHasReachedRpm` has no upper limit.
- **Teleop auto-aim works on the floor (2026-12-18)**, with tags 9 and 10 (red hub face, 14.00 in
  apart, centres 44.25 in up) and the DS on Red: hub 4° left, turned CCW and settled within
  about 0.8 s, overshooting about 2°; hub distance 3.02 m against 3.03 m from the pose. Only
  turns; translation comes only from the driver's left stick. Open:
  - The shot's mode switched AUTO_AIM / FIXED repeatedly in one session (FIXED = outside our zone
    or can't tell). Not yet looked at; check the logged pose against `HubMath.inAllianceZone`.
  - In one session (three pulls) the camera lost the tags about 0.3 s after the intake started
    in, and got them back only when it went out again; not seen in later sessions. If AUTO_AIM
    drops to POSE mid-shot, look at the camera image with the intake in.
  - `HubTagCount` flips between 1 and 2, and single-tag hub angles wobble about ±3°.
- **Shooter (fixed 2026-12-18):** motor 34 had a Sensor To Mechanism Ratio of 60 saved on it, so
  it reported 1/60 of its real speed (about 96 RPM while spinning about 5760), could never reach
  its target, and ran at full voltage on every shot (so the trigger never fed, and last season's
  shots were always flat out). `OuttakeSubsystem` now sets the ratio to 1 on 34, 62 and the
  indexer at startup. Now 3000 RPM in 0.75 s and held (2950-3110). The distance-to-RPM line has
  never really been used before, so it needs tuning with fuel; kV runs slightly high. The
  shooter is 1:1 with its wheels, the indexer 3:1 (kept in motor units).
- **Storage roller direction (2026-12-18):** set in code (`kStorageRollerInverted`,
  CounterClockwise_Positive) since motor 40 was replaced. When checking a roller direction, use
  B on its own: X reverses the storage rollers and indexer on purpose (that caused one wrong
  "backwards" report and a wrong flip).
- **Simulation tests are flaky:** `./gradlew teleopSim` fails intermittently in different cases
  each run (hub sighting lost, mode POSE instead of AUTO_AIM, RPM slightly off); also at the
  commit before these changes. The intake pull-in case passes every time.
- **Vision:** calibration fixed 2026-12-17 (see "Vision camera" below). Still to check on a real
  hub face: single-tag readings of a hand-held tag are mostly `rejected: ambiguity`
  (`MAX_SINGLE_TAG_AMBIGUITY` 0.2, readings 0.23-0.5); hub faces show two tags, which skip that
  check. Then the hub distance and auto-aim, with the DS connected and the alliance set.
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
- **Intake speed raised 15 → 30 → 39 rot/s (2026-12-27)**, a full move about 1.55 s (was 3.9).
  Screw trailing (target minus position): 0.28 rot at 15, 0.43 at 30, 0.56-0.67 at 39 (worst
  0.97; fault at 1.5). The sync slows the target once a screw trails by kTrackingFaultRot / 3 =
  0.5 rot, so at 39 two of three extends dipped briefly (target down to 11-15 rot/s, 1.62-1.68 s);
  retracts stay at full speed. Past S2 at the stop: about 1 rot at 30, 0.4-1.3 at 39 (plenty of
  room before the hard stop); past S1 under 0.6. No extra screw whip at 30 or 39. Next step if
  extend needs to be smoother or faster: kScrewKp 2 → 3 (still 2.0), as its own change.
- **Soft landing (2026-12-27, `0ef3935`):** at 39 rot/s the retract reached S1 at 31-33 rot/s and
  wedged the right screw (motor 30, the front-left screw) at its end; on the next extend it did
  not move at all (0.02 rot) and the sync faulted (NO_PROGRESS / SCREWS_APART), and realigning did
  not free it (position control only gives about 2 V for 1 rot of error). It had to be freed by
  hand. Now, once homed, the target moves at most `kEndApproachRps` (10) within `kEndApproachRot`
  (4 rot, 0.8 in) of the end it is heading for; before homing every move runs at 10. On the
  robot: arriving at 7-9 rot/s, 12 full moves with no faults, the right screw came off the end
  every time; a full move 1.78-1.98 s. If a screw does wedge at an end again: disable, turn it by
  hand slightly away from the end.
- **Indexer jam clearing (2026-12-18, reworked 2026-12-27):** `IndexerJamDetector` calls a jam
  when the indexer stays below 25% of its target for 0.15 s while feeding (after a 0.5 s grace
  period). Each jam in a row reverses longer: 1, 2, 3 s (`kIndexerUnjamSeconds` x jam number), and
  a 4th gives up (indexer and storage rollers stop, DS warning) until the feed is released. Jams
  count for 10 s; 5 s of jam-free feeding resets the count; releasing the trigger does not. While
  feeding, the storage roller follows the jam state (backward while unjamming, stopped after a
  give-up), like X. Dashboard: `Outtake/IndexerRps`, `IndexerAmps`, `IndexerJams`,
  `IndexerJamState`, `IndexerJamLevel`.
  - The jams are mechanical: three fuel arriving at an opening made for two.
  - History on the robot: 0.5 s reverse barely moved them; 1.0 s with the rollers still feeding
    forward: 6 of 8 reverses fought at 40 A (about -33 rot/s) and re-jammed; escalating with the
    rollers reversing: 12 jams over a hopper-full, no give-ups, 10 of 12 reverses ran free
    (-84 rot/s, 4-17 A). The two that fought were 3rd-level reverses the driver let go of.
  - The indexer's stator current sits flat at 40-41 A when stalled: probably a current limit
    saved on motor 33 (the code sets none). Not checked in Tuner yet.
- **Indexer gearbox 3:1 → 5:1 (2026-12-27)** for more torque on jams. The indexer runs in motor
  units: `kIndexerVelocityRps` = `kIndexerFeedRps` (16.7 at the output, unchanged) x
  `kIndexerGearRatio` (5) = 83.3 motor rot/s; it feeds at 78-85. It no longer borrows the shooter's
  `kShooterVelocityRps`. Storage rollers are 1:1.
- **Feed hysteresis (2026-12-27, deployed, not yet run with fuel):** each fuel pulls the shooter
  down 100-400 RPM, and with one 100 RPM threshold the trigger's feed stopped and restarted up to
  24 times in 13 s, bunching fuel at the indexer (it looked to cause some jams). `HubMath.shouldFeed`
  now starts within `kShooterReadyToleranceRpm` (100) of the target and stops only below
  `kShooterFeedDropToleranceRpm` (500). Autos still feed on a fixed wait. Next possible step if
  jams continue: feed at half speed for 0.5 s after each unjam.
- **After a deploy the intake is often unhomed:** the code restarts, and the shot pull-in often
  leaves the intake between the sensors. Retract (D-pad up) walks it in 7 rot per press until S1.
  The walk-in was broken by the pull-in change and fixed 2026-12-27 (`451bae5`). The Talons keep
  their positions through a code restart (only a power cycle loses them), so the code could keep
  them instead; not done (needs a reliable way to tell a restart from a power cycle).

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
  instead of "disconnected". The old `/photonvision/Julio/...` topics stay in NT (not updating)
  until PhotonVision restarts.
- Pipeline 0 ("New Pipeline") is an AprilTag pipeline, using PhotonVision's default field layout.
- **Exposure:** auto exposure is off and exposure/brightness are set by hand in the pipeline
  (2026-12-17). That is normal for AprilTags: a short fixed exposure avoids motion blur. Re-check
  the image on the practice field at each event, since venue lighting differs.
- **Bad 640x480 calibration (found and fixed 2026-12-17):** with a tag 1.80 m in front of the
  camera and about 0.25 m above it, PhotonVision reported `targetPose` x 0.19 m and a 55° upward
  angle. Its 640x480 calibration has fx 54.8 / fy 59.0 px, about 10x too small (640x480 is the
  1296x972 mode binned by 2, so it should be about 520 px). Every vision result depends on it
  (field pose, hub distance and so the shooter RPM, auto-aim angle), so vision was wrong until
  this was found; the "accepted" poses before that are not real. The other stored calibrations
  look right: 1296x972 fx 1051 / fy 1049 (31 images), 1920x1080 fx 2093 / fy 2086 (37 images).
  - **Workaround now:** pipeline 0 switched to 1296x972. Same tag: x 1.83 m (measured 1.80),
    z 0.21 m, pitch 6.6°, yaw -0.15°, steady to ±8 mm. But only 9 fps and about 160 ms latency
    (640x480 gave 33 fps, 70-100 ms): too slow to aim while moving.
  - **Fix:** recalibrate at 640x480 in PhotonVision (Cameras page). Enter the board's square and
    marker sizes exactly as measured on the printout, take 25+ images covering the whole frame at
    varied angles and distances, and check fx / fy come out about 500-550 and the reprojection
    error is under about 1 px before saving. Then switch the pipeline back to 640x480 and repeat
    the 1.80 m check.
  - **Done:** recalibrated at 640x480 with the camera turned away from the robot (the robot's
    frame hides the bottom third of the image on the mount; a first try on the mount had no
    corners there and put cy about 100 px low). 42 images, 7x7 ChArUco, squares 1.0125 in
    (the printer prints 1.25% large; markers 0.759 in): fx 521.5 / fy 521.1, cx 290.1 / cy 215.8,
    mean reprojection error 0.59 px. Matches the 1296x972 calibration scaled by half. Pipeline
    back at 640x480: tag at a measured 1.80 m reads x 1.84 m (1296x972 gave 1.83), 34 fps, 61 ms.
    The remaining 2% is probably the printed test tag's size (check its black square against
    6.5 in) or where the distance was measured from.
  - The bottom third of the camera's view is blocked by the robot, so tags low and close to the
    robot can't be seen. If the camera is tilted up to clear it, set `CAM_PITCH` in
    `Constants.java` to match (tilted up is a negative pitch in WPILib).
- **Camera offsets re-measured 2026-12-17:** `CAM_XPOSE` 1.5 in forward, `CAM_YPOSE` 0,
  `CAM_HEIGHT` 19.5 in, pitch/yaw/roll 0 (mounted level and straight). They were last season's
  11.25 / 5 / 8.5 in, which made every robot-to-hub distance about 25 cm short. Checked with the
  printed tag 10 at 3.549 m, centred (expected robot X 16.106, Y 4.034, heading 180): vision X
  16.132 (+2.6 cm). Y scattered 3.36-4.58 and heading 168-188°; the Y error is exactly the
  single-tag heading error times the distance (correlation 1.00, 4 cm left after removing it),
  so the offsets are right and the scatter is the single-tag mirror ambiguity.
- **PhotonVision settings backup:** `Docs/cfg_YYYYMMDD##.zip` (first: `cfg_2026121701.zip`,
  after the 640x480 recalibration). It is the export from
  `http://10.68.84.3:5800/api/settings/photonvision_config.zip` with the calibration snapshot
  images and PhotonVision's logs taken out (60 MB down to 194 KB); `photon.sqlite` keeps the
  camera name, both pipelines, exposure/gain and every calibration result. The full 60 MB export
  is on the mentor's Mac (`~/frc/photonvision-backups/`), not in git. Restore through
  PhotonVision's Settings page (import settings). Not yet tried with the slim zip. Pipeline 0
  "New Pipeline": AprilTag, multi-tag on, decimate 1, auto exposure off, exposure 20198 (raw),
  gain 57, brightness 54. Pipeline 1 "PLUTO" (AprilTag, multi-tag off) is unused by the code.
- **Deferred: single-tag "trig solve".** PhotonVision's pose estimator can take the gyro heading
  and use only a single tag's distance and direction, avoiding the ambiguous tag tilt. Held off
  (2026-12-17) until there is a full or partial field to test with, and the two-tag hub-face
  test shows how often only one tag is seen.
- `Vision/LatencySeconds` is the age of the last *accepted* pose, not the camera's latency (that
  is `/photonvision/Camera_Module_v1/latencyMillis`), so it climbs while readings are rejected.
  - To read the stored calibrations: download `http://10.68.84.3:5800/api/settings/photonvision_config.zip`
    (about 56 MB, needs a long curl timeout), extract `photon.sqlite`, and read the `cameras`
    table's JSON (`calibrations[].resolution`, `cameraIntrinsics.data` = fx, 0, cx, 0, fy, cy, ...).
    The live intrinsics are also on NT at `/photonvision/Camera_Module_v1/cameraIntrinsics`.
- **Camera-relative distance and angle** are on NT under `/photonvision/Camera_Module_v1/`:
  `targetPose` (Transform3d camera to best tag, meters: x forward, y left, z up), `targetYaw`,
  `targetPitch`, `hasTarget`, `fps`, `latencyMillis`. Only the best tag; the full list is in
  `result_proto5` (AdvantageScope decodes it). `Vision/HubDistanceMeters` and `HubYawDegrees`
  (robot to hub middle) need the Driver Station connected with the alliance set: without it
  `Vision/HubStatus` reads `no alliance`.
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
  `Apart`, `TargetRps` (39 = full speed), `ExtendedPercent`, `RollerAllowed`.
- **Never build from a OneDrive folder** on Windows: Gradle refuses the synced files. The
  Windows clone is at `C:\code\2025-2026-Rebuilt`.
- **Talon FX LEDs:** both blinking orange together = good CAN, robot disabled (normal).
  Alternating red = no CAN. Alternating red/orange = damaged hardware.
