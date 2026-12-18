# Auto-aim / auto-score code audit

Independent read of the right-trigger shot and everything it depends on, written from the
source code only (no notes, logs, or commit history). Audited on branch
`quadecnm/intake_sensors_test`, 2026-12-17.

All paths are under `src/main/java/frc/robot/` unless they start with `src/test/` or
`src/main/deploy/`. "File:line" refers to the file as it is in this branch.

**How it was checked.** Source read in full for the files in scope. `./gradlew build --offline`
passes (unit tests, including `HubMathTest`). `./gradlew teleopSim --offline` also passes
(`AutoAimSimTest`, `ScoreHubTeleopSimTest`, `PartialFieldSimTest`); its printed results are
quoted where they support a finding. Path end poses and hub centres were computed from the
`.path` files and WPILib's `2026-rebuilt-welded.json`. CTRE's `Utils.fpgaToCurrentTime` and
`SwerveDrivetrain.samplePoseAt` were checked by disassembling the Phoenix 26.3.0 jar. Nothing
was run on the robot.

---

## Words used in this document

| Term | Meaning |
|---|---|
| **Pose** | Where the robot is on the field and which way it faces: x and y in meters, heading in degrees. WPILib puts the origin at the right-hand corner of the **blue** alliance wall for both alliances; +x points toward the red wall. |
| **Odometry** | Working out the pose by adding up how far each swerve wheel turned, plus the Pigeon gyro for heading. Smooth and fast, but it slowly drifts (wheel slip, bumps). |
| **AprilTag** | The black-and-white square markers fixed on the field. Each has an ID, and the field map (`AprilTagFieldLayout`) says exactly where each one is. |
| **Vision pose** | A pose worked out from the camera seeing one or more AprilTags. Does not drift, but is noisy and arrives late. |
| **Fusion / pose estimator** | Blending the vision pose into odometry. CTRE's swerve code does this with a Kalman filter: each vision pose nudges the estimate, by an amount set by its **standard deviations** ("how wrong could this be"). Bigger numbers = smaller nudge. |
| **Ambiguity** | For a single tag, the camera can often fit two different 3D positions to the same picture (one "mirrored"). PhotonVision reports 0 (clearly one answer) to 1 (cannot tell). High ambiguity = possibly the wrong answer. |
| **Multi-tag** | When two or more tags are in one picture, PhotonVision solves them together on the camera. Much more reliable and no ambiguity problem. |
| **Latency** | How old a camera picture is when the robot code reads it (exposure + processing + network). Tens of milliseconds. |
| **Latency compensation** | Using the picture's capture time to compare it with where the robot *was* at that moment (pose history), instead of where it is now. |
| **Pose history** | A short buffer (about 1-2 s) of past odometry poses, so you can ask "where was I at time t?". |
| **Yaw** | Left/right angle to something. In this code a positive hub yaw means the hub is to the **right**. |
| **RPM / RPS** | Rotations per minute / per second. Phoenix 6 talks in RPS; the shot tuning is in RPM (RPM = RPS × 60). |
| **Alliance zone** | The area between our own alliance wall and the hub. Rule G407 (as quoted in the code comments) only allows launching into our hub from there. |

---

## 1. Summary

**What the feature does.** While the right trigger is held, `ScoreHubCommand` takes over the
drivetrain, shooter and intake. The driver keeps driving with the left stick. If the
Limelight (running PhotonVision) sees one of our hub's AprilTags and the robot is in our
alliance zone, the command turns the robot so the hub's centre is straight ahead and sets the
shooter speed from the measured distance (AUTO_AIM mode). If no hub tag is visible but the
fused pose has recently agreed with vision, it uses the pose to pick the speed and lets the
driver turn (POSE mode). Otherwise it spins a fixed 3000 RPM and the driver aims (FIXED mode;
this is also the pass shot). A ball is fed (indexer + storage roller) once the measured
shooter speed is no more than 100 RPM below the target, or any time B is held. After 1 s the
intake starts to stow; on release everything stops and the intake goes back out if it was out.
Autonomous does **not** use any of this: autos spin a fixed 3000 RPM and feed after a fixed wait.

**Overall assessment.** The geometry is carefully done and well tested in isolation: hub-centre
maths from any tag, red/blue mirroring, alliance-zone gating, turn sign, RPM line, and
fallbacks are all correct as written and have unit tests (`HubMathTest`). The weak points are
in the glue around it: a timing bug in the pose-history lookup that the vision trust/reset
logic depends on, a feed condition that only checks one side of the target speed and ignores
aim, aiming that uses old camera angles with no latency compensation, controller bindings
that are decided before the joysticks are known, and an autonomous shot that disagrees with
the teleop shot on both RPM and (apparently) which end of the robot faces the hub. The
tuning numbers (RPM line, turn gain, aim offset) look like round placeholders. The simulation
tests that exercise the whole shot are not part of `./gradlew build`.

**Top issues** (details in section 4):

1. The autonomous paths end every shot with the hub **behind** the robot (about 170-180 deg
   off), while the right-trigger auto-aim points the robot's **front** at the hub. One of the
   two aims the wrong end of the robot. Needs a 10-second check on the robot.
2. `CommandSwerveDrivetrain.poseAt()` converts the timestamp to CTRE time **twice**, so the
   "where was the robot when this picture was taken" lookup is wrong by the clock offset. The
   vision trust check, POSE mode and the automatic pose reset all use it.
3. The feed check has no upper limit: a ball is fed while the wheels are still **faster**
   than the new target (for example after FIXED 3000 RPM switches to AUTO_AIM 2200 RPM).
4. Feeding does not wait for the aim to settle or the robot to stop moving.
5. The driver/operator controller split is decided in the `RobotContainer` constructor, before
   the robot has received any joystick data, so in practice everything is always bound to the
   driver controller.

---

## 2. How it works, end to end

### 2.1 Loop timing

- `Robot` is a `TimedRobot` with the default 20 ms (50 Hz) loop. `robotPeriodic()` runs the
  command scheduler (`Robot.java:41-44`). Each loop the scheduler runs every subsystem's
  `periodic()` first (drivetrain, then intake, outtake, vision, in construction order,
  `RobotContainer.java:50-57`), then each scheduled command's `execute()`.
  So `ScoreHubCommand.execute()` always sees the vision result from the same loop.
- CTRE runs swerve odometry on its own thread (250 Hz on CAN FD, 100 Hz on CAN 2.0, per the
  constructor docs at `CommandSwerveDrivetrain.java:218-221`). `getPose()` returns the latest
  value from that thread (`CommandSwerveDrivetrain.java:87-89`).
- The intake lead-screw check runs on a separate 10 ms `addPeriodic` slot
  (`Robot.java:36-37`). It also sets the intake roller output (`IntakeSubsystem.java:333-336`).
- The shooter leader's velocity signal is set to 50 Hz (`OuttakeSubsystem.java:43`).
- The camera frame rate and latency are whatever the Limelight is set to. The simulated
  camera assumes 1280x960, 30 FPS, 35 ± 10 ms latency (`VisionSubsystem.java:159-166`);
  those are assumptions, not measurements of the real pipeline.

### 2.2 From camera frame to fused pose (`VisionSubsystem.periodic`, `VisionSubsystem.java:224-344`)

1. If the camera is not connected, publish "disconnected" and stop (`:228-234`). Nothing is
   fused, but an existing hub sighting stays usable until it is 0.25 s old (see 2.3).
2. Read every unread PhotonVision result since last loop (`:238`). PhotonVision gives each
   result a capture timestamp already converted to the roboRIO (FPGA) clock.
3. The **newest** result is used for the hub sighting (`:247`, section 2.3).
4. For every result, oldest first:
   - Try the camera's own multi-tag solution (`estimateCoprocMultiTagPose`, `:262`). If there
     is none, fall back to the single tag with the lowest ambiguity (`:267`).
   - Filter it in `accept()` (`:492-541`): reject if no tag ID is on the field map, if the pose
     is more than 1 m off the field, if the picture is more than 0.5 s old (or 50 ms in the
     future), if it is single-tag and the ambiguity is unknown or above 0.2, or if it is one tag
     farther than 4 m.
   - Standard deviations (`:557-587`): multi-tag starts at [0.5 m, 0.5 m, 1 rad], single-tag at
     [4 m, 4 m, 8 rad], both multiplied by `1 + d²/30` where d is the average robot-to-tag
     distance. So at 3 m a multi-tag pose is trusted as ±0.65 m, a single tag as ±5.2 m: single
     tags only nudge odometry very gently.
   - Skip the picture if it was taken before the last pose reset (`:285-290`).
   - Compare it with where the robot **was** at capture time, `drivetrain.poseAt(timestamp)`
     (`:294-298`). (This lookup has a timing bug, issue 2.)
   - **Hard reset**: if it is multi-tag, the robot is disabled **or** the tracked pose is not
     currently "trusted", and it is off by more than 0.5 m or 15 deg, the pose is replaced by
     the vision pose, carried forward by however far the robot moved since the picture
     (`:301-318`). While enabled, `resetPoseKeepingDriverForward` keeps the driver's
     field-centric "forward" where it was and eases it back over up to 5 s
     (`CommandSwerveDrivetrain.java:337-342`, `:320-328`).
   - Otherwise the pose is handed to CTRE's Kalman filter with its timestamp and standard
     deviations (`:323-324`). This is where latency compensation happens: CTRE applies the
     correction at the capture time and replays odometry forward.
   - **Trust bookkeeping**: if the picture agrees with the tracked pose within 0.25 m and 5 deg,
     record "pose trusted as of now"; if it is off by more than 0.5 m or 15 deg, forget trust
     (`:329-333`). `secondsSinceTrustedPose()` (`:190-192`) is what POSE mode uses.
     Pressing Y also forgets trust (`RobotContainer.java:162-165`).

### 2.3 The hub sighting used for aiming (`rememberHubTag`, `VisionSubsystem.java:351-428`)

This is separate from pose fusion. It works on the newest picture only, and on any tag of
**our** hub (8 tags, 2 per face, `Constants.java:158-161`), even ones too poor to fuse.

1. No alliance from the Driver Station: do nothing (`:353-356`).
2. For each of our hub's tags in the picture: skip it if ambiguity > 0.2 (unknown/negative is
   kept, `:380-384`); skip it if PhotonVision gave no 3D solve (`:391-394`).
3. `HubMath.hubFromRobot` (`HubMath.java:141-154`): take the camera-to-tag transform, add the
   camera mounting offset (`ROBOT_TO_CAMERA`, `Constants.java:71-74`) to get robot-to-tag, then
   add the field-map offset from that tag to the hub centre, rotated by which way the tag faces.
   Result: the hub centre in robot coordinates (+x forward, +y left). This is why it can aim at
   the hub's centre from any face, and why the camera being off-centre does not matter.
4. `HubMath.robotFieldPose` (`HubMath.java:99-106`): the same tag also gives the robot's field
   position, independent of odometry. Used only for the alliance-zone check.
5. Average the hub-centre estimates and robot positions over all usable hub tags (`:417-426`).
   Yaw = `-atan2(y, x)` in degrees (positive = right, `HubMath.java:160-162`); distance = the
   length of that vector (robot centre to hub centre, along the floor).
6. The sighting is stamped with the **time the robot code processed it**, not the camera's
   capture time (`:426`). `getHubSighting()` returns it until it is 0.25 s old
   (`kMaxSightingAgeSeconds`, `:209-218`). If a newer picture has no hub tag, the old sighting
   is kept until then.

The hub centres are computed once from the field map: halfway between the extreme x and y of
each hub's 8 tags (`HubMath.java:112-125`). From the welded 2026 map that gives blue
(4.626, 4.035) and red (11.916, 4.035), mirror images across the field centre.

### 2.4 Choosing the shot mode (`ScoreHubCommand.execute`, `ScoreHubCommand.java:155-241`)

Each 20 ms loop:

1. After the trigger has been held 1 s (`kShotStowDelaySeconds`), ask the intake to stow
   (`:158-160`). `retractForShot()` only acts once per shot and remembers whether the intake
   was out (`IntakeSubsystem.java:439-448`).
2. Read the left stick for driving (`:163-165`). Left bumper = slow translation.
3. Read the hub sighting and alliance. Work out two "in our zone" flags (`:171-177`):
   - `sightingInZone`: the robot position from the hub tag is in our zone.
   - `poseInZone`: the fused odometry pose is in our zone.
   - Our zone is x ≤ 4.028 m for blue, x ≥ 16.541 − 4.028 m for red (158.6 in,
     `HubMath.java:88-92`, `Constants.java:452`). This puts the zone edge on the hub's
     alliance-wall face (tag 26 at x = 4.022 m), checked by `HubMathTest.java:151`.
     Only the robot's **centre** counts, which is stricter than the rule (bumpers partly in).
4. `HubMath.shotMode` (`HubMath.java:65-82`):
   - Hub tag seen recently → AUTO_AIM if `sightingInZone`, otherwise FIXED. The hub tag
     decides; the odometry pose is not consulted.
   - No hub tag → POSE if the pose was trusted within the last 10 s
     (`kPoseFallbackMaxAgeSeconds`), the alliance is known, and `poseInZone`.
   - Otherwise FIXED.
5. Per mode (`:189-209`):
   - **AUTO_AIM**: turn rate = `-kTurnP × (yaw − kAimOffsetDegrees)` in rad/s, clamped to
     ±0.75 rot/s (`HubMath.java:218-222`). With kTurnP = 5, a 10 deg error turns at 0.87
     rad/s. Target RPM from the sighting distance.
   - **POSE**: right stick turns; target RPM from the fused pose's distance to the hub centre
     (`:267-274`).
   - **FIXED**: right stick turns; target = `kShooterVelocityRps × 60` = 3000 RPM.
6. RPM from distance (`HubMath.java:174-189`): a straight line through (2.1 m, 2200 RPM) and
   (4.1 m, 3800 RPM), i.e. 800 RPM per meter, used unchanged outside that range, clamped to
   0-6000. Examples: 1.0 m → 1320, 3.0 m → 2920, 5.0 m → 4520, 6.1 m (far corner of the
   zone) → 5400.
7. Send the target to the shooter (`OuttakeSubsystem.setShooterRpm`, `:53-57`):
   Phoenix `VelocityVoltage` closed loop on the leader (kP 0.7 V per RPS of error, kV 0.12 V
   per RPS), follower set to `StrictFollower`. "RPM" here is **motor** RPM: no
   `SensorToMechanismRatio` is configured, so any gearing to the wheel is not included.
8. **Feed condition** (`:213-229`): feed when the measured shooter RPM ≥ target − 100
   (`HubMath.shooterHasReachedRpm`, `:198-200`) **or** B is held. Feeding = indexer at 50 RPS
   closed loop plus storage roller at 40% duty. Not feeding = both stopped. Nothing else is
   checked: not aim error, not robot speed, not an upper RPM limit.
9. Drive with a `FieldCentric` request: left stick translation (with a 10% deadband) and the
   chosen turn rate, rotational deadband 0 so small aim corrections are not eaten
   (`:86-88`, `:231-232`).
10. Publish `Score/Mode`, `Score/TargetRpm`, `Score/ShooterRpm`, `Score/AtTargetRpm`,
    `Score/Feeding`, `Score/InAllianceZone`, `Score/PoseDistanceMeters` (`:234-240`).

On release (`end`, `:244-250`): shooter and indexer to 0 % output (coast), storage roller off,
and `restoreAfterShot()` re-extends the intake if the shot started extended.

### 2.5 Alliance handling summary

- Hub tag set and hub centre: chosen by alliance (`VisionSubsystem.java:361-363`,
  `ScoreHubCommand.java:272`).
- Zone: measured from our own wall (`HubMath.java:88-92`).
- Driving: CTRE operator perspective is set to 0 deg for blue, 180 deg for red
  (`CommandSwerveDrivetrain.java:307-318`); the shot's `FieldCentric` request uses it the same
  way as normal driving. Turn rate is the same in either frame.
- No alliance: no hub sighting, `poseDistance` is NaN, both zone flags false → always FIXED
  at 3000 RPM, and it still feeds once at speed.
- PathPlanner flips paths for red (`CommandSwerveDrivetrain.java:81-82`).

---

## 3. How the controls work

### 3.1 Which controller

`configureBindings()` (`RobotContainer.java:108-124`) checks, once, in the constructor,
whether controllers are plugged into ports 0 and 1. If both are, the mechanism controls go on
the **operator** controller (port 1); otherwise on the **driver** controller (port 0). As
explained in issue 5, at that moment the robot has not yet received any joystick data, so the
expected result is always "driver controller". Driving (sticks, left bumper, Y, SysId) is
always the driver controller. **The shot always reads the driver's sticks and left bumper**,
even when the trigger is on the operator controller (`RobotContainer.java:197`).

### 3.2 Bindings that matter for scoring

| Input | Binding | What happens |
|---|---|---|
| Right trigger (held) | `whileTrue(new ScoreHubCommand(...))`, `RobotContainer.java:191-201` | Runs the shot (section 2.4) for as long as it is held. Requires drivetrain, outtake and intake. |
| Right trigger (release) | `whileTrue` cancels the command | `end()`: shooter, indexer, storage stop; intake goes back out if it was out. Shooter spins down from coast. |
| B while trigger held | passed in as `feedButton` (`:201`) | Feeds immediately whatever the wheel speed (even at 0 RPM). |
| B without trigger | `b && !rightTrigger` → storage roller + indexer run (`:180-182`, `:202-203`) | Feeds with the shooter **not** spinning unless something else spun it. On release: `stopRollersCommand` (stops the intake roller too) and `stopIndexerCommand`. |
| B held while trigger released | the `b && !rightTrigger` trigger goes true | B's own feed restarts (`:177-179` comment). Works because of the `negate()`. |
| Left stick | read inside the shot | Still drives, field-centric, full speed or slow. |
| Right stick X | read inside the shot | Turns the robot in POSE and FIXED modes only. Ignored in AUTO_AIM. Not slowed by the left bumper (normal slow mode does halve it, `:131`). |
| Left bumper | read inside the shot (`ScoreHubCommand.java:276-281`) | Slow translation. The normal slow-mode command cannot start during the shot (see below). |
| Y | `drivetrain.runOnce(seedFieldCentricFromHere + forgetTrustedPose)` (`:162-165`) | Ignored while the shot is running (see below). |
| Left trigger, A, X, D-pad | intake/indexer commands | Ignored while the shot is running (see below). |

**What interrupts what.** `ScoreHubCommand` overrides `getInterruptionBehavior()` to
`kCancelIncoming` (`ScoreHubCommand.java:143-146`). Any other command that needs the
drivetrain, outtake **or** intake is refused while the trigger is held: slow mode, Y (field
reset), intake, reverse, D-pad extend/retract, X reverse-index, and the `onFalse` "stop"
commands of those buttons. Since these are edge-triggered (`onTrue`, `whileTrue`, `onFalse`),
a press or release that happens during the shot is lost, not delayed. Holding the left bumper
or left trigger through the release does **not** restart slow mode or intaking. The default
drive command (full speed) resumes on release. Pulling the trigger does cancel commands that
were already running on those subsystems (e.g. `intakeCommand`), because the shot is the
incoming command.

### 3.3 Autonomous

PathPlanner autos (`src/main/deploy/pathplanner/autos/*.auto`) use named commands registered in
`RobotContainer.java:66-89`. None of them use `ScoreHubCommand`, the hub sighting, or
distance-based RPM. The shooting pattern in every shooting auto is:

1. drive a path to a fixed shooting spot (heading set by the path);
2. `runOuttakecommand`: `retractForShot()` then `startShooterCommand()`, which sets the fixed
   3000 RPM once and ends (`OuttakeSubsystem.java:78-81`, `:134-136`);
3. a fixed `wait` of 1.0 s (1.5 s in "Rightstart to Mid collcect then shoot");
4. `runRollersCommand` + `runIndexCommand` (set once, they keep running);
5. a fixed wait (2-4 s), then the stop commands. `stopOuttakeCommand` also calls
   `restoreAfterShot()`.

There is no check that the shooter reached speed. Vision still fuses into odometry during
auto, so the robot's pose (and therefore PathPlanner's path following) is corrected by tags,
and a large multi-tag disagreement can hard-reset the pose mid-auto (section 2.2).

Shooting spots from the path files (blue side, distance to the blue hub centre):

| Auto | Last path | End point | Distance to hub centre | Robot heading vs direction to hub |
|---|---|---|---|---|
| Middle start shoot | middle start to shoot | (2.28, 4.05) | 2.35 m | 179.6 deg off (hub behind) |
| Rightstart to Mid collcect then shoot | From Collecting in Mid to Right start | (2.76, 6.03) | 2.73 m | 176 deg off |
| RightStart ... then pass (USE THIS ONE PLAYOFFS) | From MidLeft Collect over hump to shoot | (2.24, 1.40) | 3.55 m | 170 deg off |
| Left start ... pass to teamside | from collecting to pass | (6.41, 5.78) | outside zone (pass) | hub 144 deg off; facing red side while passing toward blue |

At these distances the teleop RPM line would ask for about 2400, 2700 and 3360 RPM; the autos
use 3000 for all of them (issue 6).

---

## 4. Issues found

Severity: **bug** = gives a wrong result as written; **risk** = can go wrong in plausible
conditions or is unsafe/surprising; **cleanup** = misleading, fragile, or untested but not
wrong today. Confidence says how sure I am the problem is real from the code; "unverified"
marks what needs the robot to confirm.

### 1. Autos shoot with the hub behind the robot; auto-aim points the front at it — bug (one side or the other)

- **Where:** `src/main/deploy/pathplanner/paths/middle start to shoot.path`,
  `From Collecting in Mid to Right start.path`, `From MidLeft Collect over hump to shoot.path`
  (goal end rotations 180 deg, 129 deg, -122.6 deg) vs `HubMath.java:160-162`,
  `HubMath.java:218-222`, `ScoreHubCommand.java:193`, `Constants.java:54-65`.
- **What is wrong:** every auto shooting spot leaves the robot's +x (front) pointing 170-180
  deg **away** from the hub (table in 3.3). The pass in the fourth auto also faces away from
  where it passes. That only makes sense if the shooter fires out of the robot's back. But
  `ScoreHubCommand` turns the robot until the hub is at yaw 0, i.e. straight in front of the
  robot's +x axis, and the camera is mounted facing +x (`CAM_YAW = 0`). If the shooter really
  fires out the back, AUTO_AIM turns the shooter away from the hub, and the camera can never see
  the hub while the robot is in a shooting heading. If the shooter fires out the front, every
  auto shot goes into the alliance wall.
- **Scenario:** robot in our zone, driver holds the right trigger facing the hub; AUTO_AIM
  centres the hub in the camera, wheels reach RPM, ball goes out the back toward our own wall.
  Or: Middle start shoot auto ends facing the wall and shoots into it.
- **Fix:** look at the robot. If the shooter is on the back, either aim at yaw 180 deg (add
  180 deg to the aim target and make sure the camera faces the shooter side, or mount the camera
  on the back and set `CAM_YAW = 180 deg`), or flip the robot's "front" consistently. If the
  shooter is on the front, fix the three paths' end rotations.
- **Confidence:** high that the paths and the aim code disagree (computed from the path files and
  the field map). Which one is wrong is **unverified**: the code does not say which side the
  shooter is on.

### 2. `poseAt()` converts the timestamp twice — bug

- **Where:** `CommandSwerveDrivetrain.java:421-423` and `:465-468`; used at
  `VisionSubsystem.java:294-298`.
- **What is wrong:** `poseAt(t)` calls `samplePoseAt(Utils.fpgaToCurrentTime(t))`. But this
  class also overrides `samplePoseAt` to call `super.samplePoseAt(Utils.fpgaToCurrentTime(...))`.
  So the conversion runs twice. I checked CTRE's `Utils.fpgaToCurrentTime` (Phoenix 26.3.0
  bytecode): it returns `t + (CTRE time now − FPGA time now)`. Applying it twice adds the clock
  offset a second time. (`addVisionMeasurement` is fine: it converts once and CTRE's base method
  calls the native code directly.)
- **Effect:** `tracked` (where the robot was when the photo was taken) is looked up at the wrong
  time. If the offset is positive, it asks for a time in the future and (assuming CTRE clamps to
  the buffer, like WPILib's estimator) gets the newest pose, so latency compensation is lost.
  If it is negative by more than the history length, it gets the oldest pose in the buffer, up
  to a second or two old. That feeds three decisions: (a) whether the pose is "trusted" (POSE
  mode), (b) whether to forget trust, (c) the hard reset, whose correction
  `measurement.pose().transformBy(getPose().minus(tracked))` then adds the robot's motion over
  the wrong interval.
- **Scenario:** driving at 3 m/s past tags with an offset that makes `tracked` the current pose
  and ~60 ms of latency: the picture appears 0.18 m off, close to the 0.25 m "agree" limit, so
  trust is rarely refreshed while moving and POSE mode drops to FIXED. With a large negative
  offset, an untrusted robot seeing two tags while moving would hard-reset its pose to a wrong
  place.
- **Fix:** in `poseAt`, call `super.samplePoseAt(Utils.fpgaToCurrentTime(t))`, or just
  `samplePoseAt(t)` (the override already converts). Add a unit test that compares
  `poseAt(Timer.getFPGATimestamp())` with `getPose()` while driving in sim.
- **Confidence:** high that the conversion is doubled. Size of the effect **unverified**: it
  depends on `Utils.getCurrentTimeSeconds() − Timer.getFPGATimestamp()` on the roboRIO, which
  the code does not log. In simulation the robot is usually standing still in the tests, which
  hides it.

### 3. A ball is fed while the wheels are faster than the target — bug

- **Where:** `HubMath.java:198-200`, `ScoreHubCommand.java:216`, `ScoreHubCommand.java:222`;
  locked in by `HubMathTest.java:50`.
- **What is wrong:** "ready" is `measured ≥ target − 100` with no upper bound. The comments only
  talk about feeding too early during spin-up (ball short); feeding during spin-**down** sends
  the ball long, and nothing prevents it.
- **Scenarios:** (a) the hub tag drops out for more than 0.25 s with no trusted pose, so mode
  goes FIXED (3000 RPM); the tag comes back at 2.1 m, mode goes AUTO_AIM (2200 RPM); wheels are
  at ~3000 and the next ball is fed immediately, 800 RPM too fast. (b) The driver drives toward
  the hub while holding the trigger: the target drops 800 RPM per meter and the feed continues
  while the wheels lag above it. (c) After a FIXED pass, the trigger is released and pulled
  again within a second while still spinning down.
- **Fix:** require `|measured − target| ≤ tolerance` (a band, not a floor), ideally for 2-3
  loops in a row (a small debounce), and update the test.
- **Confidence:** high.

### 4. Feeding does not wait for the aim, and ignores robot motion — risk

- **Where:** `ScoreHubCommand.java:222`; `HubMath.aimErrorDegrees` exists
  (`HubMath.java:206-208`) but is only used to compute the turn.
- **What is wrong:** in AUTO_AIM the only feed condition is wheel speed. The robot may still be
  turning onto the hub, and the driver may be translating at full speed (the command
  deliberately allows driving). There is no shoot-on-the-move compensation, so a moving robot
  adds its own velocity to the ball.
- **Scenario:** trigger pulled with the hub 30 deg off and the robot strafing at 2 m/s. The
  wheels reach 2900 RPM before the turn has settled (or the strafe keeps the yaw from settling),
  and balls are fed sideways.
- **Fix:** in AUTO_AIM feed only when `|aimErrorDegrees| < ~2-3 deg` (maybe distance dependent)
  and the robot's speed is below a limit, or reduce translation speed while feeding. Keep B as
  the "shoot anyway" override.
- **Confidence:** high on the code; how much it matters depends on the real spin-up time
  (unverified).

### 5. Operator/driver controller choice is made before any joystick data exists — bug (likely)

- **Where:** `RobotContainer.java:108-124`.
- **What is wrong:** `DriverStation.isJoystickConnected()` reads WPILib's cached joystick
  data, which is only filled in by `DriverStation.refreshData()` in the robot loop. The
  `RobotContainer` constructor runs before the first loop (and usually before the Driver
  Station has connected after a reboot), so both checks return false and `controllerMode` is
  0: mechanisms are always on the driver controller. The choice is also never revisited if a
  controller is plugged in later.
- **Scenario:** at an event the operator holds the right trigger; nothing happens, because the
  shot is bound to the driver's right trigger.
- **Fix:** pick one layout explicitly (a constant), or bind both controllers, or bind with
  `Trigger`s that check connection at run time. If two-controller mode is kept, note that the
  shot still reads the driver's sticks and bumper (`RobotContainer.java:197`), which is fine
  but should be told to the drivers.
- **Confidence:** medium-high from how WPILib caches DS data. **Unverified on the robot:**
  check which controller's right trigger starts `Score/Mode` with both plugged in.

### 6. Autonomous shots ignore the shot model and do not wait for speed — risk

- **Where:** `RobotContainer.java:84-89`, `OuttakeSubsystem.java:78-81`, the `.auto` files
  (section 3.3). Comment at `RobotContainer.java:81-83`.
- **What is wrong:** autos always use 3000 RPM, while the teleop line says 2400 RPM at the
  Middle-start spot (2.35 m) and 3360 RPM at the over-the-hump spot (3.55 m). At most one of
  the two is right. Feeding starts after a fixed 1.0 s wait whatever the measured speed. The
  comment says that wait "is the time the screws have to get in before a ball is fed", but a
  full retract is 11.75 in × 5 rot/in = 58.75 rot at 15 rot/s ≈ 3.9 s (`Constants.java:236`,
  `:251-257`), so the intake is still mostly out when balls start feeding.
- **Scenario:** Middle start shoot: balls leave at 3000 RPM from 2.35 m; if the teleop line is
  right they go about 600 RPM long. If the battery is low and spin-up takes longer than 1 s,
  the first ball is short.
- **Fix:** register a named command that runs the same speed/feed logic as the trigger
  (RPM from pose distance, feed when at speed, with a timeout), or at least a per-spot RPM
  and a `waitUntil(at speed)` before feeding. Fix the comment, or wait for the retract if it
  matters.
- **Confidence:** high on the code. Whether stowing before feeding matters mechanically is
  **unverified**.

### 7. A single-tag pose can get multi-tag trust — bug

- **Where:** `VisionSubsystem.java:262-277`, `:557-586`.
- **What is wrong:** when the camera sees two or more known tags but there is no coprocessor
  multi-tag result (multi-tag turned off in the pipeline, or one tag missing from the camera's
  field map), the code falls back to `estimateLowestAmbiguityPose` (one tag) but still sets
  `tagCount` = number of known tags in the picture. `standardDeviations()` then uses
  `MULTI_TAG_STD_DEVS` (`tagCount > 1`) and skips the 4 m single-tag limit. So a single-tag
  solve is fused as if it were multi-tag: ~8× more weight in x/y.
- **Scenario:** PhotonVision multi-tag is off; the robot sees two tags at 5 m, picks the
  lowest-ambiguity one (ambiguity 0.15, which passes), and that single noisy solve pulls
  odometry hard. Its `VisionMeasurement` also reports `tagCount` 2.
- **Fix:** when the estimate is single-tag, use `tagCount = 1` (and the distance of the tag
  actually used) for the standard deviations and the distance limit.
- **Confidence:** high on the code; how often it happens depends on the PhotonVision pipeline
  settings (**unverified**, not in the repo).

### 8. Aiming uses an old camera angle with no latency compensation — risk

- **Where:** `VisionSubsystem.java:426` (sighting stamped with processing time),
  `VisionSubsystem.java:209-218` (kept up to 0.25 s), `ScoreHubCommand.java:193`.
- **What is wrong:** the yaw comes from a picture that is already one camera latency old, is
  reused for every robot loop until the next frame, and is kept for up to 0.25 s after the hub
  tags disappear (or the camera disconnects, `VisionSubsystem.java:230-233`). During that time
  the command keeps turning at the rate computed from the old yaw, even though the gyro knows
  exactly how far the robot has turned since. The 0.25 s age is measured from when the robot
  code read the picture, so the picture can really be ~0.3 s old.
- **Scenario:** robot turning onto the hub with a 20 deg error (1.75 rad/s). A bad frame or two
  makes the tag "too ambiguous"; the robot keeps turning at 1.75 rad/s for 0.25 s = 25 deg, ending
  about 5 deg past the hub before the right stick takes over again. More generally the loop has
  roughly 50-80 ms of delay, which with kTurnP = 5 gives a little overshoot.
- **Fix:** turn the sighting into a field-frame target once: at capture time, the hub is at
  `gyroHeading(captureTime) − yaw`; then each loop control the **current** gyro heading toward
  that field angle (e.g. `SwerveRequest.FieldCentricFacingAngle`, or the drivetrain pose history
  for the capture-time heading). Stamp the sighting with `result.getTimestampSeconds()`.
- **Confidence:** high on the code; effect size **unverified** (depends on real latency and FPS).

### 9. At the close tuned shot the camera cannot see the hub, so AUTO_AIM is not available there — risk

- **Where:** `Constants.java:56` (camera 19.5 in up), `:64` (pitch 0, level), `:411`
  (close shot 2.1 m); shown by `AutoAimSimTest`.
- **What is wrong:** hub tags are centred 1.124 m up (field map). With a level camera at
  0.495 m and the simulated lens (about ±25 deg vertical), the top of the hub's wall-face tag
  leaves the picture once the camera is closer than about 1.5 m to the tag, i.e. about 2.2 m
  from the robot centre to the hub centre. The tuned close shot is 2.1 m. In my run of
  `./gradlew teleopSim`, the "Blue wall face, close tune pt" spot saw **no** hub tag (0 % of
  loops) and ran in POSE mode; the 3.6 m and 4.1 m spots saw the hub only 69 % and 54 % of the
  time (single tags at range rejected as ambiguous now and then).
- **Scenario:** driver drives in to the close shot and holds the trigger. There is no auto-aim:
  the robot only shoots well if the pose is trusted (POSE mode, driver aims by eye) and
  otherwise falls back to FIXED 3000 RPM, about 800 RPM too fast for 2.1 m.
- **Fix:** tilt the camera up (set `CAM_PITCH` to match, negative = up in WPILib), mount it
  lower-angle-friendly, or move the close tune point out to where the tags are visible. In
  POSE mode, auto-turn toward the hub from the fused pose instead of leaving it to the driver.
- **Confidence:** high in simulation; the real lens FOV/resolution may differ a little
  (**unverified**; see check 13 in section 6).

### 10. Turn control may stall short of the target on carpet — risk

- **Where:** `HubMath.java:218-222`, `ScoreHubCommand.java:86-88`, `Constants.java:398`.
- **What is wrong:** proportional only, no minimum output or static-friction feedforward, and
  the drive request is `OpenLoopVoltage`. At 2 deg error the request is 0.17 rad/s, which is a
  tiny module voltage; real modules may not move at all, leaving a steady aim error. The
  simulation has no friction, so the sim tests (3-4 deg tolerance) do not show this.
- **Fix:** add a small kS (minimum turn rate when |error| > tolerance), or use a heading
  controller with closed-loop velocity (`DriveRequestType.Velocity`), and tune kTurnP on the
  robot.
- **Confidence:** medium; **unverified** without driving the robot.

### 11. While the shot runs, button releases are lost; the intake roller can restart on its own — risk

- **Where:** `ScoreHubCommand.java:143-146` (`kCancelIncoming`),
  `RobotContainer.java:175-176`, `IntakeSubsystem.java:333-336`, `:476-479`, `:571-573`.
- **What is wrong:** `intakeCommand()` only sets a "requested speed" and does not clear it on end;
  the roller is actually stopped by the left trigger's `onFalse(stopRollersCommand())`. That
  stop command needs the intake, so it is refused while the shot runs. `ScoreHubCommand.end()`
  stops the storage roller but not the intake roller request.
- **Scenario:** driver is intaking (left trigger), pulls the right trigger, lets go of the left
  trigger during the shot, then lets go of the right trigger. The request is still "intake in".
  The stow (if the trigger was held > 1 s) dropped the intake below 75 % so the roller stopped,
  then `restoreAfterShot()` extends it again and the roller starts by itself with no button
  held, until left trigger or A is pressed and released. Likewise a Y press (field-centric reset)
  or a slow-mode press during the shot is silently ignored.
- **Fix:** in `ScoreHubCommand.end()` (or `retractForShot`) call `intake.stopRollers()`, or make
  `intakeCommand()` clear the request on end (`runEnd`). Consider letting Y through (it does not
  really need to cancel the shot) and tell the drivers which buttons are dead during a shot.
- **Confidence:** high on the code path; not run on the robot.

### 12. A PathPlanner pose reset does not clear "trusted pose" — risk

- **Where:** `CommandSwerveDrivetrain.java:356-360` (records the reset time only),
  `VisionSubsystem.java:198-200` (only the Y button calls `forgetTrustedPose`).
- **What is wrong:** trust means "vision agreed with the tracked pose within 0.25 m in the last
  10 s". When PathPlanner resets the pose at auto start (`resetOdom: true` in every auto), the
  pose can jump, but trust earned before the jump stays valid. If vision then disagrees by
  0.25-0.5 m (between the agree and reset thresholds), nothing refreshes or clears trust, and no
  hard reset happens because the pose is still "trusted".
- **Scenario:** robot sits disabled seeing tags (trust earned), the auto resets the pose to the
  path start which is 0.4 m from where the robot really is. For up to 10 s, POSE mode (if used)
  would pick an RPM from a pose 0.4 m wrong, and vision is only nudging it.
- **Fix:** call `vision.forgetTrustedPose()` from `resetPose`/`resetTranslation`/`resetRotation`
  (e.g. via a listener), or compare trust time with `lastPoseResetSeconds()`.
- **Confidence:** high on the code; impact is small in practice because autos do not use POSE
  mode and teleop starts > 10 s later unless vision re-agrees.

### 13. Hub sightings have no distance limit and lean on the tag's facing angle — risk

- **Where:** `VisionSubsystem.java:372-406`; `HubMath.java:146-153`, `:99-106`.
- **What is wrong:** fusion drops single tags beyond 4 m, but the hub sighting accepts any
  distance as long as ambiguity ≤ 0.2. The hub centre is found by rotating the 0.6-0.7 m
  tag-to-centre offset by the tag's solved facing angle, and the robot field position used for the
  zone check is `distance × facing error` off. Single-tag facing angles are the noisiest part of
  a solve.
- **Seen in sim:** in `ScoreHubTeleopSimTest`, "Red robot in blue's zone, facing blue's hub"
  used red hub tag 4 as a hub sighting from about 10 m away, across the whole field. The mode
  was still FIXED (correctly, out of zone), but that sighting would have set the RPM if the zone
  test had gone the other way.
- **Scenario:** robot at 5.5 m near the zone edge sees one hub tag at an angle. A 3 deg facing
  error moves the computed robot position ~0.29 m, so the mode can flicker between AUTO_AIM and
  FIXED across the zone line, and the RPM target jumps with it (which, with issue 3, can feed a
  ball too fast).
- **Fix:** cap hub-tag distance (or weight by distance), prefer the fused pose for the zone test
  when it is trusted, add a little hysteresis to the zone test, and filter the distance (e.g. a
  short moving average).
- **Confidence:** medium; size of the noise **unverified**.

### 14. RPM line is extrapolated far outside the two tuned shots; the cap is unreachable — risk

- **Where:** `HubMath.java:174-189`, `Constants.java:405-420`.
- **What is wrong:** shots in the zone range from about 1 m (1320 RPM) to 6.1 m (5400 RPM), but
  only 2.1 m and 4.1 m are tuned. Ball flight is not linear in wheel speed over that range. The
  6000 RPM cap is the Kraken's free speed; a loaded flywheel cannot reach it, and 5400 RPM is
  already near the limit on a tired battery. If the target is unreachable, the wheels never get
  within 100 RPM and the robot never feeds (only B helps).
- **Fix:** tune 4-6 distances and use an interpolating table (`InterpolatingDoubleTreeMap`),
  clamp the input distance to the tuned range, set the cap to something measured as reachable
  (e.g. 90 % of loaded speed), and show "target unreachable" on the dashboard.
- **Confidence:** high on the code; the ballistics are **unverified**.

### 15. Shooter "RPM" is motor RPM, and the follower direction is assumed — cleanup / unverified

- **Where:** `OuttakeSubsystem.java:33-57`, `:72-75`.
- **What is wrong:** no `SensorToMechanismRatio`, so every RPM constant is motor-shaft RPM; the
  comments call it shooter/wheel speed. `StrictFollower` makes the follower turn the same way as
  the leader motor, ignoring its own inversion; if the two motors face each other on one shaft
  they would need to oppose. A new `StrictFollower` object is allocated every loop
  (`:56`, `:80`, `:97`). Shooter and indexer share the same gains and the indexer reuses
  `kShooterVelocityRps` as its speed (`:84-86`), so changing the FIXED shot speed also changes
  the feed speed.
- **Fix:** document motor vs wheel RPM in the constants; confirm follower direction on the robot
  and use `Follower(id, MotorAlignmentValue...)` explicitly; make the follower request a field;
  give the indexer its own speed constant.
- **Confidence:** high on the code; mechanical side **unverified**.

### 16. Vision heading weight contradicts its comment — cleanup

- **Where:** `Constants.java:91-102`; `VisionSubsystem.java:55-56`, `:553`.
- **What is wrong:** the comments say the heading standard deviation is kept above 2π so vision
  "cannot overwrite the Pigeon". Single-tag is 8 rad (OK), but multi-tag is 1 rad (× distance
  factor), which is well below 2π. Multi-tag pictures do pull heading, slowly, and the hard
  reset (`VisionSubsystem.java:307-314`) replaces it outright.
- **Fix:** either raise the multi-tag heading value or fix the comment to say multi-tag is
  allowed to correct heading slowly.
- **Confidence:** high.

### 17. Vision code depends on a Score constant — cleanup

- **Where:** `VisionSubsystem.java:300` uses `Score.kPoseFallbackMaxAgeSeconds` to decide
  whether a hard reset is allowed.
- **What is wrong:** changing how long POSE mode trusts the pose (a scoring choice) silently
  changes when vision may reset odometry.
- **Fix:** give vision its own constant.

### 18. Small inconsistencies in the shot command — cleanup

- Slow mode halves translation but not the right-stick turn in the shot
  (`ScoreHubCommand.java:259-261`), while normal slow mode halves both (`RobotContainer.java:131`).
- `Score/InAllianceZone` shows `sightingInZone || poseInZone` (`ScoreHubCommand.java:235`), where
  `poseInZone` comes from a pose that may not be trusted, so the dashboard can say "in zone"
  while the mode is FIXED.
- The class comment says "Outside it, or when the robot cannot tell, the shot is always FIXED ...
  Inside it:" and then the sentence stops (`ScoreHubCommand.java:51-54`).
- B without the trigger feeds into a stopped shooter (`RobotContainer.java:180-182`, `:202`).
  Intended per the comments, but worth a driver note: it can jam a ball against still wheels.
- Releasing B stops **both** rollers (`stopRollersCommand`), so B pressed during intaking
  stops the intake roller even though the left trigger is still held.

### 19. No 3D sanity check on vision poses — cleanup

- **Where:** `VisionSubsystem.java:505-512`.
- **What is wrong:** the 3D estimate is flattened to 2D without checking its height or tilt. A
  solve that puts the robot 0.5 m in the air or tilted 30 deg is a bad solve and is a cheap
  filter.
- **Fix:** reject if `|z| > ~0.25 m` or roll/pitch > ~10 deg.

### 20. Auto file naming and an intake step that looks out of order — cleanup

- "Left start to Mid that collects and pass to teamside" starts with the path "Right start to
  middle ready to collect"; "RightStart to Mid collect then pass (USE THIS ONE PLAYOFFS)" starts
  with "LeftStart to Mid Ready to collect" and actually **shoots** from inside the zone at (2.24,
  1.40), it does not pass.
- In that playoff auto, `runIntakeCommand` comes **after** the "LeftMid collect to pass" path,
  so the intake roller is not running while the robot drives through the collection area (other
  autos run it before the collect path).
- **Fix:** rename the autos to match what they do, and check the order of `runIntakeCommand`.
- **Confidence:** high on the files; intent **unverified**.

### 21. Test coverage gaps — cleanup

- The three whole-shot simulation tests (`AutoAimSimTest`, `ScoreHubTeleopSimTest`,
  `PartialFieldSimTest`) are tagged `teleopSim` and excluded from `./gradlew build`
  (`build.gradle:78-81`); they only run with `./gradlew teleopSim`. A change that breaks the
  shot still passes the normal build.
- `HubMathTest` covers the maths well, but nothing tests: `VisionSubsystem.accept()` /
  `standardDeviations()` (issue 7), trust and hard-reset logic, `poseAt` timing (issue 2), the
  feed condition above target (the test at `HubMathTest.java:50` asserts the questionable
  behaviour), aim gating, the controller-mode selection (issue 5), the button interplay in
  `bindMechanismControls`, or the autos' shot RPM/heading (issue 1).
- The sim has no friction, no ball load and guessed flywheel inertia (`OuttakeSim.java:24-28`),
  and the simulated camera properties are assumptions, so "fed after X s" and "aim within 3 deg"
  in sim do not prove the robot will do the same. (In my run the sim fed after about 0.41 s at
  3000 RPM; a real loaded flywheel will be slower.)
- `AutoAimSimTest` only *requires* a correct RPM at the two tuned distances, and at the close one
  it accepts POSE mode, so it passes even though auto-aim never sees the hub there (issue 9).
- **Fix:** move the pure decision logic in `VisionSubsystem` (accept / std devs / trust /
  reset decision) into a static, hardware-free helper like `HubMath` and unit-test it; add a
  unit test for `poseAt`; consider a fast (non-real-time) variant of the sim tests in `build`.

---

## 5. Constants and tuning

"Looks" is my reading of the number and its comment: **measured** (comment says it was
measured/checked), **derived** (computed from the field map or other constants), **tuned**
(plausible value that has clearly been adjusted), **placeholder** (round number with no sign of
measurement).

| Constant | File:line | Value | Units | What it does | Looks |
|---|---|---|---|---|---|
| `CAM_XPOSE`, `CAM_YPOSE`, `CAM_HEIGHT` | Constants.java:54-56 | 1.5, 0, 19.5 | in (→ m) | Camera lens position from robot centre on the floor | measured (comment dates it) |
| `CAM_YAW`, `CAM_PITCH`, `CAM_ROLL` | Constants.java:63-65 | 0, 0, 0 | deg (→ rad) | Camera direction; yaw 0 = facing robot front | measured per comment; see issues 1 and 9 |
| `FIELD_LAYOUT` | Constants.java:84-85 | 2026 Rebuilt **welded** | – | Tag map; must match the camera's map and the event field | choice per event |
| `APRILTAG_PIPELINE_INDEX` | Constants.java:47 | 0 | – | Pipeline forced at startup; must be 3D AprilTag | config |
| `SINGLE_TAG_STD_DEVS` | Constants.java:101 | [4, 4, 8] | m, m, rad | Base trust of a one-tag pose | placeholder/tuned guess |
| `MULTI_TAG_STD_DEVS` | Constants.java:102 | [0.5, 0.5, 1] | m, m, rad | Base trust of a multi-tag pose | placeholder; see issue 16 |
| distance factor | VisionSubsystem.java:586 | `1 + d²/30` | – | Grows std devs with tag distance | placeholder |
| `MAX_SINGLE_TAG_AMBIGUITY` | Constants.java:109 | 0.2 | – | Ambiguity limit, fusion **and** hub sighting | common default |
| `MAX_SINGLE_TAG_DISTANCE_METERS` | Constants.java:115 | 4.0 | m | One tag farther than this is not fused (not applied to hub sighting) | placeholder |
| `MAX_MEASUREMENT_LATENCY_SECONDS` | Constants.java:121 | 0.5 | s | Older pictures are dropped | reasonable |
| `POSE_RESET_METERS` / `_DEGREES` | Constants.java:131, 134 | 0.5 / 15 | m / deg | Multi-tag disagreement that hard-resets the pose (when disabled or untrusted) and ends trust | placeholder |
| `POSE_AGREE_METERS` / `_DEGREES` | Constants.java:140, 143 | 0.25 / 5 | m / deg | Agreement that makes the pose "trusted" | placeholder |
| `FORWARD_BLEND_SECONDS` | Constants.java:152 | 5.0 | s | Time to ease the driver's forward back after a reset (for 180 deg) | tuned feel |
| `BLUE_HUB_TAG_IDS` / `RED_HUB_TAG_IDS` | Constants.java:158, 161 | 18-21, 24-27 / 2-5, 8-11 | – | Which tags are "our hub" | derived (match field map) |
| `kAimOffsetDegrees` | Constants.java:391 | 0.0 | deg | Yaw treated as centred | placeholder |
| `kTurnP` | Constants.java:398 | 5.0 | (rad/s)/rad | Aim turn gain | placeholder; see issue 10 |
| max turn rate | RobotContainer.java:35 | 0.75 | rot/s (4.71 rad/s) | Clamp for aim and stick turn | tuned feel |
| `kMaxShooterRpm` | Constants.java:405 | 6000 | motor RPM | Cap on the distance RPM | equals Kraken free speed; see issue 14 |
| `kCloseDistanceMeters` / `kCloseRpm` | Constants.java:411, 414 | 2.1 / 2200 | m / motor RPM | Close tuned shot | placeholder (round, untested against autos) |
| `kFarDistanceMeters` / `kFarRpm` | Constants.java:417, 420 | 4.1 / 3800 | m / motor RPM | Far tuned shot | placeholder |
| `kShooterReadyToleranceRpm` | Constants.java:427 | 100 | RPM | Feed when measured ≥ target − this (no upper limit, issue 3) | placeholder |
| `kMaxSightingAgeSeconds` | Constants.java:434 | 0.25 | s | How long a hub sighting is kept (from processing time) | placeholder; see issue 8 |
| `kPoseFallbackMaxAgeSeconds` | Constants.java:443 | 10.0 | s | POSE mode trust window; also gates vision hard reset | placeholder; see issue 17 |
| `kAllianceZoneDepthMeters` | Constants.java:452 | 158.6 in = 4.028 m | m | Zone edge from our wall | from manual per comment; matches hub face in field map (tag 26 at 4.022 m) |
| `kShooterVelocityRps` | Constants.java:348 | 50 (3000 RPM) | motor RPS | FIXED/pass shot speed, auto shot speed, **and** indexer feed speed | placeholder |
| `kP` / `kV` (outtake) | Constants.java:351, 358 | 0.7 / 0.12 | V per RPS | Shooter and indexer velocity loop | kV matches Kraken X60 (~0.12); kP untuned |
| `kShotStowDelaySeconds` | Constants.java:370 | 1.0 | s | Delay before the intake stows during a shot | tuned feel |
| `kStorageSpeed` | Constants.java:203 | 0.4 | duty | Storage roller speed while feeding | placeholder |
| `kSlowDriveScale` | Constants.java:456 | 0.5 | – | Slow translation during the shot | feel |
| Auto shot waits | `.auto` files | 1.0-1.5 s spin-up, 2-4 s feed | s | Fixed time before/while feeding | placeholder; see issue 6 |
| Sim camera | VisionSubsystem.java:162-166 | 1280×960, 75.3 deg diag, 30 FPS, 35±10 ms | – | Simulated Limelight only | assumption; compare with the real pipeline |
| Sim flywheel inertia | OuttakeSim.java:25 | 0.002 | kg·m² | Simulated spin-up time | guess (comment says so) |

---

## 6. Suggested tests and on-robot checks

### On the robot (safe, short)

1. **Which end shoots (issue 1).** With the robot disabled, look at where the ball leaves
   relative to the camera. Then, on blocks or in an open area, place the robot in our zone facing
   the hub, hold the right trigger with no balls loaded, and check it settles with the **shooter**
   pointing at the hub.
2. **Clock offset (issue 2).** Temporarily log
   `Utils.getCurrentTimeSeconds() - Timer.getFPGATimestamp()` to the dashboard. If it is not
   ~0, issue 2 is live. After the fix, push the robot past tags at walking speed and check
   `Vision/PoseOffMeters` stays small and `Vision/PoseResets` does not climb.
3. **Controller mapping (issue 5).** Boot the robot with both controllers plugged in and the DS
   connected; pull the operator's right trigger and watch `Score/Mode`. Then the driver's.
4. **Feed band (issue 3).** Hold the trigger in FIXED mode (cover the camera) until 3000 RPM,
   then uncover it at ~2.1 m. Watch `Score/TargetRpm`, `Score/ShooterRpm` and `Score/Feeding` in
   the log: today it should feed at once while ShooterRpm is well above target.
5. **Spin-up time.** From a log, measure the time from trigger to `Score/AtTargetRpm` for 2200,
   3000 and 3800 RPM, with a fresh and a tired battery. Compare with the 1.0 s auto wait.
6. **Aim accuracy (issues 8, 10).** From 2, 3 and 4 m, start 5, 15 and 30 deg off. Log
   `Vision/HubYawDegrees` and the gyro heading; check final error, overshoot, and time to settle.
   Repeat on carpet at small errors (2-3 deg) to see whether it stalls.
7. **Distance accuracy.** Tape-measure robot centre to hub centre at 1.5, 2.1, 3, 4.1 and 5 m;
   compare with `Vision/HubDistanceMeters` (and its jitter) and `Score/PoseDistanceMeters`.
8. **RPM table (issue 14).** At each of those distances, find the RPM that scores (several balls);
   replace the two-point line with a table.
9. **Aim offset.** After 6-8, if balls land consistently to one side, set `kAimOffsetDegrees`.
10. **Zone edge.** Drive slowly across x ≈ 4.0 m holding the trigger and watch `Score/Mode`
    for flicker between AUTO_AIM and FIXED (issue 13).
11. **Auto shot.** Run "Middle start shoot" and compare where the balls land at 3000 RPM with
    the teleop line's ~2400 RPM at that spot (issue 6).
12. **Intake roller after a shot (issue 11).** Hold left trigger (intake running), pull the right
    trigger for >1 s, release left trigger, release right trigger: watch whether the intake roller
    starts again when the intake goes back out.
13. **PhotonVision settings.** Confirm on the Limelight: 3D mode on, multi-tag on, the field map
    on the camera is the same (welded vs AndyMark) as `FIELD_LAYOUT`, and note the real
    resolution, FPS and latency so the sim camera can match.

### Unit / sim tests to add

- `poseAt(now)` equals `getPose()` within a few cm while the sim robot drives at 2 m/s
  (fails today if the sim clock offset is not zero; catches issue 2 either way after the fix).
- `shooterHasReachedRpm(target + 300, target)` should be **false** (change
  `HubMathTest.java:50`), plus a debounce test.
- AUTO_AIM does not feed while `|aimError| > tolerance`.
- Extract and test the `VisionSubsystem` decisions: single-tag fallback with two tags in view
  uses single-tag std devs and the 4 m limit (issue 7); hard reset only when multi-tag and
  (disabled or untrusted); trust is cleared by a pose reset (issue 12); reject a pose with
  large z or tilt (issue 19).
- A test that loads every `.auto` and checks each shot end pose: inside our zone, shooter side
  facing the hub (within a few deg), and the RPM used equals `rpmForDistance` at that spot.
- A bindings test: with the trigger held, simulate left-trigger release, then trigger release,
  and assert the intake roller request is 0 (issue 11).
- An `AutoAimSimTest` spot at 1.8-2.2 m that requires AUTO_AIM, so the close-range blind spot
  (issue 9) shows up as a failure instead of a POSE pass.
- Run the `teleopSim` tests in CI or before every deploy, since `build` does not.
