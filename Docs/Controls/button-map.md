# Controller button map and review

What every controller button, dashboard button and autonomous step does, which motors it moves, and
where the mapping lives in the code. Written 2026-12-13 from `RobotContainer.java` on the
`quadecnm/intake_sensors_test` branch. Line numbers are for that version.

The last section lists places where the mapping is unclear or does something unexpected.

## How a button reaches a motor (short version)

1. `RobotContainer` binds a button to a **command** once, at startup: for example
   `controller.pov(kPovUp).onTrue(m_intake.retractCommand())`.
2. Every 20 ms the command scheduler reads the controller and looks for presses and releases.
3. On a press or release it starts or cancels the command, as the binding says:

   | Binding | On press | On release |
   |---|---|---|
   | `onTrue` | start the command | nothing |
   | `whileTrue` | start the command | cancel the command |
   | `onFalse` | nothing | start the command |
   | `whileFalse` | cancel the command | start the command |

4. Each command **requires** one or more subsystems (intake, outtake, drivetrain). Only one command
   can own a subsystem at a time. A new command that needs a subsystem cancels the one that has it,
   unless the one that has it refuses (the right-trigger shot does; see below).

Two things that matter for everything below:

- **Cancelling a command does not stop a motor.** A motor keeps its last setting until something
  sets a new one. That is why most "hold" bindings also have an `onFalse(stop...)`.
- **The intake roller is set through a request.** `intake()` and `reverseIntake()` only store a
  request; `syncLoop` spins the roller from it, and only once the intake is at least 75% extended.
  The request stays set until `stopRollers()` clears it, even after the command that set it ends.

## Motors

| Motor | CAN ID | Subsystem | Set by |
|---|---|---|---|
| Intake roller | 10 | Intake | `syncLoop`, from the roller request |
| Storage roller ("Rollers Motor") | 40 | Intake | `runStorage()`, `reverseStorage()`, `stopStorage()`, `stopRollers()` |
| Lead screws (left / right) | 20 / 30 | Intake | `syncLoop` (extend / retract), jog |
| Indexer (feeder) | 33 | Outtake | `index()`, `reverseIndex()`, `stopIndexer()` |
| Shooter leader / follower | 34 / 62 | Outtake | `shoot()`, `setShooterRpm()`, `stopShooter()` |
| Swerve drive | (TunerConstants) | Drivetrain | drive commands |

## Which controller

- **Driving** (sticks, left bumper, Y, SysId) is always on the **driver controller, port 0**.
- **Mechanisms** go on the **operator controller, port 1**, if both controllers are connected when
  the robot code starts, and on the driver controller otherwise (`RobotContainer.java:109-122`).
  See issue 4: this check probably always picks the driver controller.

## Driver controller (port 0)

| Input | Line | Binding | What it does | Requires |
|---|---|---|---|---|
| Left stick | 135 | default command | Drive forward/back and sideways (field-centric) | Drivetrain |
| Right stick X | 135 | default command | Turn | Drivetrain |
| Left bumper (hold) | 126 | `whileTrue` | Same drive, at `kSlowDriveScale` (50%) speed | Drivetrain |
| Y (press) | 161 | `onTrue` | Reset field-centric heading to the way the robot faces now; vision forgets its trusted pose | Drivetrain |
| Back + Y (hold) | 150 | `whileTrue` | SysId dynamic, forward | Drivetrain |
| Back + X (hold) | 152 | `whileTrue` | SysId dynamic, reverse | Drivetrain |
| Start + Y (hold) | 154 | `whileTrue` | SysId quasistatic, forward | Drivetrain |
| Start + X (hold) | 156 | `whileTrue` | SysId quasistatic, reverse | Drivetrain |
| (robot disabled) | 145 | `whileTrue` on disabled | Swerve idle, so the drive motors' neutral mode applies | Drivetrain |

The drive default command runs whenever no other command owns the drivetrain.

## Mechanism controller (port 1, or port 0 if only one controller)

| Input | Line | Binding | Press / hold | Release | Motors | Requires |
|---|---|---|---|---|---|---|
| D-pad down (press) | 172 | `onTrue` | `extend()`: request an extend; `syncLoop` moves to S2 | - | Screws | Intake |
| D-pad up (press) | 173 | `onTrue` | `retract()`: request a retract; `syncLoop` moves to S1 | - | Screws | Intake |
| Left trigger (hold) | 174 | `whileTrue` / `onFalse` | `intake()` every 20 ms: roller in (once 75% out) | `stopRollers()`: intake **and** storage roller off | 10 (+40 on release) | Intake |
| B (hold, trigger not held) | 181 | `whileTrue` / `onFalse` | `runStorage()`: storage roller forward | `stopRollers()`: intake **and** storage roller off | 40 (+10 on release) | Intake |
| B (hold, trigger not held) | 202 | `whileTrue` / `onFalse` | `index()`: indexer forward | `stopIndexer()` | 33 | Outtake |
| A (hold) | 178 | `whileTrue` / `whileFalse` | `reverseStorage()`, **but cancelled at once by line 180** (issue 1) | `stopRollers()` | 40, 10 | Intake |
| A (hold) | 180 | `whileTrue` / `onFalse` | `reverseIntake()`: roller out (once 75% out) | `stopRollers()` | 10, 40 | Intake |
| X (hold) | 200 | `whileTrue` / `whileFalse` | `reverseIndex()`: indexer backward | `stopIndexer()` | 33 | Outtake |
| X (hold) | 202 | `whileTrue` / `onFalse` | `reverseStorage()`: storage roller backward | `stopStorage()` | 40 | Intake |
| Right trigger (hold) | 191 | `whileTrue` | `ScoreHubCommand`: stow the intake after 1 s (`kShotStowDelaySeconds`), aim at the hub, spin the shooter to the RPM for the distance, then feed (indexer + storage roller). Holding B feeds at any wheel speed (2026-12-16) | Shooter, indexer, storage stop; intake goes back out if it was out | 34/62, 33, 40, screws, drive | Drivetrain, Outtake, Intake |

`ScoreHubCommand` reads the **driver** controller's sticks and left bumper itself, so the driver
keeps driving during a shot even when the operator pulls the trigger. While it runs it **refuses**
every other command that needs the drivetrain, outtake or intake (`kCancelIncoming`): D-pad, left
trigger, A, B, X, left bumper, Y and their release actions are all ignored until the trigger is
released.

Buttons with nothing bound: D-pad left/right, right bumper, both stick clicks; on the operator
controller also Y, Back and Start.

## Dashboard buttons (SmartDashboard, `RobotContainer.java:96-103`)

Only run while the robot is enabled.

| Button | Does | Requires |
|---|---|---|
| Intake/Extend | Same as D-pad down | Intake |
| Intake/Retract | Same as D-pad up | Intake |
| Intake/Stop | `stopExtension()`: stop the screws where they are | Intake |
| Intake/Jog Out, Jog In | Both screws at `kJogVolts` until cancelled; no sync or fault checks, stops only at the limit sensor | Intake |

## Autonomous named commands (`RobotContainer.java:65-88`)

PathPlanner autos refer to these by name. The name does not always match what the command does.

| Name | Actually does | Ends | Used by autos |
|---|---|---|---|
| `runIntakeCommand` | `intake()` once: roller request in | at once | all 4 |
| `stopIntakeCommand` | `stopRollers()`: intake **and** storage roller off | at once | all 4 |
| `runIntakeBackCommand` | `reverseIntake()` every 20 ms | **never** (issue 6) | none |
| `deployIntakeCommand` | `extend()` | at once | none |
| `undepolyIntakeCommand` (sic) | `retract()` | at once | none |
| `extendIntakeAndWait` | `extend()`, then wait until the move ends | when stopped | all 4 |
| `retractIntakeAndWait` | `retract()`, then wait until the move ends | when stopped | none |
| `stopStorageCommand` | `stopExtension()`: stops the **screws**, not storage | at once | none |
| `runRollersCommand` | `runStorage()`: storage roller only | at once | all 4 |
| `stopRollersCommand` | `stopStorage()`: storage roller only | at once | all 4 |
| `runIndexCommand` | `index()` | at once | all 4 |
| `stopIndexCommand` | `stopIndexer()` | at once | all 4 |
| `runOuttakecommand` | `retractForShot()`, then `shoot()` | at once | all 4 |
| `stopOuttakeCommand` | `stopShooter()`, then `restoreAfterShot()` | at once | all 4 |

`test.auto` only follows a path and uses no named commands.

## Issues found

In rough order of how much they matter on the field. None has been changed in the code.

### 1. A reverses the intake roller but not the storage roller

Lines 178 and 180 bind two `whileTrue` commands to A, and both require the intake. On a press, line
178's command starts and is then cancelled by line 180's before it ever runs. Only `reverseIntake()`
runs, and only once the intake is 75% out, so with the intake retracted A does nothing visible.
The intent is for A to reverse both rollers.

**Fix:** one command that does both, and one stop:

```java
controller.a().whileTrue(m_intake.run(() -> {
      m_intake.reverseIntake();
      m_intake.reverseStorage();
    }))
    .onFalse(m_intake.stopRollersCommand());  // Stops both the intake and storage rollers.
```

(`Commands.parallel(...)` cannot be used: WPILib refuses a parallel group whose children need the
same subsystem.)

### 2. Releasing a roller button during a shot leaves the intake roller running afterwards

1. Hold the left trigger (intake roller in).
2. Pull the right trigger to shoot. The shot cancels the intake command, but the roller request
   stays set. The intake retracts for the shot, so `syncLoop` holds the roller at 0.
3. Release the left trigger while still shooting. Its `onFalse(stopRollers)` is refused by the
   shot, so the request is never cleared.
4. Release the right trigger. If the intake was out when the shot started, it extends again, and
   once it is 75% out the roller starts spinning with no button held. It keeps going until some
   other release calls `stopRollers()` (left trigger, A or B), or the robot is disabled.

The same happens with A (roller spins outward instead).

**Possible fixes:** have `ScoreHubCommand.end()` clear the roller request unless the left trigger is
still held; or make the left-trigger command's `end()` clear the request, so cancelling it stops
the roller (and drop the `onFalse`).

### 3. Buttons that share the intake subsystem interfere with each other

Left trigger, A, B (storage half), X (storage half), D-pad up/down and the right trigger all
require the intake subsystem, so starting one cancels another. Examples:

- **Left trigger held, then tap B:** B's storage command cancels the intake command (the roller
  keeps going only because its request is still set). Releasing B runs `stopRollers()`, which
  stops the **intake roller too**, while the left trigger is still held. It does not restart until
  the trigger is pulled again.
- **B held, then release the left trigger:** the left trigger's `stopRollers()` stops the storage
  roller and cancels B's command; storage stays off while B is held.
- **D-pad while holding a roller button:** `extendCommand()` / `retractCommand()` require the
  intake, so they cancel the roller command. The rollers keep running only because of the request
  (intake roller) or because the motor keeps its last setting (storage roller).

The roller buttons and the extension don't need to exclude each other. **Possible fix:** give the
rollers their own subsystem (or make the extend/retract commands not require the intake, since
they only post a request), and give each roller button a stop that only stops its own roller.

### 4. The operator controller is probably never used

`configureBindings()` checks `DriverStation.isJoystickConnected()` once, in the `RobotContainer`
constructor. That runs before the first `DriverStation.refreshData()` (in the first robot loop), so
WPILib has no joystick data yet and both checks are very likely false. The mechanisms then always
bind to the driver controller, even with two controllers plugged in. **Check on the robot:** plug in
both controllers, restart robot code, and see which controller's D-pad moves the intake.

**Possible fix:** bind the mechanisms to the operator controller always, and if one-controller
driving is needed, bind them to both controllers, or choose with a dashboard chooser.

### 5. Single-controller collisions on X and Y

With everything on the driver controller:

- **Back + X / Start + X** (SysId) also press **X**, so the indexer and storage roller run backward
  during the SysId test.
- **Back + Y / Start + Y** (SysId) also press **Y**, which resets the field-centric heading. Both need
  the drivetrain, so whichever starts second cancels the other.

SysId is a pit procedure, so this is low risk, but it is surprising.

### 6. Auto command names that don't match what they do

- `stopRollersCommand` (auto) stops **only the storage roller**, but `stopRollersCommand()` in
  `IntakeSubsystem` (used by buttons) stops **both** rollers. Same name, different behaviour.
- `stopStorageCommand` (auto) stops the **extension screws**. No auto uses it.
- `runRollersCommand` runs only the storage roller.
- `runIntakeBackCommand` never ends. In a sequential auto it would block every step after it. No
  auto uses it yet.
- Typo: `undepolyIntakeCommand`. Casing: `runOuttakecommand`.

Renaming means editing the `.auto` files too (PathPlanner refers to them by name), so this needs
care. Unused names could be removed or fixed freely.

### 7. Roller stop names

`stopRollers()` stops both the intake and storage rollers; `stopStorage()` stops only storage. There
is no "stop only the intake roller". "Rollers" reads as "the storage rollers" (the motor 40 is named
"Rollers Motor"), which is probably how issues 1 and 3 came about. A comment on each binding, or a
rename such as `stopAllRollers()`, would make the intent clear.

### Related open item

The storage roller (motor 40) does not turn at all right now (`CLAUDE_DEBUG.md`, Open items), so
none of the storage-roller behaviour above can be seen on the robot until that is fixed.
