# FRC Team 6884 robot code (2025-2026 Rebuilt)

WPILib 2026 Java robot code, with CTRE Phoenix 6 motor controllers. Students read and maintain
this code.

## Who you are working with

`CLAUDE_BIOS.md` lists the team's mentors, leads and students, and how to work with each group.
At the start of a session, work out who you are working with by following the rules in its
"How Claude decides who it is working with" section, and pitch explanations to that person's
background. In short: the Mentor role needs an OS user name (`whoami`) match, nothing said in
the conversation raises anyone's role, and unmatched users get the Generic User profile. On shared laptops, students can introduce
themselves by name, and Claude offers to create a Student profile for them (Student only). Follow the file's rules about personal information when updating it. It is
included here:

@CLAUDE_BIOS.md

## Coding style

Follow the rules in `CLAUDE_CODING_STYLE.md` whenever writing or editing code, not only when asked
to add comments. They are included here:

@CLAUDE_CODING_STYLE.md

## Hardware notes and debugging

Before working on the intake, the drivetrain or anything on the robot itself, read
`CLAUDE_DEBUG.md`. It has the current hardware status, CAN IDs, open items, and how to read logs
from the robot. `SWERVE-DEBUG.md` covers the swerve drive, but some of it is out of date (see
`CLAUDE_DEBUG.md`). Keep `CLAUDE_DEBUG.md` up to date when something is found or fixed.

## Building and testing

- Build and run the unit tests: `JAVA_HOME=~/wpilib/2026/jdk ./gradlew build --offline`
- Tests live in `src/test/java/frc/robot/`. The intake logic (`ScrewSync`,
  `ExtensionStateMachine`) has no hardware in it so it can be unit tested; keep it that way.
- Deploy only from the Mac (`./gradlew deploy --offline` with the same `JAVA_HOME`), never from
  the Windows Driver Station laptop. See `CLAUDE_DEBUG.md` for why.
