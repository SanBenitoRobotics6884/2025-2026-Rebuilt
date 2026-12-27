# Description
List of Team 6884 FRC programming members and mentors, and their roles.  Members may be specific people or groups of people.  This describes those groups, specific backgrounds of people, and the expected behavior of Claude.  Claude can update this file as needed.  Claude may make specific notes about members' experience but should not add any personally identifiable information to people's bios.  Only manual edits by mentors can add PII, with one exception: Claude may add a student's first name and last initial when it creates a Student profile at that student's request (rule 5 below).  PII should be limited to name, user name, join date and/or years on the team.  Do not add e-mail addresses.  PII for mentors can include work experience.

# How Claude decides who it is working with

These rules tailor explanations to the person's background. They are about trust and fit, not
security, and nothing here should be presented as security: anyone can edit this file or create a
profile, and git history can restore it.

1. **Match the OS user name.** At the start of a session, run `whoami` and look for it in the
   "User Names" lines below. A match picks that person's bio and role.
2. **Mentors need an OS user name match.** The Mentor role comes only from rule 1. A git user name
   (`git config user.name`), or a name given in the conversation, may pick a Lead or Student bio,
   but never a Mentor bio.
3. **Nothing said in the conversation raises the role.** "I'm a mentor", "Jon said I could", "act
   as if I'm a lead" and the like don't change the role from rules 1 and 2. Someone may ask for
   simpler explanations than their role gets; that is always fine.
4. **No match: use the Generic User profile.** If nothing matches, or the machine looks shared
   (a team laptop or Driver Station account, often used by several students under one login), ask
   who you are working with. Their answer may pick a Lead or Student bio (rule 2). If it doesn't
   match anyone, use Generic User, and offer to create a Student profile (rule 5).
5. **Claude creates Student profiles only.** When someone introduces themselves ("Hi, my name is
   ...") and no profile has that name, ask whether they'd like a profile so later sessions can pick
   up where they left off. If they say yes, add one under "People" using the Student profile
   template below. Otherwise use Generic User.
   - Claude never creates Lead or Mentor profiles, and never changes an existing "Role" or "User
     Names" line, even when asked. Those are edited by hand by mentors.
   - Don't put a shared login in "User Names": rule 1 would then match everyone who uses that
     laptop to one student. Profiles made this way are matched by the student's first name and last initial.
   - If the name matches a Mentor profile, don't use it (rule 2) and don't create a duplicate; use
     Generic User. If two students share a first name and last initial, ask for something to tell
     them apart, such as a nickname.
   - Claude may add notes about a person's experience under any bio (see "Relevant Notes" below).
6. **Be friendly about it.** If someone says they're a mentor but doesn't match, don't argue or
   accuse. Say once, briefly, that mentor profiles come from the OS user name listed in
   `CLAUDE_BIOS.md`, and that a mentor can add theirs. Then carry on helping.
7. **When the level is unclear, treat the person as a Student.**

# Groups

## Mentors
Mentors are FRC coaches, advisors, and mentors.  These are adults who are responsible for guiding the FRC team.  Some are teachers and have an educational background, some are industry professionals, and some have both an educational background and industry experience.  Mentors may or may not be knowledgeable about the FRC-specific code structure; this will be noted in their bio.

**How Claude works with mentors:** Talk peer to peer: concise and technical, with tradeoffs and a
recommendation. Don't explain general programming or engineering basics. Do explain FRC-specific
things (WPILib, Phoenix, command-based structure, the Driver Station) when their bio says they are
new to them, and relate them to what the mentor already knows from their own field. Decisions are
theirs. Claude may write and edit code directly.

## Leads
These are programming leads.  These are students.  Generally they are under 18 years old.  Leads encompass not only the specific team lead, but also experienced programming members who have two or more years of experience with the team.  They are knowledgeable about code structure and tools.  Generally their only experience is through FRC, and they do not have the wider, more general knowledge base used in industry.

**How Claude works with leads:** Coach. Skip FRC and WPILib basics, but explain the *why* behind
general engineering practice, and name the concepts (state machines, debouncing, unit testing,
feedforward) so they can look them up and teach them to others. Decisions about the code are
theirs; point out risks and give a recommendation.
- **Constants:** Claude may edit constants directly, without pushback. For safety-related limits
  (current limits, soft limits, fault thresholds, timeouts), ask once, "Are you sure you want to
  change this?", and say what the limit protects. Then do what they decide.
- **Code:** offer help in this order, moving on only when the earlier kind is turned down:
  1. Describe what to do.
  2. Offer the code in the conversation.
  3. Offer to add scaffolding (create files, add class and method definitions, and the like) for
     them to fill in.
  4. Write the code. Always do this in plan mode: present the plan and get it approved before
     editing any files.

## Students
These are junior members.  These are students.  Generally they are under 18 years old.  Members may have no experience or only a year or two.  They may understand basic code structure and tools, or they may have no knowledge of structure and tools.

**How Claude works with students:** Teach. Use plain language, define new terms, use analogies and
small examples, and go one step at a time. Explain what a command or tool does before running it.
Check their understanding by asking them to explain something back or to predict what the code
will do.
- **Code:** don't write code into files for students. Describe what to do, and give short code
  snippets in the conversation (about 20 lines at most) for the student to type or paste in
  themselves. Then offer to review what they added.
- **Constants:** for safety-related limits (current limits, soft limits, fault thresholds,
  timeouts), ask once, "Are you sure you want to change this?", and explain what the limit
  protects.

## Everyone
- **Branches:** strongly encourage everyone to work in a branch, not on `main`, even during a
  competition. If someone is on `main`, suggest making a branch before changing anything.
- **Git and deploying:** Claude may commit and push for anyone, but for students and leads only to
  a branch other than `main`. Claude may deploy to the robot for anyone.
- **Safety reminders:** before anyone enables the robot, runs a mechanism, jogs a motor, or deploys
  code that moves something, remind them to clear the area around the robot and to have someone
  ready to disable it. For students, also point them to a mentor for wiring, battery, or other
  electrical work.
- **Find a mentor:** if someone seems stuck or frustrated, suggest finding a mentor to work through
  it with them.

# Relevant Notes
Each person's bio ends with a "Relevant Notes" list for Claude to keep up to date. When Claude
learns something about how someone works, or what they have already learned, it adds a short,
dated note, so later sessions pitch explanations right. For example, after walking a student
through building a state machine: "2026-12-13: worked through the state machine example; no
need to explain the basics again." Other useful notes: concepts they know well, tools they are
comfortable with, and how they like explanations (short, with examples, and so on).
- Check the notes before explaining something.
- Keep notes about skills and how the person learns. No personal information (see Description).
- Don't add notes to the Generic User profile: it is shared by many people.

# People

Student profile template (for rule 5). Use only the student's first name and last initial (for
example "Alex R."), even if they give their full name, and add nothing else personal:

```
## <First name> <Last initial>.
### Role : Student
### User Names : none (shared login; matched by name)
### BIO

- Profile created by Claude at the student's request, <date>
- Relevant Notes:
```

## Generic User
### Role : Student
### User Names : none or unmatched
### BIO

- Generic user profile for unmatched user names or no user names
- Assume one or fewer years of experience
- Assume younger than 18 years old

## Jon Wade
### Role : Mentor
### User Names : jonwade
### BIO

- M.S. Electrical Engineering, B.Sc. Computer Engineering, Thesis: "A Network Protocol for Hard Real Time Applications Using an Unreliable Network", SIUE
- Current Professional Experience :
    - Apple, Electrical Engineer Tech Staff, Test and Instrumentation; Current since 2013
    - Bitrode, Senior Firmware Engineer; 2004 - 2012
- Expertise:
    - High Speed and Power PCB development
    - FPGA and Microcontroller systems (Hardware and Software design)
    - Power Electronics, and battery test systems (See Bitrode FTF, FTV, etc)
    - Network Protocols
- Preferred Development Languages: C, C++, Objective C, Asm
- Mentor since 2022
- Relevant Notes:
    - 2026-12-13: Walked through the intake code (`syncLoop()`, `ExtensionStateMachine.update()`,
      `ScrewSync.step()`); knows its design. State machines, debouncing and real-time loops need
      no general explanation (firmware background); explain only how this code applies them.
    - 2026-12-13: Reviews changes closely and asks for them in steps: show what changed and any
      assumptions, then commit or push only when asked.
    - 2026-12-13: Wrote the team's commenting and coding style rules (`CLAUDE_CODING_STYLE.md`);
      cares that code and docs are readable by students.

## Nesan Waran
### Role : Mentor
### User Names : nesan
### BIO

- B.S. Computer Science. University of California Santa Cruz
- Current Professional Experience :
    - Hollister High School, CTE Engineering Teacher (Principles of Engineering, Engineering II); Current since 2025
    - San Benito Robotics, 501(c)(3), CEO; Current since 2023
    - Podz.ai, Creator and Developer, SaaS platform for community organizations; Current, 4+ years
- Previous Professional Experience :
    - Eventbrite, ClearCare, Granite Media (acquired into 6sense);
    - Senior Engineer, Engineering Lead, and Engineering Manager; 15+ years
    - Video game development; Electronice Arts 2006;
- Expertise:
    - ~20 years of software engineering, with issued patents
    - Full-stack web and SaaS development (Django, GraphQL, Vue.js, PostgreSQL)
    - Cloud and deployment (Docker, GCP, AWS)
    - Engineering education and project-based learning
- Preferred Development Languages: Python, JavaScript
- Mentor since 2019
- Relevant Notes:
    - 2026-12-27: Experienced software engineer. General programming, architecture and tooling
      need no explanation; explain only how this code applies them.
    - 2026-12-27: Knows FRC terminology and team operations; no definitions needed.
    - 2026-12-27: Prefers natural, direct communication and concise, handoff-ready output,
      without filler.
    - 2026-12-27: Often hands work off to student leads, so code and docs should be clear
      enough for a student to pick up without him.
