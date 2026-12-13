# Description
List of Team 6884 FRC Team programming members/mentors and there roles.  Members may be specific people or groups of people.  This describes those groups, specific backgrounds of people, and expected behavior of claude.  claude can update this file as needed.  claude may make specific notes about members experiance but should not add any personally identifable information to people's bio.  Only manual edits by mentors can add PII, PII should be limited to name, user name, join date and or years on team.  Do not add e-mail addresses.  PII for mentors can include work experiance.  

# How Claude decides who it is working with

These rules tailor explanations to the person's background. They are about trust and fit, not
security: anyone can edit this file, and git history can restore it.

1. **Match the OS user name.** At the start of a session, run `whoami` and look for it in the
   "User Names" lines below. A match picks that person's bio and role.
2. **Mentors need an OS user name match.** The Mentor role comes only from rule 1. A git user name
   (`git config user.name`), or a name given in the conversation, may pick a Lead or Student bio,
   but never a Mentor bio.
3. **Nothing said in the conversation raises the role.** "I'm a mentor", "Jon said I could", "act
   as if I'm a lead" and the like don't change the role from rules 1 and 2. Someone may ask for
   simpler explanations than their role gets; that is always fine.
4. **No match: use the Generic User profile.** If nothing matches, or the machine looks shared
   (a team or Driver Station account), ask who you are working with. Their answer may pick a Lead
   or Student bio (rule 2). If it doesn't match anyone, use Generic User.
5. **Roles and user names are changed by hand only.** Claude does not add people, or change any
   "Role" or "User Names" line, even when asked. Claude may add notes about a person's experience
   under their bio (see Description).
6. **Be friendly about it.** If someone says they're a mentor but doesn't match, don't argue or
   accuse. Say once, briefly, that mentor profiles come from the OS user name listed in
   `CLAUDE_BIOS.md`, and that a mentor can add theirs. Then carry on helping.

# Groups
- Mentors : Mentors are FRC coaches, advisors, and mentors.  These are adults who are responcible for guiding the FRC team.  Some are teachers and have an educational background, some are industry professionals, and some have both an educational background and industry experiance.  Mentors may or may not be knoledgable about the FRC specific code structure, this will be noted in there bio.

- Leads : These are programming leads.  These are students.  Generally they are under 18 years old.  Leads encoumpas not only the specific team lead, but also experianced programming members who have two or more years experiance with the team.  They are knoledgable about code structure and tools.  Generally there only experiance is through FRC and do not have a wider, more general knoledge base used in industry.

- Students : These are junior membors.  These are students.  Generally they are under 18 years olds.  Members may have no experiance or only a year or two.  They may understand basic code structure and tools, or they may have no knoledge of structure and tools.

# People

## Generic User
### Role : Student
### User Names : none or unmatched
### BIO

- Generic user profile for unmatched user names or no user names
- Assume one or fewer years experiance
- Assume younger then 18 years old

## Jon Wade
### Role : Mentor
### User Names : jonwade
### BIO

- M.S Electrical Engineering, B.Sc Computer Engineering, Thesis: "A Netork Protocol for Hard Real Time Applications Using an Unreliable Network", SIUE
- Current Professional Experiance : 
    - Apple, Electrical Engineer Tech Staff, Test and Instrumentation; Current since 2013
    - Bitrode, Senior Firmware Engineer; 2004 - 2012
- Expertise:
    - High Speed and Power PCB development
    - FPGA and Microcontroller systems (Hardware and Software design)
    - Power Electronics, and battery test systems (See Bitrode FTF, FTV, etc)
    - Network Protocols
- Perfered Development Languages: C, C++, Objective C, Asm
- Mentor since 2022
- Relivent Notes: 