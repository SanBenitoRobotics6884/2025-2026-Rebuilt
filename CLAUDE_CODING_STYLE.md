# Coding style

Rules for code in this repo, written for Claude sessions and for anyone else editing the robot
code. The code is read and maintained by high-school students, so comments should explain what
the code does and why, in plain words.

## Comments

### What gets a comment

- **Every method**, public or private, gets a javadoc comment (`/** ... */`) saying what it does.
  Include `@param` / `@return` when the meaning or units are not obvious from the name.
- **Every variable** (fields, enum values, and local variables whose purpose isn't obvious) gets a
  comment, or related variables are grouped under one block comment that covers them all.
- **Complex if statements** get a comment saying what the condition means. Complex means
  anything more than a simple comparison of two values: `&&` / `||` combinations, ternaries
  inside the condition, sign tricks, and so on.
- **Nested if statements and `if` / `else if` chains** get comments that spell out the priority
  order (which check wins when more than one matches). Nesting hides priorities that are hard
  for students to see.

### Where variable comments go

- A comment on a **single variable** goes on the same line, after it, when the whole line fits in
  about **130 characters**:

  ```java
  private int m_direction;  // +1 out, -1 in. In REALIGN, the direction the moving screw travels.
  ```

- When it doesn't fit, or one comment covers a **group** of variables, put the comment above and
  set each comment-plus-variables group off with a **blank line**:

  ```java
  /**
   * Where each screw is told to be, in rotations. In SYNCED mode both are the same value. In
   * REALIGN mode only the moving screw's target changes.
   */
  private double m_leftTarget;
  private double m_rightTarget;

  /** Current travel limits. Start as the config's; narrowed while the intake is not homed. */
  private double m_minTarget;
  private double m_maxTarget;
  ```

- Never alternate comment line, variable, comment line, variable with no blank lines between.
  It is hard to tell which comment belongs to which variable. Don't do this:

  ```java
  /** No fault (yet). */
  NONE,
  /** The two screws are further apart than the sync limit. */
  SCREWS_APART,
  ```

  Do this instead:

  ```java
  NONE,  // No fault (yet).
  SCREWS_APART,  // The two screws are further apart than the sync limit.
  ```

- The same applies inside methods: a comment that follows a line of code starts its own block,
  with a blank line before it.

### Comment wording

- Don't use `{@link ...}` in `//` comments. It only works in javadoc (`/** ... */`).
- Give units (rotations, seconds, volts, rotations per second) and sign conventions
  (positive = out) wherever a number is stored or passed.

### Priority-order example

When a chain of checks has an order that matters, number it in a comment above the chain:

```java
// Look for one problem, in priority order. The first test that matches is the one reported,
// even if later ones would match too:
//   1. SCREWS_APART, but only in SYNCED mode. In REALIGN the screws start apart on purpose.
//   2. LEFT_OFF_TARGET, then 3. RIGHT_OFF_TARGET: a screw is not where it was told to be.
//   4. NO_PROGRESS: both screws are fine, but the target has not got anywhere for too long.
Fault bad = Fault.NONE;
if (m_mode == Mode.SYNCED && Math.abs(apart) > m_config.syncFault) {
  bad = Fault.SCREWS_APART;
} else if (Math.abs(leftErr) > m_config.trackingFault) {
  ...
```

## Line length

- Keep lines to about **130 characters** at most.
