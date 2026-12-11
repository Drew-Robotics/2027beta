# Logic Prototype

A small, throwaway program that pushes a piece of logic through real cases and prints what happens. Use this when the question is about **state transitions, behaviour over time, or a number**: the kind of thing that looks reasonable on paper but only feels wrong once you push it through real cases.

## When this is the right shape

- "I'm not sure if this state machine handles the edge case where X then Y."
- "Does this command sequence actually let the robot do Y after X is interrupted?"
- "What does the loop time / current draw / heading error look like in that log?"
- "I want to feel out what the interface should look like before writing it."

## Process

### 1. State the question

Before writing code, write down what you're prototyping and the question it answers. One paragraph, at the top of the prototype (the script's docstring, the test class's comment) and printed as the first line of its output. A prototype that answers the wrong question is pure waste, so make the question explicit so it can be checked later, whether the user is watching now or returning to it AFK.

### 2. Pick the fastest runner

Use whichever answers the question soonest, not whichever is closest to production:

- **A Python script** for questions about data: a log's signals, a curve fit, a quick model of a number. Read WPILOGs from `logs/` (or copied off the robot); `.github/bench/wpilog-stats.py` is a working parser to copy from. The file stores timestamps in microseconds.
- **A throwaway JUnit test** for robot logic: a state machine, a command sequence, a follower, a kinematics question. It runs the real classes with one command (`./gradlew test --tests <Class>`) and prints state; it asserts nothing. Keep it to pure numbers where you can (Tier 1); if it needs the real `Robot`, call `HAL.initialize()` first (Tier 2, `docs/adr/0013-ci-and-test-strategy.md`).
- **A simulation run** when the question is how the robot behaves over time, or how it feels to drive: `./gradlew run` for the GUI and Driver Station, or a throwaway opmode the user can select there.

### 3. Isolate the logic in a portable module

Put the actual logic (the bit that's answering the question) in one small, pure unit that could be lifted out and dropped into the real codebase later: a Java class with no hardware, scheduler or HAL in it, or one Python function. The runner around it is throwaway; this module isn't.

The right shape depends on the question:

- **A pure step function**: `(state, input) -> state`. Good when inputs are discrete events and state is a single value.
- **A state machine**: explicit states and transitions. Good when "which inputs are even legal right now" is part of the question.
- **A small set of pure functions** over a plain data type (a record). Good when there's no implicit current state, just transformations.
- **A class with a clear method surface** when the logic genuinely owns ongoing internal state.

Pick whichever shape best fits the question being asked, *not* whichever is easiest to wire to the runner. Keep it pure: the runner calls into it; nothing flows the other direction. This is what makes the prototype useful past its own lifetime: once the question's answered, the validated step function / machine / function set lifts into the real module on its own.

### 4. Drive it through scenarios

Write the runner as a set of **scenarios**, each starting from a known initial state so it runs the same way every time: the happy path, a tricky edge case, an attempt at something that should be illegal. Print each step in **domain language** (`GLOSSARY.md`'s terms, robot units), with the full relevant state after it and what just changed.

### 5. Hand it over

Show the user the output, or run it with them. The interesting moments are when they say "wait, that shouldn't be possible" or "huh, I assumed X would be different"; those are the bugs in the _idea_, which is the whole point. If they want a new scenario, add it. Prototypes evolve.

### 6. Capture the answer and the prototype

Once the prototype has answered its question, capture the answer, then capture the prototype the way the [SKILL](SKILL.md) describes. The logic-specific mapping: the validated step function / machine / function set lifts into the real module (the decision, absorbed); the runner rides along to the throwaway branch that keeps the prototype as a primary source, and being one command, it stays trivially re-runnable there.

## Anti-patterns

- **Don't assert.** A throwaway JUnit runner prints; it doesn't go red. A prototype that needs real tests is no longer a prototype: hand it to the `tdd` skill.
- **Don't touch hardware.** The simulation or pure numbers answer the question; a real robot needs a person to enable it.
- **Don't generalise.** No "what if we wanted to support X later." The prototype answers one question.
- **Don't blur the logic and the runner together.** If the pure module reaches into the scheduler, the HAL or the test, it's no longer liftable. Keep the runner a thin shell over a pure module.
- **Don't ship the runner into production.** It is optimised for printing a scenario. The logic module behind it is the bit worth keeping.
