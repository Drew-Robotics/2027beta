# Log analysis is a skill and a vendored reader, not a CLI

We have no replay, so the WPILOG is an agent's whole view of a run. The agent reads it by writing its own Python against WPILib's reference parser, vendored without its one dependency at `.claude/skills/analyze-match/datalog.py`, and everything about this robot (where logs live, what the signals mean, the traps in the file) lives in the `/analyze-match` skill beside it. An agent composes a listing, a bucketed summary or a comparison in a few lines, so a tool between it and the file would only be a second thing to maintain.

## Considered Options

- **A generic five-subcommand CLI, `tools/logtool` (`pull`, `list`, `stats`, `query`, `console`), with the skill on top.** This was the decision, specified and never built. Dropped because each subcommand is a few lines over the reader, the two hand-rolled parsers written while it waited (#153's research and `.github/bench/wpilog-stats.py`) showed the missing piece was a shared reader rather than a tool, and `console` has nothing to print: the entry is declared and empty on SystemCore.
- **A CLI that knows our signal names.** A second home for our conventions, and a stale one gives a plausible answer rather than an error.
- **`robotpy-wpilog`.** It works, and it is pinned to an FRC season and to RobotPy's release schedule. The vendored file has no dependencies and no season.
- **Java `DataLogReader`.** Decodes structs for free, and puts a Gradle build of the robot project between the agent and every answer.

## Consequences

Renaming a signal is a breaking change to the skill: grep `.claude/skills/analyze-match/` when renaming one, because a stale path there reads as a signal that was never logged.

The vendored reader differs from upstream in one line beyond the removals: `getIntegerArray()` reads 8-byte integers explicitly, where upstream's `array("l")` is 4 bytes on Windows.
