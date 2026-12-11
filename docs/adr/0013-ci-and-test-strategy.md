# One required workflow; the bench never gates

Students need a red they can trust, and there is exactly one bench Pi, so the only required check is one GitHub workflow (lint, compile, test with `--continue`) under a no-bypass ruleset, with every numeric assertion in deterministic headless JUnit. Bench-Pi jobs run in a separate workflow that is never required and skips rather than fails when the Pi is unreachable, because a gate that depends on one powered-on box teaches students to ignore red.

## Considered Options

- A required bench job: one box would gate every merge.
- Floating `2027.+` against frcmaven/development: dropped for an exact dev-build pin in #168.

## Consequences

The PR reviewer triggers on this workflow's success (`workflow_run`), so it never runs on a red build.
