---
name: implement
description: "Implement a piece of work based on a spec or set of tickets."
disable-model-invocation: true
---

Implement the work described by the user in the spec or tickets.

If the user passes a ticket reference, fetch it (and its spec, if any) from the issue tracker and state its title before starting. If the reference is ambiguous, ask.

Call the Skill tool with "tdd" where possible, at pre-agreed seams.

Compile regularly (`./gradlew compileJava compileTestJava`), run single test classes regularly (`./gradlew test --tests <Class>`), and run `./gradlew build` once at the end: it is what CI runs (with `--continue`), so spotless, checkstyle, PMD, SpotBugs and the full test suite all have to pass. `./gradlew spotlessApply` fixes formatting.

Once done, commit your work to the current branch.

Then call the Skill tool with "code-review" to review the work. Commit any fixes on top.
