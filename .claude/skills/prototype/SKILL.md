---
name: prototype
description: Build a throwaway prototype to answer a design question. Use when the user wants to sanity-check whether a state model or logic feels right, or check a number or behaviour before building it.
---

# Prototype

A prototype is **throwaway code that answers a question**. The question decides the shape.

## Pick a shape

State the question, then read [LOGIC.md](LOGIC.md): it picks the fastest runner for the question (a Python script, a throwaway JUnit test, or a simulation run).

## Rules

1. **Throwaway from day one, and clearly marked as such.** Locate the prototype code close to where it will actually be used (next to the module it's prototyping for) so context is obvious, but name it so a casual reader can see it's a prototype, not production.
2. **Trivial to run.** One command starts it: `python3 <path>`, `./gradlew test --tests <Class>`, or `./gradlew run`. No thinking required to start it.
3. **No persistence by default.** State lives in memory. Persistence is the thing the prototype is _checking_, not something it should depend on. If the question explicitly involves a file (a log, a trajectory), write a scratch file with a clear "PROTOTYPE, wipe me" name.
4. **Skip the polish.** No assertions, no error handling beyond what makes the prototype _runnable_, no abstractions. The point is to learn something fast.
5. **Surface the state.** After every step, print the full relevant state so the user can see what changed.
6. **Capture it when done.** Fold any validated decision into the real code, then capture the prototype itself as a **primary source**: commit it to a throwaway branch, out of main, and leave a context pointer to that branch on the implementation issue. Capture the answer too (the verdict and the question it settled) in the issue or a commit. The main branch keeps only the validated decision.
