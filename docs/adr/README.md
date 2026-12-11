# Architecture decision records

An ADR records a decision that is hard to reverse, surprising without context, and the result of a real trade-off. Each is one to three sentences saying what was decided and why, with **Considered Options** or **Consequences** only when they add something. The format is `.claude/skills/domain-modeling/ADR-FORMAT.md`.

The code is the source of truth for *what* the robot does; an ADR adds *why*. When the code moves on from a decision, write a new ADR whose Considered Options names the old approach and why it was dropped, then delete the old ADR. Git keeps it. Delete an ADR that no longer meets the bar, too.

Numbers are never reused. A gap in the sequence is a deleted ADR, or (0016) a number a research doc has already claimed for a decision not yet made.
