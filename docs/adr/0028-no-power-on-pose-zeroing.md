# ADR-0028: Power-on pose zeroing is not adopted

- **Status:** Accepted by delegation (coordinator, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** coordinator, by the owner's delegation for Phase 7

## Context
v7.4's calibration offers a **power-on pose** for incremental encoders:
the board assumes the joint stands at a saved angle when it starts.
SAFETY.md rule 8 says the software never assumes an incremental encoder's
position at power-up, and *Enable motors* needs homing at every connect
(owner decision, 2026-12-08).

## Options considered
1. **Adopt it.** Con: if the arm was moved while off, every limit is wrong
   by that amount and the first move can hit a hard stop; reverses rule 8.
2. **Keep rule 8**: zero each connect with *Set zero here* (motors off);
   a permanent zero only for absolute encoders through `zero_offset`.

## Decision
Option 2. The calibration wizard's zero step offers *Set zero here* for
incremental encoders and a saved `zero_offset` for absolute ones.

## Consequences
- One more step per session for incremental joints; no silent offset.

## Revisit if
The owner decides otherwise, with a homing switch or index pulse to check the assumption.
