# ADR-0027: Tuned and calibrated settings are saved to the hardware profile

- **Status:** Accepted. No board flash: **by the owner** (2026-12-08). The rest
  (`GET_GAINS`, the narrow-only limits): by delegation (coordinator, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** project owner (where settings live), coordinator by delegation (the rest)

## Context
v7.4 stores gear ratio, directions, zero, limits, a power-on pose and gains
in the board's flash ("Apply & save", "Save to the board"). We keep them on
the computer: gear, direction and zero offset in the mapping or profile,
limits in the robot file, gains in the profile, sent again at every
*Enable motors* ([ADR-0015](0015-simple-arduino-api.md), SAFETY.md rule 2).
But today tuned gains are lost: the tuning panel can't save them.

## Options considered
1. **Board flash** (`SAVE_CONFIG`, NVS). Con: two sources of truth; a board
   that powers up with stale values; the host must verify everything anyway.
2. **The hardware profile on the computer**, the single source.

## Decision
Option 2 (owner, 2026-12-08). No "save to board flash" in Phase 7.
- *Save to profile* in the tuning panel writes the applied gains to the
  profile (`hw.gains.save`); *Copy as profile YAML* gives the snippet.
- The calibration wizard saves gear ratio, direction, zero offset (absolute
  encoders only), gains, servo park angles and a `calibrated: {date, steps}`
  block per joint to the profile.
- Travel limits found by calibration go to the profile as a per-joint
  `limits` override that may only **narrow** the robot file's limits; a
  wider value is refused when the profile loads.
- `GET_GAINS` (additive, v0 and `bin1`, `features: get_gains`) lets the
  panel read the device's live gains; ODrive channels return the gains the
  board last sent (CANSimple has no gain read).
- Profiles move to `hardware-profile/0.2`; 0.1 files load unchanged.

## Consequences
- Tuning and calibration survive a restart without any firmware storage.
- The generated sketch still holds no gains, limits or gear ratio.
- Follow-up: P7-T19 (`GET_GAINS` codec), P7-T20 (save), P7-T21 (firmware), P7-T25 (calibration save).

## Revisit if
Boards must run without a computer (stand-alone playback).
