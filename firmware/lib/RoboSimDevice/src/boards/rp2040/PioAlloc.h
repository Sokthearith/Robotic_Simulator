// PioAlloc: finds a PIO block and a state machine for a PIO program, loading
// the program once per block and sharing it between every user on that block
// (internal to the RP2040 port).
//
// The RP2040 has 2 PIO blocks, each with 4 state machines and 32 instructions
// of program memory. Several encoders (or several step generators) share one
// copy of their program; each needs its own state machine.
// Call only from setup() on core 0 (the table isn't locked).
#pragma once

#if !defined(ARDUINO_ARCH_RP2040)
#error "boards/rp2040 builds only for an RP2040 (PlatformIO env rp2040_pico)"
#endif

#include <hardware/pio.h>

namespace robosim {
namespace rp2040 {

/// Where one program is loaded: its offset in each PIO block, -1 if not.
struct PioProgramSlots {
  int offset[NUM_PIOS];
  PioProgramSlots() {
    for (int& o : offset) {
      o = -1;
    }
  }
};

/// Claims a free state machine on a block that already holds `program`, or
/// else on a block with room to load it (then loads it). false: no block has
/// both a free state machine and the program or room for it.
inline bool claimPioStateMachine(const pio_program_t& program, PioProgramSlots& slots, PIO* pio_out,
                                 uint* sm_out, uint* offset_out) {
  // First pass: a block that has the program; second pass: one with room.
  for (int pass = 0; pass < 2; ++pass) {
    for (uint i = 0; i < NUM_PIOS; ++i) {
      PIO pio = pio_get_instance(i);
      const bool loaded = slots.offset[i] >= 0;
      if (loaded != (pass == 0)) {
        continue;
      }
      if (!loaded && !pio_can_add_program(pio, &program)) {
        continue;
      }
      const int sm = pio_claim_unused_sm(pio, false);
      if (sm < 0) {
        continue;
      }
      if (!loaded) {
        slots.offset[i] = static_cast<int>(pio_add_program(pio, &program));
      }
      *pio_out = pio;
      *sm_out = static_cast<uint>(sm);
      *offset_out = static_cast<uint>(slots.offset[i]);
      return true;
    }
  }
  return false;
}

}  // namespace rp2040
}  // namespace robosim
