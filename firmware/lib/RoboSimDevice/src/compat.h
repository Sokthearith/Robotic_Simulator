// The few math functions the library needs, on every compiler it builds with.
//
// avr-gcc (the Arduino Mega) has no C++ standard library: no <cmath>,
// <cstdint>, <cfloat>, <cstring>, and nothing in std::. So the library only
// includes the C headers (<math.h>, <stdint.h>, <float.h>, <string.h>) and
// calls these helpers in robosim:: instead of std::isfinite, std::fabs...
// They are the compiler builtins libstdc++'s own overloads use, so the PC,
// ESP32, STM32 and RP2040 builds compute exactly what they did with std::.
//
// `double` is 32 bits on AVR: the same type as float in all but name. The
// library still keeps protocol values in double (limits, targets) and
// compares them "in double before narrowing to float"; on AVR that compare is
// a float compare, which is all the board can do. HARDWARE_ABSTRACTION.md §6.
#pragma once

#include <float.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

// <math.h> may define these as function-like macros (C99): they would turn
// robosim::isfinite(x) into nonsense. The library uses the functions below.
#undef isfinite
#undef isnan

// Put on a function whose switch maps an enum to a constant (a name, a text).
// avr-gcc turns such a switch into a table of pointers (CSWTCH), and on AVR
// every table is copied into RAM at start-up: about 90 bytes of the Mega's
// 8 KB for the library's few name lookups. As code, they cost a little flash
// instead. Elsewhere it changes nothing.
#if defined(__AVR__)
#define ROBOSIM_NO_SWITCH_TABLE __attribute__((optimize("no-tree-switch-conversion")))
#else
#define ROBOSIM_NO_SWITCH_TABLE
#endif

namespace robosim {

/// True when `double` is only as wide as float (avr-gcc's default).
constexpr bool kDoubleIsFloat = sizeof(double) == sizeof(float);

inline bool isfinite(float x) { return __builtin_isfinite(x); }
inline bool isfinite(double x) { return __builtin_isfinite(x); }
inline bool isnan(float x) { return __builtin_isnan(x); }
inline bool isnan(double x) { return __builtin_isnan(x); }
inline float fabs(float x) { return __builtin_fabsf(x); }
inline double fabs(double x) { return __builtin_fabs(x); }
inline float sqrt(float x) { return __builtin_sqrtf(x); }
inline float copysign(float magnitude, float sign) { return __builtin_copysignf(magnitude, sign); }
/// x rounded half away from zero, as a long (32 bits or more everywhere).
inline long lround(float x) {
#if defined(__AVR__)
  return __builtin_lround(x);  // avr-libc has no lroundf(); its lround() takes a float
#else
  return __builtin_lroundf(x);
#endif
}

}  // namespace robosim
