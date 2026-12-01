#pragma once

#include <stdint.h>

// Chip watchdog: a reset when watchdog_feed() stops coming for period_ms
// (CC26xx: between period_ms and twice that). Stopped while a debugger halts
// the CPU. Fed from the foreground (a main loop, the blocking loops), not from
// an interrupt: a CPU stuck on the bus or spinning on a register gets reset
// too. A no-op where a platform has none yet (CC27xx)
void watchdog_start(uint32_t period_ms);
void watchdog_feed();

// Why the chip last started, a short word: "power", "pin", "system" (the
// watchdog among others), "vdds", "vddr", "clock", "wakeup" or "other"
const char* reset_reason();
