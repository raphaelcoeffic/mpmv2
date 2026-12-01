// watchdog.h on the CC27xx: not armed yet (CKMD watchdog on the LF clock,
// to do); the reset reason from PMCTL
#include <driverlib/pmctl.h>

#include "watchdog.h"

void watchdog_start(uint32_t period_ms) { (void)period_ms; }

void watchdog_feed() {}

const char* reset_reason()
{
  switch (PMCTLGetResetReason()) {
    case PMCTL_RESET_POR: return "power";
    case PMCTL_RESET_PIN: return "pin";
    case PMCTL_RESET_VDDS: return "vdds";
    case PMCTL_RESET_VDDR: return "vddr";
    case PMCTL_RESET_LFXT: return "clock";
    case PMCTL_RESET_WATCHDOG:
    case PMCTL_RESET_SYSTEM:
    case PMCTL_RESET_CPU:
    case PMCTL_RESET_LOCKUP:
    case PMCTL_RESET_SWD: return "system";
    case PMCTL_RESET_SHUTDOWN_IO:
    case PMCTL_RESET_SHUTDOWN_SWD: return "wakeup";
    default: return "other";
  }
}
