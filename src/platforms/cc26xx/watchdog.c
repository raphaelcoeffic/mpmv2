// watchdog.h on the CC26xx: the WDT, MCU clock / 32 (1.5 MHz). Its first
// time-out raises its interrupt, left off in the NVIC and pending; the
// second, with the interrupt still pending, resets the chip. A feed clears
// the interrupt and reloads the counter
#include <driverlib/sys_ctrl.h>
#include <driverlib/watchdog.h>

#include "watchdog.h"

#define WDT_TICKS_PER_MS 1500

void watchdog_start(uint32_t period_ms)
{
  WatchdogUnlock();
  WatchdogReloadSet(period_ms * WDT_TICKS_PER_MS);
  WatchdogStallEnable();
  WatchdogResetEnable();
  WatchdogIntClear();
  WatchdogEnable();
}

void watchdog_feed() { WatchdogIntClear(); }

const char* reset_reason()
{
  switch (SysCtrlResetSourceGet()) {
    case RSTSRC_PWR_ON: return "power";
    case RSTSRC_PIN_RESET: return "pin";
    case RSTSRC_VDDS_LOSS: return "vdds";
    case RSTSRC_VDDR_LOSS: return "vddr";
    case RSTSRC_CLK_LOSS: return "clock";
    // The CC26x2's boot code turns warm resets (watchdog, CPU) into system
    // resets
    case RSTSRC_SYSRESET:
    case RSTSRC_WARMRESET: return "system";
    case RSTSRC_WAKEUP_FROM_SHUTDOWN: return "wakeup";
    default: return "other";
  }
}
