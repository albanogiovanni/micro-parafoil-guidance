/**
 * parafoil_guidance: empty replacement for QOCO's OS-specific timers
 * (timer_linux.c, timer_macos.c, timer_windows.c). The benchmark measures
 * time outside the solver, so QOCO's own timer is not needed.
 */

#include "timer.h"

void start_timer(QOCOTimer* timer) { (void)timer; }

void stop_timer(QOCOTimer* timer) { (void)timer; }

QOCOFloat get_elapsed_time_sec(QOCOTimer* timer)
{
  (void)timer;
  return 0;
}
