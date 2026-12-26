#include "timer.h"
#include <esp32-hal-timer.h>

static volatile bool controlTick = false;

static void IRAM_ATTR onTime() { controlTick = true; }

void startControlTimer() {
  hw_timer_t *timer = timerBegin(0, 80, true); // 80 MHz / 80: counts microseconds
  timerAttachInterrupt(timer, &onTime, true);
  timerAlarmWrite(timer, 10000, true); // 100 Hz
  timerAlarmEnable(timer);
}

bool takeControlTick() {
  if (!controlTick) return false;
  controlTick = false;
  return true;
}
