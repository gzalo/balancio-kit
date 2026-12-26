#include <board/timer.h>
#include <esp32-hal-timer.h>

// Definition of controlFlag
volatile bool controlFlag = false;

void IRAM_ATTR onTime() { controlFlag = true; }

void timerInit(void) {
  // Configure the Prescaler at 80. Clock frequency at 80Mhz.
  // 80000000 / 80 = 1000000 ticks / second
  hw_timer_t *timer = timerBegin(0, 80, true);
  timerAttachInterrupt(timer, &onTime, true);

  timerAlarmWrite(timer, 10000, true); // 100 Hz
  timerAlarmEnable(timer);
}
