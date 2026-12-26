#pragma once

#include <board/board.h>

// Temporary: motor identification with the wheels off the ground. At each duty it sends battery
// voltage and 1 s of raw accelerometer samples; motor speed is the vibration frequency.
// countTurns: 20 s of the left motor at one slow duty, to count wheel turns by eye.
// Blocks. The motors must be disabled.
void runMotorTest(Board &board, bool countTurns);
