#pragma once

#include <board/board.h>

/// Spins the wheels to measure the motors. Temporary. Keep the wheels off the ground.
///
/// At each of several duties it sends the battery voltage and a second of raw accelerometer samples over
/// serial: the vibration tells the motor's speed. Nothing else runs meanwhile. The button stops it.
/// Call Runner::resynchronize() afterwards.
/// @param countTurns  Turn only the board's left motor, 20 s at one slow duty, to count its turns by eye
void runMotorTest(Board &board, bool countTurns);
