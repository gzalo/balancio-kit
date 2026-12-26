#pragma once

/// Starts the 100 Hz clock of the control loop.
void startControlTimer();

/// Whether 10 ms have passed since the last time this was true.
bool takeControlTick();
