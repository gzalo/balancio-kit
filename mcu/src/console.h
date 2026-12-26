#pragma once

#include "remote.h"
#include "runner.h"

/// The serial port: commands of one key, and a report of the lean and the motors 10 times a second.
class Console {
public:
  Console(Board &board, balancio::Balancer &balancer, Runner &runner, Remote &remote)
      : board_(board), balancer_(balancer), runner_(runner), remote_(remote) {}

  /// Prints the keys.
  void help() const;

  /// Reports, and runs the command of a key. Call it at the end of the loop: some commands take long.
  void update(uint32_t now);

private:
  void report(uint32_t now);
  void handle(char key);
  void selectController(size_t index);
  void nextEstimator();

  Board &board_;
  balancio::Balancer &balancer_;
  Runner &runner_;
  Remote &remote_;
  bool streaming_ = false; // Every IMU sample and motor duty
  uint32_t lastReport_ = 0;
};
