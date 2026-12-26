#pragma once

#include "remote.h"
#include "runner.h"

// The serial port: one-key commands and the running report.
class Console {
public:
  Console(Board &board, balancio::Balancer &balancer, Runner &runner, Remote &remote)
      : board_(board), balancer_(balancer), runner_(runner), remote_(remote) {}

  void help() const;
  void update(uint32_t now); // At the end of the loop: some commands block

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
