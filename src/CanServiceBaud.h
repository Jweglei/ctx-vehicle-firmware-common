#pragma once

#include <stdint.h>

namespace canservice {

struct BaudDetectorCallbacks {
  bool (*setRate)(uint32_t baudRate, void *context) = nullptr;
  bool (*trafficAvailable)(void *context) = nullptr;
  void (*drain)(void *context) = nullptr;
  void *context = nullptr;
};

// Tries 500 kbit/s and 250 kbit/s, then applies fallbackBaudRate.
// The caller owns CAN initialization and listen-only/normal mode.
uint32_t detectCanBaudRate(const BaudDetectorCallbacks &callbacks,
                           uint32_t windowMs = 600,
                           uint32_t fallbackBaudRate = 500000);

}  // namespace canservice
