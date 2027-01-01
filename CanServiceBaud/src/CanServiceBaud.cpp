#include "CanServiceBaud.h"

#include <Arduino.h>

namespace canservice {

uint32_t detectCanBaudRate(const BaudDetectorCallbacks &callbacks,
                           uint32_t windowMs,
                           uint32_t fallbackBaudRate) {
  if (!callbacks.setRate || !callbacks.trafficAvailable) return 0;

  static const uint32_t rates[] = {500000UL, 250000UL};
  for (uint32_t rate : rates) {
    if (callbacks.drain) callbacks.drain(callbacks.context);
    if (!callbacks.setRate(rate, callbacks.context)) continue;

    const uint32_t started = millis();
    while (millis() - started < windowMs) {
      if (callbacks.trafficAvailable(callbacks.context)) return rate;
      delay(5);
    }
  }

  if (!callbacks.setRate(fallbackBaudRate, callbacks.context)) return 0;
  return fallbackBaudRate;
}

}  // namespace canservice
