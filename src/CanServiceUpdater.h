#pragma once

#include <Arduino.h>
#include <CanServiceBoot.h>

namespace canservice {

// Standard 11-bit CAN IDs used by the CAN flashing station bridge.
constexpr uint32_t kCommandIdBase = 0x500;
constexpr uint32_t kStatusIdBase = 0x580;

// Callbacks the application supplies so the library never touches the CAN driver.
struct UpdaterCallbacks {
  // Transmit a standard (11-bit) data frame. Return true on success.
  bool (*send)(uint32_t id, const uint8_t *data, uint8_t length, void *ctx) = nullptr;
  // Switch the CAN driver: active=true means normal mode (acknowledge and
  // transmit), active=false means the application's usual mode. Return true
  // on success. Called from onFrame() and poll() on the caller's task.
  bool (*setServiceMode)(bool active, void *ctx) = nullptr;
  void *ctx = nullptr;
};

// In-application CAN updater speaking the same protocol as the retained
// GenericProgrammer factory updater:
// - listens for the public service sequence (CanServiceBoot RequestReceiver)
// - once unlocked, answers command ID 0x500+node on status ID 0x580+node
// - writes the image to the OTA slot not currently running (works from app0
//   or app1), then reboots into it after a successful END
// - relocks after 2 min without an upload, 10 s without transfer traffic,
//   or 10 min absolutely; reset also relocks
class CanServiceUpdater {
 public:
  bool begin(uint8_t node, const UpdaterCallbacks &callbacks);

  // Feed every received frame from one serialized receive context. Returns
  // true when the frame belonged to the service protocol and was consumed.
  bool onFrame(uint32_t id, bool extended, bool remote, const uint8_t *data, uint8_t length);

  // Call from loop(): handles service timeouts and the post-update reboot.
  void poll();

  bool serviceActive() const { return _serviceActive; }
  bool updating() const { return _inProgress; }
  bool rebootPending() const { return _rebootPending; }
  uint32_t requestId() const { return kAuthIdBase | _node; }
  uint32_t commandId() const { return kCommandIdBase + _node; }
  uint32_t statusId() const { return kStatusIdBase + _node; }

 private:
  static constexpr size_t kBlockBytes = 100;

  bool beginUpdate(uint32_t imageSize);
  bool writeUpdate(const uint8_t *data, size_t length);
  bool finalizeUpdate();
  void abortUpdate();
  void handleCommand(const uint8_t *data, uint8_t length);
  void rejectBlock(uint8_t reason);
  void sendStatus(uint8_t code, uint8_t info0 = 0, uint8_t info1 = 0, int info2 = -1);
  void lock(const char *reason);
  void log(const char *message);

  RequestReceiver _receiver;
  UpdaterCallbacks _callbacks;
  uint8_t _node = 0;
  bool _ready = false;
  bool _serviceActive = false;
  uint32_t _serviceStarted = 0;
  uint32_t _lastActivity = 0;

  bool _inProgress = false;
  size_t _expectedSize = 0;
  size_t _bytesWritten = 0;
  uint8_t _expectedSeq = 0;
  bool _blockMode = false;
  bool _blockFailed = false;
  uint8_t _blockBuffer[kBlockBytes] = {};
  size_t _blockLength = 0;
  uint8_t _blockFrameSeq = 0;
  uint16_t _blockSeq = 0;
  uint32_t _remainingBytes = 0;

  bool _rebootPending = false;
  uint32_t _rebootAtMs = 0;
};

}  // namespace canservice
