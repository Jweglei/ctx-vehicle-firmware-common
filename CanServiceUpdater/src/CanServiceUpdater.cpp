#include "CanServiceUpdater.h"

#include <Update.h>
#include <esp_ota_ops.h>

namespace canservice {
namespace {

// Protocol (identical to the GenericProgrammer factory updater):
//   BEGIN: [0x01][size LE32]
//   DATA : [0x02][seq][len<=5][data...]
//   END  : [0x03]
//   ABORT: [0x04]
//   STATE: [0x05]
//   BLOCK_BEGIN: [0x06][size LE32][version=1], ACK [0x10,0x25,100]
//   BLOCK_DATA: [0x07][frame seq][len<=5][data...], no per-frame ACK
//   BLOCK_COMMIT: [0x08][block seq LE16][CRC32 LE32]
//     ACK [0x10,0x26,next block seq LE16]; blocks are 100 bytes except the last.
constexpr uint8_t kCmdBegin = 0x01;
constexpr uint8_t kCmdData = 0x02;
constexpr uint8_t kCmdEnd = 0x03;
constexpr uint8_t kCmdAbort = 0x04;
constexpr uint8_t kCmdStatus = 0x05;
constexpr uint8_t kCmdBlockBegin = 0x06;
constexpr uint8_t kCmdBlockData = 0x07;
constexpr uint8_t kCmdBlockCommit = 0x08;

constexpr uint8_t kStatusOk = 0x10;
constexpr uint8_t kStatusError = 0x11;
constexpr uint8_t kStatusBusy = 0x12;
constexpr uint8_t kStatusState = 0x13;

constexpr uint32_t kAbsoluteTimeoutMs = 600000;
constexpr uint32_t kIdleWithoutUploadMs = 120000;
constexpr uint32_t kIdleDuringTransferMs = 10000;
constexpr uint32_t kRebootDelayMs = 2500;

uint32_t blockCrc32(const uint8_t *data, size_t length) {
  uint32_t crc = 0xffffffff;
  for (size_t i = 0; i < length; ++i) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320 : 0);
    }
  }
  return crc ^ 0xffffffff;
}

uint32_t readLe32(const uint8_t *bytes) {
  return static_cast<uint32_t>(bytes[0]) | (static_cast<uint32_t>(bytes[1]) << 8) |
         (static_cast<uint32_t>(bytes[2]) << 16) | (static_cast<uint32_t>(bytes[3]) << 24);
}

}  // namespace

void CanServiceUpdater::log(const char *message) {
  Serial.print("[can-update] ");
  Serial.println(message);
}

bool CanServiceUpdater::begin(uint8_t node, const UpdaterCallbacks &callbacks) {
  _ready = false;
  _serviceActive = false;
  _inProgress = false;
  _rebootPending = false;
  if (!callbacks.send || !callbacks.setServiceMode) {
    log("disabled: send and setServiceMode callbacks are required");
    return false;
  }
  const esp_partition_t *running = esp_ota_get_running_partition();
  const esp_partition_t *next = esp_ota_get_next_update_partition(nullptr);
  if (!running || !next || next->type != ESP_PARTITION_TYPE_APP ||
      next->address == running->address) {
    log("disabled: no inactive OTA partition available for updates");
    return false;
  }
  const esp_err_t result = _receiver.beginPublic(node);
  if (result != ESP_OK) {
    Serial.printf("[can-update] disabled: invalid node configuration (%s)\n",
                  esp_err_to_name(result));
    return false;
  }
  _node = node;
  _callbacks = callbacks;
  _ready = true;
  Serial.printf("[can-update] ready: node %u, running %s, updates go to %s\n",
                node, running->label, next->label);
  return true;
}

void CanServiceUpdater::sendStatus(uint8_t code, uint8_t info0, uint8_t info1, int info2) {
  if (!_serviceActive) return;
  uint8_t data[4] = {code, info0, info1, static_cast<uint8_t>(info2 < 0 ? 0 : info2)};
  if (!_callbacks.send(statusId(), data, info2 < 0 ? 3 : 4, _callbacks.ctx)) {
    log("status send failed");
  }
}

bool CanServiceUpdater::beginUpdate(uint32_t imageSize) {
  if (_inProgress) return false;
  const esp_partition_t *running = esp_ota_get_running_partition();
  const esp_partition_t *next = esp_ota_get_next_update_partition(nullptr);
  if (!running || !next || next->address == running->address) {
    log("begin failed: no inactive OTA partition");
    return false;
  }
  const bool sizeKnown = imageSize > 0 && imageSize != UPDATE_SIZE_UNKNOWN;
  if (sizeKnown && imageSize > next->size) {
    log("begin failed: image larger than OTA partition");
    return false;
  }
  if (!Update.begin(sizeKnown ? imageSize : UPDATE_SIZE_UNKNOWN, U_FLASH)) {
    Serial.printf("[can-update] begin failed: %s\n", Update.errorString());
    return false;
  }
  _inProgress = true;
  _expectedSize = sizeKnown ? imageSize : 0;
  _bytesWritten = 0;
  return true;
}

bool CanServiceUpdater::writeUpdate(const uint8_t *data, size_t length) {
  if (!_inProgress) return false;
  // Update.write takes a non-const pointer but does not modify the buffer.
  const size_t written = Update.write(const_cast<uint8_t *>(data), length);
  if (written != length) {
    Serial.printf("[can-update] write failed: %s\n", Update.errorString());
    return false;
  }
  _bytesWritten += written;
  return true;
}

bool CanServiceUpdater::finalizeUpdate() {
  if (!_inProgress) return false;
  if (_expectedSize > 0 && _bytesWritten != _expectedSize) {
    log("finalize failed: image size mismatch");
    abortUpdate();
    return false;
  }
  // end(true) validates the image and sets it as the boot partition.
  if (!Update.end(true)) {
    Serial.printf("[can-update] finalize failed: %s\n", Update.errorString());
    return false;
  }
  _inProgress = false;
  _expectedSize = 0;
  return true;
}

void CanServiceUpdater::abortUpdate() {
  if (_inProgress) Update.abort();
  _inProgress = false;
  _expectedSize = 0;
  _bytesWritten = 0;
  _blockMode = false;
  _blockFailed = false;
  _blockLength = 0;
}

void CanServiceUpdater::rejectBlock(uint8_t reason) {
  // Latch the first error; the remaining frames in this burst must not be written.
  if (_blockFailed) return;
  _blockFailed = true;
  Serial.printf("[can-update] block rejected, code %u\n", reason);
  sendStatus(kStatusError, reason);
}

void CanServiceUpdater::lock(const char *reason) {
  abortUpdate();
  _serviceActive = false;
  Serial.printf("[can-update] service locked: %s\n", reason);
  if (!_callbacks.setServiceMode(false, _callbacks.ctx)) {
    log("could not restore CAN mode; restarting");
    delay(50);
    ESP.restart();
  }
}

bool CanServiceUpdater::onFrame(uint32_t id, bool extended, bool remote,
                                const uint8_t *data, uint8_t length) {
  if (!_ready) return false;
  if (!_serviceActive) {
    const RequestResult result = _receiver.onFrame(id, extended, remote, data, length);
    if (result == RequestResult::Accepted) {
      if (!_callbacks.setServiceMode(true, _callbacks.ctx)) {
        log("service entry refused: CAN mode switch failed");
        _callbacks.setServiceMode(false, _callbacks.ctx);
        return true;
      }
      _serviceActive = true;
      _serviceStarted = _lastActivity = millis();
      log("service unlocked by public sequence; updates are not authenticated");
      return true;
    }
    return extended && id == requestId();
  }
  // Unlocked: further request frames are consumed and ignored.
  if (extended) return id == requestId();
  if (id != commandId()) return false;
  if (remote || !data || length < 1 || length > 8) return true;
  _lastActivity = millis();
  handleCommand(data, length);
  return true;
}

void CanServiceUpdater::handleCommand(const uint8_t *data, uint8_t length) {
  const uint8_t cmd = data[0];
  switch (cmd) {
    case kCmdBegin:
    case kCmdBlockBegin: {
      const bool blockMode = cmd == kCmdBlockBegin;
      if (blockMode && (length != 6 || data[5] != 1)) {
        sendStatus(kStatusError, 0x0a);
        return;
      }
      if (length < 5) {
        sendStatus(kStatusError, 0x01);
        return;
      }
      if (_inProgress) {
        sendStatus(kStatusBusy, 1);
        return;
      }
      const uint32_t imageSize = readLe32(data + 1);
      if (blockMode && imageSize == 0) {
        sendStatus(kStatusError, 0x01);
        return;
      }
      if (!beginUpdate(imageSize)) {
        sendStatus(kStatusError, 0x02);
        return;
      }
      _expectedSeq = 0;
      _blockMode = blockMode;
      _blockFailed = false;
      _blockLength = 0;
      _blockFrameSeq = 0;
      _blockSeq = 0;
      _remainingBytes = imageSize;
      Serial.printf("[can-update] update started, expected bytes: %lu\n",
                    static_cast<unsigned long>(imageSize));
      sendStatus(kStatusOk, blockMode ? 0x25 : 0x21,
                 blockMode ? static_cast<uint8_t>(kBlockBytes) : 0);
      break;
    }
    case kCmdBlockData:
    case kCmdBlockCommit: {
      if (!_blockMode || !_inProgress) {
        sendStatus(kStatusError, 0x04);
        return;
      }
      if (_blockFailed) return;
      if (cmd == kCmdBlockData) {
        const uint8_t chunk = data[2];
        if (length < 4 || chunk == 0 || chunk > 5 || length != 3 + chunk ||
            _blockLength + chunk > kBlockBytes || _blockLength + chunk > _remainingBytes) {
          rejectBlock(0x0b);
          return;
        }
        if (data[1] != _blockFrameSeq) {
          rejectBlock(0x0c);
          return;
        }
        memcpy(_blockBuffer + _blockLength, data + 3, chunk);
        _blockLength += chunk;
        ++_blockFrameSeq;
        return;
      }
      const size_t expectedLength =
          _remainingBytes < kBlockBytes ? _remainingBytes : kBlockBytes;
      const uint16_t sequence = static_cast<uint16_t>(data[1]) |
                                (static_cast<uint16_t>(data[2]) << 8);
      if (length != 7 || sequence != _blockSeq || expectedLength == 0 ||
          _blockLength != expectedLength) {
        rejectBlock(0x0d);
        return;
      }
      if (blockCrc32(_blockBuffer, _blockLength) != readLe32(data + 3)) {
        rejectBlock(0x0e);
        return;
      }
      if (!writeUpdate(_blockBuffer, _blockLength)) {
        rejectBlock(0x07);
        return;
      }
      _remainingBytes -= _blockLength;
      _blockLength = 0;
      _blockFrameSeq = 0;
      ++_blockSeq;
      sendStatus(kStatusOk, 0x26, static_cast<uint8_t>(_blockSeq),
                 static_cast<uint8_t>(_blockSeq >> 8));
      break;
    }
    case kCmdData: {
      if (_blockMode) {
        rejectBlock(0x0a);
        return;
      }
      if (length < 3) {
        sendStatus(kStatusError, 0x03);
        return;
      }
      if (!_inProgress) {
        sendStatus(kStatusError, 0x04);
        return;
      }
      const uint8_t seq = data[1];
      const uint8_t dataLen = data[2];
      if (dataLen > 5 || length < 3 + dataLen) {
        sendStatus(kStatusError, 0x05);
        return;
      }
      if (seq != _expectedSeq) {
        sendStatus(kStatusError, 0x06, _expectedSeq);
        return;
      }
      if (!writeUpdate(data + 3, dataLen)) {
        sendStatus(kStatusError, 0x07);
        return;
      }
      ++_expectedSeq;
      sendStatus(kStatusOk, 0x22, _expectedSeq);
      break;
    }
    case kCmdEnd: {
      if (_blockMode && (_blockFailed || _blockLength != 0 || _remainingBytes != 0)) {
        rejectBlock(0x0f);
        return;
      }
      if (!finalizeUpdate()) {
        sendStatus(kStatusError, 0x08);
        return;
      }
      log("update complete; reboot scheduled");
      sendStatus(kStatusOk, 0x23);
      _rebootPending = true;
      _rebootAtMs = millis() + kRebootDelayMs;
      break;
    }
    case kCmdAbort: {
      abortUpdate();
      log("update aborted by station");
      sendStatus(kStatusOk, 0x24);
      break;
    }
    case kCmdStatus: {
      uint8_t state = 1;
      if (_rebootPending) state = 3;
      else if (_inProgress) state = 2;
      sendStatus(kStatusState, state, _inProgress ? 1 : 0);
      break;
    }
    default:
      sendStatus(kStatusError, 0x09);
      break;
  }
}

void CanServiceUpdater::poll() {
  if (_rebootPending) {
    if (static_cast<int32_t>(millis() - _rebootAtMs) < 0) return;
    log("rebooting into updated application");
    Serial.flush();
    delay(150);
    ESP.restart();
  }
  if (!_serviceActive) return;
  const uint32_t now = millis();
  const bool expired = now - _serviceStarted >= kAbsoluteTimeoutMs ||
      (_inProgress ? now - _lastActivity >= kIdleDuringTransferMs
                   : now - _serviceStarted >= kIdleWithoutUploadMs);
  if (expired) lock("timeout");
}

}  // namespace canservice
