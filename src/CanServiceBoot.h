#pragma once

#include <Arduino.h>
#include <nvs.h>

namespace canservice {
constexpr size_t kTokenBytes = 40;
constexpr uint32_t kAuthIdBase = 0x1cff5000;
constexpr char kPublicRequest[] = "CAN-SERVICE-PUBLIC-ENTRY-V1-000000000000";
static_assert(sizeof(kPublicRequest) - 1 == kTokenBytes, "Invalid public request length");

class Authorization {
 public:
  explicit Authorization(const char *storageNamespace = "can_service");
  ~Authorization();
  Authorization(const Authorization &) = delete;
  Authorization &operator=(const Authorization &) = delete;
  esp_err_t begin(uint8_t node);
  esp_err_t consume(const uint8_t token[kTokenBytes]);
  static esp_err_t provision(const uint8_t key[32], const char *storageNamespace = "can_service");
  static esp_err_t counter(uint64_t &value, const char *storageNamespace = "can_service");
  static esp_err_t deviceId(uint8_t id[6]);

 private:
  const char *_namespace;
  nvs_handle_t _handle = 0;
  uint8_t _state[44] = {};
  uint8_t _deviceId[6] = {};
  uint8_t _node = 0;
  bool _ready = false;
};

enum class RequestResult { Ignored, Rejected, Accepted };

class RequestReceiver {
 public:
  esp_err_t begin(uint8_t node = 1, const char *storageNamespace = "can_service");
  esp_err_t beginPublic(uint8_t node = 1);
  RequestResult onFrame(uint32_t id, bool extended, bool remote, const uint8_t *data, uint8_t length);
  uint32_t rejectedRequests() const { return _rejected; }

 private:
  uint8_t _node = 0;
  const char *_namespace = nullptr;
  uint8_t _token[kTokenBytes] = {};
  uint8_t _nextFragment = 0;
  uint32_t _fragmentStarted = 0;
  uint32_t _lastAttempt = 0;
  uint32_t _rejected = 0;
  uint32_t _id = 0;
  bool _attempted = false;
  bool _ready = false;
  bool _publicMode = false;
};

class CanServiceBoot {
 public:
  bool begin(uint8_t node = 1, void (*beforeRestart)() = nullptr);
  // Feed received frames from the application's existing CAN driver.
  bool onFrame(uint32_t id, bool extended, bool remote, const uint8_t *data, uint8_t length);
  uint32_t rejectedRequests() const { return _receiver.rejectedRequests(); }

 private:
  RequestReceiver _receiver;
  uint32_t _id = 0;
  bool _ready = false;
  void (*_beforeRestart)() = nullptr;
};
}  // namespace canservice
