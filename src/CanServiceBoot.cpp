#include "CanServiceBoot.h"

#include <esp_mac.h>
#include <esp_ota_ops.h>
#include <mbedtls/md.h>
#include <mbedtls/platform_util.h>

namespace canservice {
namespace {
constexpr uint8_t kMagic[] = {'C', 'S', '0', '1'};
constexpr char kDomain[] = "CAN-SERVICE-BOOT-V1";

uint64_t read64(const uint8_t *bytes) {
  uint64_t value = 0;
  for (uint8_t i = 0; i < 8; ++i) value |= static_cast<uint64_t>(bytes[i]) << (8 * i);
  return value;
}

bool equalBytes(const uint8_t *a, const uint8_t *b, size_t length) {
  volatile uint8_t difference = 0;
  for (size_t i = 0; i < length; ++i) difference |= a[i] ^ b[i];
  return difference == 0;
}

esp_err_t readState(nvs_handle_t handle, uint8_t (&state)[44]) {
  size_t size = sizeof(state);
  const esp_err_t result = nvs_get_blob(handle, "state", state, &size);
  if (result != ESP_OK) return result;
  if (size != sizeof(state) || memcmp(state, kMagic, sizeof(kMagic)) != 0) {
    return ESP_ERR_INVALID_STATE;
  }
  return ESP_OK;
}
}  // namespace

Authorization::Authorization(const char *storageNamespace) : _namespace(storageNamespace) {}

Authorization::~Authorization() {
  if (_handle) nvs_close(_handle);
  mbedtls_platform_zeroize(_state, sizeof(_state));
}

esp_err_t Authorization::deviceId(uint8_t id[6]) {
  if (!id) return ESP_ERR_INVALID_ARG;
  return esp_efuse_mac_get_default(id);
}

esp_err_t Authorization::counter(uint64_t &value, const char *storageNamespace) {
  nvs_handle_t handle = 0;
  esp_err_t result = nvs_open(storageNamespace, NVS_READONLY, &handle);
  if (result != ESP_OK) return result;
  uint8_t state[44] = {};
  result = readState(handle, state);
  if (result == ESP_OK) value = read64(state + 36);
  mbedtls_platform_zeroize(state, sizeof(state));
  nvs_close(handle);
  return result;
}

esp_err_t Authorization::begin(uint8_t node) {
  _ready = false;
  if (node == 0 || node > 127) return ESP_ERR_INVALID_ARG;
  if (_handle) {
    nvs_close(_handle);
    _handle = 0;
  }
  esp_err_t result = nvs_open(_namespace, NVS_READWRITE, &_handle);
  if (result == ESP_OK) result = readState(_handle, _state);
  if (result == ESP_OK) result = deviceId(_deviceId);
  if (result != ESP_OK) return result;
  _node = node;
  _ready = true;
  return ESP_OK;
}

esp_err_t Authorization::provision(const uint8_t key[32], const char *storageNamespace) {
  if (!key) return ESP_ERR_INVALID_ARG;
  nvs_handle_t handle = 0;
  esp_err_t result = nvs_open(storageNamespace, NVS_READWRITE, &handle);
  if (result != ESP_OK) return result;
  uint8_t state[44] = {};
  result = readState(handle, state);
  if (result == ESP_OK) {
    // Reprovisioning the same key must never reset the replay counter.
    result = equalBytes(state + 4, key, 32) ? ESP_OK : ESP_ERR_INVALID_STATE;
  } else if (result == ESP_ERR_NVS_NOT_FOUND) {
    memcpy(state, kMagic, sizeof(kMagic));
    memcpy(state + 4, key, 32);
    result = nvs_set_blob(handle, "state", state, sizeof(state));
    if (result == ESP_OK) result = nvs_commit(handle);
  }
  mbedtls_platform_zeroize(state, sizeof(state));
  nvs_close(handle);
  return result;
}

esp_err_t Authorization::consume(const uint8_t token[kTokenBytes]) {
  if (!token) return ESP_ERR_INVALID_ARG;
  if (!_ready) return ESP_ERR_INVALID_STATE;
  // Refresh after requests handled by another, sequential local instance.
  esp_err_t result = readState(_handle, _state);
  if (result != ESP_OK) {
    _ready = false;
    return result;
  }
  if (read64(token) <= read64(_state + 36)) return ESP_ERR_INVALID_ARG;
  uint8_t message[sizeof(kDomain) - 1 + 6 + 1 + 8];
  size_t offset = 0;
  memcpy(message, kDomain, sizeof(kDomain) - 1);
  offset += sizeof(kDomain) - 1;
  memcpy(message + offset, _deviceId, sizeof(_deviceId));
  offset += sizeof(_deviceId);
  message[offset++] = _node;
  memcpy(message + offset, token, 8);
  uint8_t tag[32] = {};
  const mbedtls_md_info_t *md = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  if (!md || mbedtls_md_hmac(md, _state + 4, 32, message, sizeof(message), tag) != 0) {
    _ready = false;
    return ESP_FAIL;
  }
  const bool authenticated = equalBytes(tag, token + 8, sizeof(tag));
  mbedtls_platform_zeroize(tag, sizeof(tag));
  if (!authenticated) return ESP_ERR_INVALID_CRC;
  memcpy(_state + 36, token, 8);
  result = nvs_set_blob(_handle, "state", _state, sizeof(_state));
  if (result == ESP_OK) result = nvs_commit(_handle);
  // Never authorize a restart unless anti-replay state has been committed.
  if (result != ESP_OK) _ready = false;
  return result;
}

esp_err_t RequestReceiver::begin(uint8_t node, const char *storageNamespace) {
  _ready = false;
  _publicMode = false;
  _nextFragment = 0;
  _attempted = false;
  Authorization authorization(storageNamespace);
  const esp_err_t result = authorization.begin(node);
  if (result != ESP_OK) return result;
  _node = node;
  _namespace = storageNamespace;
  _id = kAuthIdBase | node;
  _ready = true;
  return ESP_OK;
}

esp_err_t RequestReceiver::beginPublic(uint8_t node) {
  _ready = false;
  _nextFragment = 0;
  _attempted = false;
  if (node == 0 || node > 127) return ESP_ERR_INVALID_ARG;
  _node = node;
  _id = kAuthIdBase | node;
  _publicMode = true;
  _ready = true;
  return ESP_OK;
}

bool CanServiceBoot::begin(uint8_t node, void (*beforeRestart)()) {
  _ready = false;
  const esp_partition_t *running = esp_ota_get_running_partition();
  const esp_partition_t *factory = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, nullptr);
  if (!running || !factory || running->subtype != ESP_PARTITION_SUBTYPE_APP_OTA_1 ||
      running->address == factory->address) {
    Serial.println("CAN service disabled: requires application in app1 and retained updater in app0");
    return false;
  }
  const esp_err_t result = _receiver.beginPublic(node);
  if (result != ESP_OK) {
    Serial.printf("CAN service disabled: invalid configuration (%s)\n", esp_err_to_name(result));
    return false;
  }
  _beforeRestart = beforeRestart;
  _id = kAuthIdBase | node;
  _ready = true;
  return true;
}

RequestResult RequestReceiver::onFrame(uint32_t id, bool extended, bool remote,
                                      const uint8_t *data, uint8_t length) {
  if (!extended || id != _id) return RequestResult::Ignored;
  if (!_ready) return RequestResult::Rejected;
  const uint32_t now = millis();
  if (_nextFragment && now - _fragmentStarted > 250) _nextFragment = 0;
  if (remote || !data || length < 2 || length > 8) {
    _nextFragment = 0;
    ++_rejected;
    return RequestResult::Rejected;
  }
  const uint8_t fragment = data[0];
  if (fragment == 0) {
    _nextFragment = 0;
    _fragmentStarted = now;
  }
  if (fragment != _nextFragment || fragment > 5 || length != (fragment == 5 ? 6 : 8)) {
    _nextFragment = 0;
    ++_rejected;
    return RequestResult::Rejected;
  }
  memcpy(_token + fragment * 7, data + 1, length - 1);
  if (++_nextFragment != 6) return RequestResult::Ignored;
  _nextFragment = 0;
  if (_attempted && now - _lastAttempt < 1000) {
    ++_rejected;
    return RequestResult::Rejected;
  }
  _attempted = true;
  _lastAttempt = now;
  if (_publicMode) {
    const bool matches = memcmp(_token, kPublicRequest, kTokenBytes) == 0;
    memset(_token, 0, sizeof(_token));
    if (matches) return RequestResult::Accepted;
    ++_rejected;
    return RequestResult::Rejected;
  }
  Authorization authorization(_namespace);
  esp_err_t result = authorization.begin(_node);
  if (result == ESP_OK) result = authorization.consume(_token);
  mbedtls_platform_zeroize(_token, sizeof(_token));
  if (result != ESP_OK) {
    ++_rejected;
    // Invalid CAN requests produce neither CAN responses nor UART log flooding.
    if (result != ESP_ERR_INVALID_ARG && result != ESP_ERR_INVALID_CRC) {
      Serial.printf("CAN service disabled: authorization storage/crypto failure (%s)\n",
                    esp_err_to_name(result));
      _ready = false;
    }
    return RequestResult::Rejected;
  }
  return RequestResult::Accepted;
}

bool CanServiceBoot::onFrame(uint32_t id, bool extended, bool remote,
                            const uint8_t *data, uint8_t length) {
  if (!_ready) return false;
  if (_receiver.onFrame(id, extended, remote, data, length) != RequestResult::Accepted) {
    return extended && id == _id;
  }
  const esp_partition_t *factory = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, nullptr);
  const esp_err_t bootResult = factory ? esp_ota_set_boot_partition(factory) : ESP_ERR_NOT_FOUND;
  if (bootResult != ESP_OK) {
    Serial.printf("CAN service restart refused: invalid factory image (%s)\n",
                  esp_err_to_name(bootResult));
    return true;
  }
  if (_beforeRestart) _beforeRestart();
  ESP.restart();
  return true;
}
}  // namespace canservice
