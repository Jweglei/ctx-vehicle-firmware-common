# CanServiceUpdater

In-application CAN firmware updater for ESP32 controllers programmed by the
CAN flashing station. It replaces the need for a retained factory updater in
`app0`: the running application itself accepts the station's upload into the
inactive OTA slot and reboots into it.

Depends on `CanServiceBoot` (the `RequestReceiver` that decodes the station's
public service sequence). The service sequence is public and replayable; it is
not authentication, and images are unsigned. Disconnect vehicle CAN while
programming.

## Behaviour

- Until unlocked, only the public request frames on `0x1CFF5000 | node` are
  consumed. Nothing is transmitted and the application's CAN mode is untouched.
- On a complete valid sequence, `setServiceMode(true)` is called so the
  application can switch its driver to normal mode (acknowledge and transmit).
- Commands arrive on standard ID `0x500 + node`, status is sent on
  `0x580 + node`, using the same protocol as the GenericProgrammer updater:
  BEGIN/DATA/END, or BLOCK_BEGIN/BLOCK_DATA/BLOCK_COMMIT with 100-byte
  CRC32-checked blocks.
- The image is written with the Arduino `Update` library to
  `esp_ota_get_next_update_partition()`, so it works from `app0` or `app1`.
  Images larger than the target slot are refused.
- A successful END sets the new boot partition and reboots 2.5 s later.
- The session relocks (abort, `setServiceMode(false)`) after 2 min without an
  upload, 10 s without transfer traffic, or 10 min absolutely.

## Integrating

The library does not own the CAN driver. Feed frames from one serialized
receive context and supply two callbacks:

```cpp
#include <CanServiceUpdater.h>

static canservice::CanServiceUpdater canUpdater;

static bool onServiceMode(bool active, void *) {
    // outputs safe; driver to normal mode when active, else usual mode
    return myCan.setServiceMode(active);
}
static bool onServiceSend(uint32_t id, const uint8_t *data, uint8_t len, void *) {
    return myCan.sendStandard(id, data, len);
}

// setup(), after the CAN driver is running:
canservice::UpdaterCallbacks cb;
cb.send = onServiceSend;
cb.setServiceMode = onServiceMode;
canUpdater.begin(1, cb);
myCan.watchFor(canUpdater.requestId());   // extended
myCan.watchFor(canUpdater.commandId());   // standard

// loop(), for every received frame:
if (!canUpdater.onFrame(f.id, f.extended, f.rtr, f.data.uint8, f.length)
    && !canUpdater.serviceActive()) {
    processVehicleFrame(f);
}
canUpdater.poll();
```

Any OTA partition layout with two app slots works. With the Arduino default
table, `app0` is at `0x10000` and `app1` at `0x150000`, each `0x140000` bytes.
