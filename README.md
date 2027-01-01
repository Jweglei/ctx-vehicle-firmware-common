# Common ESP32 Vehicle CAN Libraries

Versioned PlatformIO libraries shared by ReverseLightController_Universal and
BackupBeeper_Universal.

## Libraries

- `CanServiceUpdater`: public-sequence CAN OTA updater.
- `CanServiceBoot`: public-sequence request decoder retained for compatibility.
- `CanServiceBaud`: callback-based 500/250 kbit/s CAN detection.

PlatformIO dependency:

```ini
lib_deps =
    https://github.com/Jweglei/ctx-vehicle-firmware-common.git#v1.0.1
```

Release tags use semantic versions. A new incompatible updater API should use
a new major version.
