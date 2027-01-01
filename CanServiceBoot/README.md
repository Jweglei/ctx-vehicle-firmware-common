# CanServiceBoot

The current release uses a **public, replayable CAN service sequence** to avoid
accidental entry into a retained factory updater. It is not authentication.
Anyone able to send or replay the sequence can request programming; firmware
images are unsigned. Disconnect vehicle CAN during programming.

The production application's existing CAN behavior is unchanged. The service
library and locked factory updater do not send responses to invalid requests,
but no software can hide messages on shared CAN wires. The factory updater is
listen-only until the complete sequence is received.

## Required layout

Factory Flasher v1.2.0 installs the updater in app0 at `0x10000`. Install a
compatible production application over CAN to app1 at `0x150000`. Both slots
are `0x140000` bytes with the current partition table. Re-entry requires the
production application to include this version of CanServiceBoot. Older
authenticated-only firmware does not accept the public sequence; factory flash
the compatible updater over UART before using the new station workflow.

The factory GUI erases the entire flash, including application data and old
credentials. No credential provisioning is needed for this release. The CAN
station v2.1.0 sends the sequence automatically when Flash is pressed. It uses
the existing V5 bridge firmware with AUTH support.

The factory updater relocks after two minutes without an upload, ten seconds
without transfer traffic, or ten minutes absolutely. Reset also relocks it.
These limits do not protect against a deliberate sender of the public sequence.

## Integrating an application

Copy this folder into the project's `lib` folder. Feed frames from one
serialized receive task, not an ISR; the library does not own the CAN driver.

```cpp
#include <CanServiceBoot.h>

static canservice::CanServiceBoot serviceBoot;

static void prepareServiceRestart()
{
    // Set outputs to the application's safe service state.
}
```

In `setup()`, after setting outputs safe:

```cpp
Serial.begin(115200);
serviceBoot.begin(1, prepareServiceRestart);
```

Immediately after receiving a frame, before processing vehicle signals:

```cpp
if (serviceBoot.onFrame(frame.id, frame.extended != 0, frame.rtr != 0,
                        frame.data.uint8, frame.length)) {
    return;
}
```

The callback runs after the retained updater is selected. Hardware must remain
safe during reset; software cannot guarantee GPIO levels throughout boot.
The library refuses to start unless the application is running in app1 and an
app0 partition exists.

## Protocol and limitations

The station sends the public 40-byte request as six strictly ordered extended
CAN frames using ID `0x1CFF5000 | node`. Byte zero is the fragment index; each
of fragments 0–4 contains seven request bytes, and fragment 5 contains five.
The receiver requires the full request within 250 ms, rejects remote and
malformed frames, and limits complete attempts to one per second. The bridge
tries the request once for a running factory updater and again after rebooting
a production application. The sequence is not secret and can be replayed.

The `Authorization` API remains in the library for existing HMAC integrations,
but `CanServiceBoot` and Factory Flasher v1.2.0 use **public mode**. Existing
credential files and the old CANService helper do not protect this mode.
