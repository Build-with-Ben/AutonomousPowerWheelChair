# CAN adapters

Record of the CAN hardware on each machine, required by **10.2.1**. The two
adapters are deliberately *not* the same model, so this file exists to make the
difference explicit and to hold the latency evidence that lets bench results be
compared rather than assumed to transfer.

## Dev PC (bench)

| | |
|---|---|
| Adapter | Geschwister Schneider / candleLight (`gs_usb`) |
| USB ID | `1d50:606f` |
| CAN controller | **bxCAN**, integrated in the adapter's STM32 |
| Attachment | USB |
| Interface | `can0`, 125 kbit/s, sample point 0.875 |
| Driver | `gs_usb` (mainline) |

Notes: supports hardware timestamps (`candump -H`). Does **not** support
`restart-ms`.

## Raspberry Pi 3B (on-chair)

| | |
|---|---|
| Adapter | MCP2515 CAN HAT |
| CAN controller | **MCP2515**, standalone |
| Attachment | **SPI** (spi0.0), 8 MHz crystal, interrupt on GPIO 25 |
| Interface | `can0`, 125 kbit/s |
| Overlay | `dtoverlay=mcp2515-can0,oscillator=8000000,interrupt=25` |
| Driver | `mcp251x` (mainline) |

## Why the difference matters

The chair's JSM transmits its joystick frame `02000200` every 10 ms, and the
`FollowJSM` strategy answers each one. The reply has to land inside a narrow
window, so the adapter's latency is a functional property, not a detail:

- **bxCAN over USB** queues from a controller the host reaches over a bulk
  endpoint.
- **MCP2515 over SPI** needs an interrupt plus SPI register reads and writes per
  frame, on a 1.2 GHz Cortex-A53 running a non-realtime kernel.

These are not expected to perform identically. The 8 MHz crystal also gives
coarser bit-timing granularity at 125 kbit/s than the gs_usb adapter's 48 MHz
clock.

## Measured FollowJSM reply latency

Method: `tools/follow_jsm_probe.py`, which replies to each JSM frame with a
neutral `0000` payload, timed with adapter hardware timestamps where available.

| Machine | Samples | Queued after JSM frame | On-wire completion | Date |
|---|---|---|---|---|
| Dev PC (gs_usb) | 1001/1001, no bus errors | median 0.29 ms, p99 0.49 ms, max 2.1 ms (one outlier) | ~0.9–1.2 ms | 2026-11-17 |
| Pi 3B (MCP2515) | — | **not yet measured** | — | — |

Whether the power module accepts a reply at these timings is still unconfirmed;
no non-zero (motion-commanding) test has been run through `FollowJSM`.

**Open:** until the Pi row is filled in, the Pi is a test host only and must not
be trusted to drive the chair. See `provisioning/README.md`.

## Connection safety (10.2.4)

The chair battery floats. The adapter is connected only to a machine running on
battery or through a **USB isolator**, never while the chair is on its charger,
and the R-Net **+24 V pin (pin 3, red) is not connected**.
