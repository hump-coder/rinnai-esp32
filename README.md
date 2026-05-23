# rinnai-esp32

ESPHome external component for Rinnai water heaters — exposes the heater as a
native **Home Assistant Climate entity** via the ESPHome API (no MQTT required).

Based on the protocol research and Arduino firmware in
[hump-coder/rinnai-wifi](https://github.com/hump-coder/rinnai-wifi).

---

## Features

| Feature | Detail |
|---|---|
| Current temperature | Read from heater packets (~5 Hz) |
| Target temperature | 37–48 °C in 1 °C steps |
| Mode | `heat` / `off` |
| Action | `heating` / `idle` / `off` |
| Temperature sync | Auto-nudges temp via button overrides |
| On/Off control | Simulates panel on/off button press |

---

## Hardware

The Rinnai control-panel bus is a 5 V, pulse-length-encoded serial line.
You need a 5 V ↔ 3.3 V level shifter for each signal.

### Minimal wiring (read-only monitoring)

```
Rinnai bus ──[5V→3.3V]── RX_PIN (GPIO4)
```

### Full control wiring (read + write)

```
Rinnai bus ──────────────────────────────────── RX_PIN (GPIO4)
                                                 │
Local panel TX ──[5V→3.3V]──────────────────── TX_IN_PIN (GPIO5)
                                         │
                                         ├──[3.3V→5V]── TX_OUT_PIN (GPIO18) ── to Rinnai bus
```

> **Note:** `TX_OUT_PIN` is only needed if you want temperature sync or
> on/off control. Without it the component operates in passive/read-only mode.

### Level-shifter notes

- If you use an **inverting** mosfet/transistor level shifter, set the
  corresponding `*_invert` option to `true`.
- The `rx_invert` / `tx_in_invert` / `tx_out_invert` options mirror the
  original project's `RX_INVERT`, `TX_IN_INVERT`, `TX_OUT_INVERT` defines.

---

## Installation

Add to your ESPHome YAML:

```yaml
external_components:
  - source: github://hump-coder/rinnai-esp32
    components: [rinnai]
```

Then configure the climate entity (see [example.yaml](example.yaml) for full
wiring comments):

```yaml
climate:
  - platform: rinnai
    name: "Rinnai Water Heater"
    rx_pin: 4
    tx_in_pin: 5
    tx_out_pin: 18        # omit or set to -1 for read-only mode
    rx_invert: false
    tx_in_invert: false
    tx_out_invert: false
    temperature_sync: true
```

---

## Configuration options

| Option | Required | Default | Description |
|---|---|---|---|
| `name` | yes | — | Entity name in Home Assistant |
| `rx_pin` | yes | — | GPIO connected to the Rinnai bus (heater + remote panels) |
| `tx_in_pin` | yes | — | GPIO connected to the local panel TX output |
| `tx_out_pin` | no | `-1` | GPIO for the proxy output back to the heater bus |
| `rx_invert` | no | `false` | Invert RX signal (inverting level shifter) |
| `tx_in_invert` | no | `false` | Invert TX_IN signal |
| `tx_out_invert` | no | `false` | Invert TX_OUT signal |
| `temperature_sync` | no | `true` | Auto-sync temperature via button overrides |

---

## How it works

The Rinnai control bus uses a proprietary pulse-length encoding over a shared
5 V line. Each 6-byte packet has:

- **Preamble** pulse (~850 µs high)
- **48 data bits** encoded as 600 µs symbols: short-then-long = `1`, long-then-short = `0`
- Odd parity on every data byte; last byte is XOR checksum of the first five

The component runs two `RinnaiSignalDecoder` instances as FreeRTOS tasks:

1. **RX decoder** — passively monitors the shared bus to decode heater status packets
2. **TX decoder** — intercepts the local panel's outgoing signal; when `tx_out_pin`
   is wired it can substitute override packets in the gap between normal TX windows

The `RinnaiClimate` component drains the packet queues each ESPHome `loop()`
iteration and publishes Home Assistant state changes only when the heater
reports a new value.

### Temperature control mechanism

Rinnai heaters do not accept absolute temperature commands. Temperature is
changed by simulating repeated UP or DOWN button presses on the control panel.
When `temperature_sync: true` the component watches each heater status packet
and, while the reported temperature differs from the HA target, injects the
appropriate button-press override into the TX window. This converges at ~one
step per TX cycle (~200–250 ms per step).

---

## Supported hardware

- **ESP32** (Xtensa LX6 / LX7) — required; uses `xthal_get_ccount()` for
  sub-microsecond pulse timing in the ISR.
- ESP32-S2 and ESP32-S3 should also work (same Xtensa core).
- ESP32-C3 / C2 (RISC-V) are **not supported** without porting the cycle-counter calls.

---

## Credits

Protocol reverse-engineering and original Arduino firmware:
[hump-coder/rinnai-wifi](https://github.com/hump-coder/rinnai-wifi)  
Related: [ayavilevich/rinnai-mock](https://github.com/ayavilevich/rinnai-mock)
