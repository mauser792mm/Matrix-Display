# ESP32 Matrix VAS Sign (64x64 HUB75)

This firmware turns an ESP32 + 64x64 P3 HUB75 panel into a VAS-style speed sign with:
- live radar speed display,
- configurable warning logic,
- power-saving go-dark limits,
- AP-mode web UI with persistent settings.

## Parts List

- ESP32-WROOM Dev Kit
- 64x64 HUB75 LED Matrix Panel (`P3-2121-64*64-T1500`)
- Dupont style jumper wires
- ICOMS speed radar module
- RS232-to-TTL level converter module

## Wiring Schematic

Full project wiring diagram (current firmware pin map):

![Wiring Schematic](docs/wiring-schematic.svg)

## Key Features

- Display modes:
  - Below speed limit: `YOUR SPEED` with large green/amber digits (no red ring).
  - At/above speed limit: red speed ring (value clamped to set limit) alternating with `SLOW DOWN`.
  - Camera symbol only mode: dedicated speed-camera symbol display.
- Go-dark limits:
  - Panel blanks outside `[dark_low, dark_high]`.
  - Enforced rule: `dark_high >= dark_low + 10`.
- No-data fail-safe:
  - If no valid speed update is received for more than 3 seconds, display blanks.
- Demo mode:
  - Simulates 22..35 mph.
  - Demo feed pauses automatically while camera-only mode is enabled.
- Radar parser:
  - Supports strict message parsing by configured radar message type (1..6).
  - Supports non-strict parsing fallback.
- Web UI (AP mode):
  - Speed limit, mode, amber warning threshold, go-dark limits.
  - Camera-only toggle.
  - Radar strict parser toggle + message type selector.
  - AP SSID, password, AP IP.
  - Live status auto-refresh.
  - `Apply Wi-Fi Now` and `Reboot Device` actions.
  - Radar command console (`/radar_cmd`) for direct serial commands.
- Settings persistence:
  - All key settings are saved in NVS and restored after reboot.

## Web UI Sample

![Web UI Sample](docs/web-ui-sample.svg)

## Display Screens (Real Photos)

- Below speed limit (`YOUR SPEED` + green digits):
  ![Your Speed Below Limit](docs/screens/your-speed-below-limit.jpg)
- Approaching speed limit (`YOUR SPEED` + amber digits):
  ![Your Speed Approaching Limit](docs/screens/your-speed-approaching-limit.jpg)
- At/over speed limit (red ring, clamped value):
  ![Speed Limit Example](docs/screens/speed-limit-example.jpg)
- Over-limit warning text:
  ![Slow Down](docs/screens/slow-down.jpg)
- Camera symbol only mode:
  ![Speed Camera](docs/screens/speed-camera.jpg)

## Radar Manual (Included)

A local copy of the radar instruction manual is included in this repo:

- [`docs/radar/Icomspeed Distance FW V1.1_Man_V1.3_En4182.pdf`](docs/radar/Icomspeed%20Distance%20FW%20V1.1_Man_V1.3_En4182.pdf)

Use this as the authoritative reference for message formats and serial command IDs.

## Hardware Pin Mapping

### HUB75

| HUB75 signal | ESP32 GPIO |
|---|---|
| R1 | GPIO25 |
| G1 | GPIO26 |
| B1 | GPIO27 |
| R2 | GPIO14 |
| G2 | GPIO12 |
| B2 | GPIO13 |
| A | GPIO23 |
| B | GPIO19 |
| C | GPIO5 |
| D | GPIO17 |
| E | GPIO22 |
| LAT | GPIO4 |
| OE | GPIO15 |
| CLK | GPIO16 |

### Radar UART (current firmware defaults)

- UART port: `UART_NUM_2`
- Baud: `115200`
- TX pin: `GPIO21` (for radar configuration commands)
- RX pin: `GPIO18`

Important: The radar RS232 output must be level-shifted to TTL before ESP32 UART input.

## Build and Flash

```sh
idf.py build
idf.py -p <PORT> flash monitor
```

Example:

```sh
idf.py -p COM66 build flash monitor
```

## Web UI Access

Default AP settings:
- SSID: `Matrix-VAS`
- Password: `matrix123`
- IP: `192.168.4.1`

Browse to:

`http://192.168.4.1/`

## Runtime Behavior Summary

- `Save`:
  - Applies display/radar logic settings immediately.
  - Persists settings to NVS.
- `Apply Wi-Fi Now`:
  - Restarts AP with new SSID/password/IP without full reboot.
- `Reboot Device`:
  - Full ESP restart.
- `Radar Serial Command`:
  - Sends command text to radar with `CR+LF` terminator.
  - UI decodes URL-encoded text correctly (spaces are preserved).

## Field Checklist

1. Power up ESP32 + matrix + radar interface.
2. Connect to AP and open `http://192.168.4.1/`.
3. Set speed limit, amber threshold, and go-dark window.
4. Choose mode:
   - `Normal` for live radar.
   - `Demo` for bench testing.
5. Enable `Camera symbol only` when required.
6. Press `Save`.
7. If Wi-Fi AP settings changed, press `Apply Wi-Fi Now` and reconnect.
8. Verify behavior on display and live status values.
