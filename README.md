# ESP32 Matrix VAS Sign (64x64 HUB75)

This firmware turns an ESP32 + 64x64 P3 HUB75 panel into a VAS-style speed sign.
It supports live speed display, warning states, power-saving "go dark" limits, and a built-in AP web UI for configuration.

## Current Features

- 64x64 HUB75 panel refresh tuned for stable image and higher brightness
- Two operating modes:
  - `Normal`: uses real radar UART input
  - `Demo`: simulated radar speed frames for testing
- Speed display logic:
  - Below speed limit: `YOUR SPEED` + green speed digits (no red circle)
  - At/above speed limit: speed shown in red warning circle and alternates with `SLOW DOWN`
- Over-limit clamp:
  - If measured speed is above limit, displayed speed is fixed at the set limit until speed drops below
- Go Dark limits:
  - Display is fully off outside `[dark_low, dark_high]`
  - Constraint enforced: `dark_high >= dark_low + 10`
- Web UI in AP mode:
  - Set speed limit (1-99)
  - Set mode (normal/demo)
  - Set go-dark lower and upper limits
  - Set AP SSID, password, and AP IP
  - Save settings to NVS (persistent across reboot)
  - Apply Wi-Fi settings immediately (AP restart only)
  - Reboot button
- Live status on UI page (auto-updating, no manual refresh required)

## Web UI Sample

Illustrative UI layout:

![Web UI Sample](docs/web-ui-sample.svg)

## Hardware

### HUB75 Pin Mapping (Current Firmware)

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

### Radar UART

Current defaults in `main/Matrix.cpp`:

- UART port: `UART_NUM_2`
- Baud: `9600`
- RX pin: `GPIO18`

Important: radar "RS232" output requires RS232-to-TTL level conversion before ESP32 UART input.

## Build and Flash

From project root:

```sh
idf.py build
idf.py -p <PORT> flash monitor
```

Example:

```sh
idf.py -p COM66 build flash monitor
```

## Accessing the Web UI

Default AP settings:

- SSID: `Matrix-VAS`
- Password: `matrix123`
- IP: `192.168.4.1`

Connect to the AP, then browse to:

`http://192.168.4.1/`

## Configuration Behavior

- `Save`:
  - Applies mode/speed/go-dark changes live
  - Persists all settings in NVS
- `Apply Wi-Fi Now`:
  - Restarts AP only (no full ESP restart)
  - Client may disconnect briefly and must reconnect to updated SSID/IP
- `Reboot Device`:
  - Full ESP restart

## Radar Message Parsing

The parser extracts the first 3 ASCII digits from each received line, which matches your documented radar message formats (types 1-6 where speed is present as `SSS`).

Examples accepted:

- `+035 km/h`
- `035KI`
- `+035`
- `*0356`
- `s035`
- `+035 km/h 012 m`

Speed is clamped to `0..99` for display.

## Demo Mode

Demo mode currently simulates:

- `+022 km/h` through `+035 km/h`, looping

This makes it easy to validate display transitions, warning state, and go-dark behavior without radar hardware.

## Persistence (NVS Keys)

Stored settings:

- `speed_limit`
- `dark_low`
- `dark_high`
- `mode`
- `ap_ssid`
- `ap_pass`
- `ap_ip`

## Notes

- If AP changes appear not to apply immediately, use `Apply Wi-Fi Now` or reboot.
- If you set invalid go-dark range values, firmware auto-corrects to enforce `upper >= lower + 10`.
- If panel orientation differs on your hardware, adjust orientation flags in `main/Matrix.cpp`.

## Field Technician Checklist

1. Power up the ESP32 + HUB75 panel and wait for startup logs.
2. Confirm AP is visible:
   - Default SSID: `Matrix-VAS`
   - Default password: `matrix123`
3. Connect a phone/laptop to the AP and open `http://192.168.4.1/`.
4. Set operational values:
   - `Speed limit` (warning trigger)
   - `Go dark lower` and `Go dark upper` (minimum 10 mph gap enforced)
   - `Mode`:
     - `Demo` for bench/demo testing
     - `Normal` for live radar
5. Press `Save` to apply runtime logic and persist settings.
6. If SSID/password/IP were changed:
   - Press `Apply Wi-Fi Now`
   - Reconnect to the new AP and browse to the new AP IP.
7. Optional: press `Reboot Device` for a full restart.
8. Verify display behavior:
   - Outside go-dark window: panel dark/off
   - Within go-dark window and below speed limit: `YOUR SPEED` + green speed digits
   - At/above speed limit: red-circle speed (clamped to limit) alternating with `SLOW DOWN`
9. For live radar commissioning:
   - Switch to `Normal`
   - Confirm `Current speed` in the web UI updates from radar frames
   - Confirm warning and go-dark transitions at expected thresholds.
