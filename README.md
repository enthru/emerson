# Vertiv / Emerson R48-2000R CAN control

ESP32 + MCP2515 firmware with a web UI for an Emerson/Vertiv R48-2000R rectifier.

![Web UI](docs/screenshot.png)

<details><summary>Dark theme</summary>

![Web UI, dark theme](docs/screenshot-dark.png)

</details>

## Hardware

ESP32-DevKitC (WROOM-32), MCP2515 module (8 MHz crystal), CAN at 125 kbps.

| MCP2515 | ESP32 |
|---------|-------|
| SCK     | 18    |
| MISO    | 19    |
| MOSI    | 23    |
| CS      | 5     |
| INT     | 4     |
| VCC     | 5V    |

CANH/CANL go to the rectifier from the module's screw terminal; keep the J1
120 Ω termination jumper on if the module is the end of the bus.

## Build

Arduino-ESP32 core 3.x, libraries: `mcp_can` (coryjfowler), `Async TCP` and
`ESP Async WebServer` (ESP32Async).

```
arduino-cli compile --fqbn esp32:esp32:esp32 .
```

## Usage

- **WiFi:** with no saved network (or BOOT held at reset) the board starts the
  `Vertiv-Setup` access point (password `password123`) with a captive portal at
  `http://192.168.4.1/wifi`.
- **Firmware update:** `http://<ip>/update`, user `admin`, password `1234`;
  upload `emerson.ino.bin`. ArduinoOTA is also enabled (host `vertiv-can`, same password).

## R48-2000R quirks

- Register 0x19 (permanent current limit on e3 models) is rejected (`C3 F2`).
  The permanent current limit is kept in ESP32 NVS and sent through the online
  register 0x22 at boot and every 30 s.
- The rectifier stores permanent voltage (0x24) only from 48 V. Lower values
  are kept in ESP32 NVS and sent through the online register 0x21.
- Fan register 0x33 accepts only auto/full; a fractional speed is rejected.
- Do not sweep read requests over unknown registers: on this unit it zeroed a
  limit until the rectifier was power-cycled.
