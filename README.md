# PolyBMS

<p align="center"><img src="docs/polybms-logo.svg" alt="PolyBMS logo: a green parrot with a red-to-green charge-bar wing, perched on an 18650 cell" width="160"></p>

> <sub>**A note on authorship.** Large parts of PolyBMS were drafted with Claude (Anthropic) under close human direction, and are being reviewed and bench-tested by a developer with a background in embedded/EV firmware. That review is ongoing - not everything has been gone over yet, and it is not a formal audit or a safety certification. This is a battery-management system: read the code, understand it, and validate it on the bench before connecting it to a pack you care about.</sub>

A modular battery management system for second-life EV/ESS packs - **many slave
protocols, many CAN/serial interfaces, many displays**, on a shared core.

## Features

- **More than 8 BMW i3 slaves per pack.** The i3 CSC protocol caps CSC IDs at 8
  per CAN bus; PolyBMS merges multiple buses into one pool, so a pack can run
  more than 8 i3 modules. The reference EVJ55 pack is **10 i3 modules split
  across two CAN buses** (see the Pack screenshot) - impossible on a
  single-bus i3 BMS.
- **Mixed-slave packs.** One pack can combine different cell-monitor types at
  once - BMW i3 CSC, BMW Mini-E CSC, VW ID.4/MEB CMU, Chrysler Pacifica BPCM,
  Fiat 500e CSC (all CAN), and Tesla BQ76PL536A CMU (UART daisy-chain) - all
  feeding a single source-agnostic module pool.
- **Multi-bus, multi-transport.** Native TWAI plus SPI CAN (MCP2515 / MCP2518FD),
  and serial, each bus running its own slave dialect. Bus topology is a
  compile-time board table; the slave variant per bus is runtime/NVS config.
- **On-board display, pluggable.** An LVGL UI on the M5Stack Dial (round LCD +
  encoder) runs the BMS self-contained. The UI is board-neutral; a new panel is
  a new display driver, not a UI rewrite.
- **Headless + web.** Boards with no screen run the same core with a web
  dashboard and a serial console.
- **Vehicle integration.** SimpBMS/Victron summary CAN TX and a CANopen SDO
  server (for the EVJ55 dashboard), with charger-heartbeat balance inhibit.
  The vehicle-bus frames are described in [`docs/polybms.dbc`](docs/polybms.dbc)
  (import into SavvyCAN, CANoe, `cantools`, etc.).
- **Active balancing.** Per-cell bleed control on i3 CSCs, commanded to a common
  pack target (the basis for source-agnostic pack balancing).

## Supported slaves

Per-variant wiring, bus IDs, and caveats live in
[`docs/slaves/`](docs/slaves/README.md).

| Slave | Transport | Cells | Notes |
|---|---|---|---|
| [BMW i3 CSC](docs/slaves/bmw-i3.md)   | CAN  | 12 | |
| [BMW Mini-E CSC](docs/slaves/bmw-mini-e.md) | CAN | 12 | |
| [Tesla BQ76PL536A](docs/slaves/tesla.md) | UART | 6 | |
| [VW ID.4 / MEB CMU](docs/slaves/vw-id4.md) | CAN | up to 13 | poll bus must TX |
| [Chrysler Pacifica BPCM](docs/slaves/pacifica.md) | CAN | 16 | RX-only, 12V wake, untested |
| [Fiat 500e (1st gen)](docs/slaves/fiat-500e.md) | CAN | 97 total | UDS/ISO-TP, cells-only scaffold, untested |

## Supported hardware

| Board | env | MCU | CAN buses | Display | Notes |
|---|---|---|---|---|---|
| LilyGo T-CAN485  | `t_can485`  | ESP32      | 1 (TWAI)                | - | headless; SN65HVD231, RS-485, SD |
| LilyGo T-2CAN    | `t_2can`    | ESP32-S3   | 2 (TWAI + MCP2515)      | - | headless; SPI CAN crystal 16 MHz |
| LilyGo T-2CAN-FD | `t_2can_fd` | ESP32-S3   | 2 (TWAI + MCP2518FD)    | - | headless; SPI CAN crystal 40 MHz |
| M5Stack Dial     | `m5dial`    | ESP32-S3   | 1 (TWAI, Grove B)       | GC9A01 round LCD + encoder | self-contained; Tesla CMU UART on Grove A |

Each `*_ota` env is the same board flashed over WiFi (ArduinoOTA) instead of USB.
New boards: add a `-DBOARD_<name>` flag and a `kBuses[]` block in
`src/board_config.h`.

## Screenshots

### Web dashboard

Pack - per-module cells, pack voltage, SoC, cell delta, temperatures:

![Pack page](docs/images/web-pack.png)

CAN monitor - live frame table and raw frame TX:

![CAN monitor](docs/images/web-can.png)

Settings - pack topology, thresholds, connectivity, per-bus CSC variant:

![Settings page](docs/images/web-settings.png)

### M5 Dial

LVGL UI - pack summary, per-module cells (one page per module, encoder to
scroll; balancing cells in cyan), settings. Captured from the device with
`GET /screenshot.bmp`; the pack is simulated data (8 x 12S modules, 96S).

<p>
  <img src="docs/images/dial-pack.png" alt="Dial pack summary: 359.2 V, SoC 75%, cell low/high/delta, temperature, module count" width="240">
  <img src="docs/images/dial-module.png" alt="Dial module page: 12 cell voltages, two balancing cells highlighted, two temperatures" width="240">
  <img src="docs/images/dial-settings.png" alt="Dial settings page: pack topology, OV/UV thresholds, balance settings" width="240">
</p>

## Build

```bash
pio run -e t_can485     # LilyGo T-CAN485  (classic ESP32, 1 CAN bus, headless)
pio run -e t_2can       # LilyGo T-2CAN    (ESP32-S3, TWAI + MCP2515, headless)
pio run -e t_2can_fd    # LilyGo T-2CAN-FD (ESP32-S3, TWAI + MCP2518FD, headless)
pio run -e m5dial       # M5Stack Dial     (ESP32-S3, LVGL UI + encoder)
```

See `docs/ARCHITECTURE.md` for the design, `CHANGELOG.md` for release history,
and `RELEASING.md` for how releases are cut.

## Flash from the browser

A web installer (ESP Web Tools) flashes a board over USB from Chrome/Edge - no
toolchain needed. Pick your board, click Install:

**https://hpeyerl.github.io/PolyBMS/flasher/**

The firmware images are built and published as GitHub Release assets by the
`Build release firmware` workflow (trigger-only: push a `v*` tag or run it from
the Actions tab). *The installer page and image downloads require the repo to be
public with GitHub Pages enabled.*

## Credits

PolyBMS merges and builds on earlier work:

- **SimpBMS / BMWI3BMS** - Tom de Bree, Simp ECO Engineering (MIT, (c) 2019;
  https://github.com/Tom-evnut/BMWI3BMS). The **BMW i3 and Mini-E CSC CAN
  protocol** decode and command CRC originate here.
- **TeslaBMS lineage** - the Tesla BQ76PL536A UART protocol (ADC scaling,
  Steinhart-Hart temps, chain enumeration).
- **VW-bms / VWBMSV2** - Tom de Bree (MIT; https://github.com/Tom-evnut/VW-bms).
  The **VW ID.4 / MEB CMU CAN protocol** (poll + cell/temp/balance decode)
  originates here.
- **M5Dial-BMS** - robertwa1974
  (https://github.com/robertwa1974/M5Dial-BMS). The **LVGL M5 Dial UI**, the
  **ESP32-S3 port of the Tesla CMU UART driver**, and the **Chrysler Pacifica
  BPCM** decode.
- **Fiat500E_BMS_reverseEng** - Peterson (github peperast). The **Fiat 500e
  (1st gen) internal CSC protocol** (UDS/ISO-TP framing + cell decode) comes
  from this reverse-engineering work; the PolyBMS driver is a clean
  reimplementation from the wire protocol. Cells-only scaffold, unconfirmed.
- **bmw-i3-bms-tcan485** - hpeyerl. Multi-bus CAN acquisition, the compile-time
  board table, and the CANopen SDO server.

## Logo

The parrot ("Polly") is the PolyBMS mark; its wing doubles as a charge gauge.
Files are in [`docs/`](docs/):

- `polybms-logo.svg` / `.png` - full-colour logo (parrot on an 18650)
- `polybms-logo-mono.svg` / `.png` - one colour, transparent background, for PCB silkscreen or engraving
- `polybms-mark.svg` / `.png` - compact parrot-only mark for favicons and small sizes

## License

MIT (inherits the TeslaBMS / SimpBMS lineage).
