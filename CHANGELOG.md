# Changelog

Notable changes per release. Format follows Keep a Changelog; versions follow
semver (see RELEASING.md).

## [Unreleased]

## [0.2.0] - 2026-12-26

### Added
- SDO objects 0x2020 (Pack Detail) and 0x2021 (Names) for the dashboard.
- docs/polybms.dbc: vehicle-bus CAN interface for SavvyCAN/cantools/CANoe.
- Firmware git rev + build date logged at boot.
- Host LVGL simulator for M5Dial UI layout.
- CONTRIBUTING.md and issue/PR templates; required AI-vs-human authorship
  declaration (AI-authored gets more scrutiny, human-authored is prioritized).
- Optional machine-wide secrets override at ~/.config/secrets/secrets.h.

### Changed
- WiFi STA: non-blocking connect, retries forever, raises a distinct rescue AP
  instead of cloning the configured SSID. Boot no longer blocks on WiFi.
- Bleed-target policy moved into PackManager; web Bleed button gated per module
  so it only shows on cells above target.

### Fixed
- M5Dial module page reflow so content clears the round bezel.

## [0.1.1] - 2026-12-19

### Added
- M5Dial screenshots.

### Fixed
- M5Dial bring-up issues; UI no longer skips the last module.
- Web flasher serves firmware from Pages (same origin) instead of release URLs.

## [0.1.0] - 2026-12-19

First tagged release.

### Added
- Multi-source pool core (lib/bms-core) with per-bus CSC decode dispatch.
- CSC slaves: BMW i3, BMW Mini-E, Tesla (serial), VW ID.4/MEB, Chrysler
  Pacifica, Fiat 500e scaffold.
- i3 cell balancing over CAN (bench-confirmed); mixed-source balancing design.
- M5Dial display target and Tesla serial source.
- GVRET/SavvyCAN network server (UDP discovery, TCP :23).
- ESP Web Tools browser flasher and tag-driven release workflow.
- NVS settings version-migration framework.
- MIT license; docs (per-slave notes, screenshots, logo).

[Unreleased]: https://github.com/hpeyerl/PolyBMS/compare/v0.2.0...HEAD
[0.2.0]: https://github.com/hpeyerl/PolyBMS/compare/v0.1.1...v0.2.0
[0.1.1]: https://github.com/hpeyerl/PolyBMS/compare/v0.1.0...v0.1.1
[0.1.0]: https://github.com/hpeyerl/PolyBMS/releases/tag/v0.1.0
