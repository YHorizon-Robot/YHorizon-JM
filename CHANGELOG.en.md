# Changelog

[中文](CHANGELOG.md) | [English](CHANGELOG.en.md)

## [Unreleased]

- Firmware updated to 1.8 and Rust host `host-rs` updated to 0.4.0 (JM-series firmware and shared host/SDK updates):
  - Added `YH-JM-6006`, `YH-JM-6012`, `YH-JM-4310`, and `YH_JM2` firmware board/motor presets (plus `YH_JM-factory` / `YH_JM2-factory`), updated `tools/` build/flash scripts, added `tools/gen_protocol.py`, `tools/package_sdk.py`, and host regression tests in `tests/`.
  - Added the 173-word `YCM3` parameter record (including `PRF2` mechanical parameters and 32-point eccentricity table), ATN2 one-click commissioning pipeline, second-order encoder harmonic compensation, real-time command lease (50 ms default), per-board current limits with I²t thermal derating, stationary bridge-disabled current-zero tracking, `0x4C0+ID` direct Iq command, `0x24` drive diagnostics, and embedded board-ID verification in the host flasher.
- Added [YH-JM2 (80 series) STEP models](mechanical/JM2/) for the full assembly, the WK5515H subassembly and 24 individual parts (excluding separate standard-hardware STEP files), and organized `mechanical/` into `JM1/` and `JM2/`.
- Firmware 1.6+ enables current inner loop by default, commissioning trials, and Classic CAN group sync for 1–16 axes
- Replaced the Python `servo_gui` / `servo_host` tools with the Rust host `host-rs` and communication SDK 0.1.0
- Updated dimensions and mass (58 mm diameter, 58 mm length, 360 g). Kits and production units ship for 24 V operation. The 32 V load test ran at 5 N·m for over five minutes; repeatability error was measured at 5 arcminutes. The 48 V bucket-load result of about 6–8 N·m and projected peak above 10 N·m are estimates. A 64 V revision requires different power MOSFETs and board-level voltage validation.
- Illustrated current-loop readouts and documented the theoretical power-up vernier span of 3.875 output turns in total.
- Listed the open-source production and Quanzhou CNC kit models separately. Their gear sets are incompatible. The [mechanical BOM](mechanical/JM1/bom/README.md) now includes standard hardware specifications and selected purchase links.
- Added the kit drawing [`YH-JM工程图 v2.pdf`](mechanical/JM1/asm/YH-JM工程图%20v2.pdf) and the 3D-printed load-test fixture and bench mount in [`mechanical/JM1/TFcad/`](mechanical/JM1/TFcad/).

- Updated website, assembly teaching, performance and purchase/order links; documented independent accessory quantities, fulfillment progress and refunds.
- Published EasyEDA Pro source and assembly STEP
- Relicensed as GPLv3 for software and CERN-OHL-S for hardware and project documentation, with a separate commercial-license template. The open-source licenses allow commercial use when their obligations are met
