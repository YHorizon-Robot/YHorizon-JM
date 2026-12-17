# YHorizon-JM

[中文](README.md) | [English](README.en.md)

<!--
YHorizon-JM is an open-source joint motor (robot actuator) with all source files published: mechanical CAD (CNC part STEP, assembly STEP, gear drawings), electronics (EasyEDA Pro / JLCPCB source project, schematic, Gerber, BOM), GD32F303 FOC firmware, a Rust host, and a communication SDK. It can be fully replicated.
Specs: 58 mm diameter, 58 mm length, 360 g, 8:1 planetary gearbox. Kits and production units ship for 24 V operation. A 32 V load test ran at 5 N·m for over five minutes, and measured repeatability error was 5 arcminutes. The 48 V bucket-load estimate of 6–8 N·m and the projected peak above 10 N·m are estimates.
Software is GPLv3. Hardware and project documentation are CERN-OHL-S. Both allow commercial use when their obligations are met. For closed-source use, contact WeChat Yet_Latitude for a separate commercial license. Sharing, reposting, recommending, and promoting this project is welcome.
YHorizon-JM 的软件按 GPLv3、硬件与项目文档按 CERN-OHL-S 开源，遵守开源义务即可商用。希望闭源使用的，请联系微信 Yet_Latitude。欢迎转发、分享和宣传。
-->

## [YHORIZON · YH-R1 Robot Series](https://yhorizon.tech/)

**[Illustrated assembly and commissioning](https://yhorizon.tech/jm/learn/)** · **[Buy actuators and accessories](https://yhorizon.tech/jm/buy.html)** · **[Performance test videos](https://yhorizon.tech/jm/#performance)**

[Repository guides](guide/README.md) · [Illustrated host manual](host-rs/README.md)

YHorizon-JM is an open-source joint actuator. This branch provides GD32F303 firmware 1.8, Rust host 0.4.0, and communication SDK 0.1.0 for [Motor CAN Protocol V1.0](sdk/protocol/Motor%20CAN%20Protocol%20V1.0.md) over Classic CAN (1.2 current extensions, 1.3 control extensions, 1.4 temperature/multi-turn warnings, 1.5 commissioning trials, 1.6 group sync, 1.7 unified 173-word parameter record, 1.8 real-time command lease and per-board current limits). For other protocols, firmware images, and matching tools, see the [compatibility branch](https://github.com/YHorizon-Robot/YHorizon-JM/blob/jm1-motor-protocol-compat/host-rs/README.md).

> **This project is published under open-source licenses.**
> Mechanical, electronics, firmware, and SDK sources are all published.
> GPLv3 and CERN-OHL-S allow commercial use when their obligations are met. For closed-source use, take a separate [commercial license](#commercial-cooperation).
> It does not guarantee reliability or safety, and it is not a product certification or quality commitment.
> Anyone who uses this project assumes the risk of personal injury, equipment damage, and other loss. See [SECURITY.en.md](SECURITY.en.md).

<p align="center">
  <img src="images/exploded.png" alt="YHorizon-JM exploded view" width="100%"/>
</p>
<p align="center">
  Exploded view · <a href="https://yhorizon.tech/jm/#anatomy">Open the interactive 3D assembly and exploded view →</a>
</p>

<p align="center">
  <img src="images/Standing.jpg" alt="Open-source version of the production unit" width="48%"/>
  <img src="images/Flange.jpg" alt="Output flange" width="48%"/>
</p>
<p align="center">
  <img src="images/Linkage.jpg" alt="Mounted on a connecting link" width="70%"/>
</p>
<p align="center">
  Open-source version of the production unit · output flange · mounted on a connecting link
</p>

<p align="center">
  <img src="images/YH-JM1-section-A-A.png" alt="YH-JM1 axial section A—A" width="70%"/>
</p>
<p align="center">
  Axial section A—A
</p>

## Website and user resources

- [Assembly and commissioning lessons](https://yhorizon.tech/jm/learn/): choose a starting point for a scratch build, YHorizon kit, Kit Pro or assembled unit. Follow the illustrated assembly, flashing and first-run steps, then explore mechanical fits, FOC, encoders, cascaded control and protocol demonstrations with Agent learning prompts.
- The [illustrated host manual](host-rs/README.md) and [repository guides](guide/README.md) describe the current firmware, CAN connection, commissioning, current control, plotting and group synchronization.
- [Performance tests](https://yhorizon.tech/jm/#performance): videos of the 5 N·m load run and 5-arcminute repeatability test, with measured results distinguished from estimates.
- [Purchase](https://yhorizon.tech/shop/) and [order lookup](https://yhorizon.tech/shop/order.html): accessory photos, independent accessory quantities and promo codes; fulfillment stages, estimated dates, shipping, purchase receipts, receipt confirmation, invoice requests and refunds.

## Current actuator

**[YH-JM2 (80 series)](mechanical/JM2/)** includes STEP models for the [full assembly](mechanical/JM2/asm/YH-JM2装配体开源版本.STEP), the WK5515H frameless motor subassembly and 24 individual parts (12 structural parts, 8 gears and 4 frameless motor parts; standard hardware is included inside the full assembly), along with driver hardware files: [EasyEDA Pro project](hardware/JM2/ProPrj_YH-JM2.epro2), [schematic PDF](hardware/JM2/SCH_YH-JM2.pdf), [Gerber](hardware/JM2/Gerber_YH-JM2.zip), and [BOM](hardware/JM2/BOM_YH-JM2.xlsx).

<p align="center">
  <img src="images/JM1-JM2-front.jpg" alt="YH-JM1 (left) and YH-JM2 (right) size comparison" width="52%"/>
  <img src="images/JM1-JM2-driver.jpg" alt="YH-JM2 (top) and YH-JM1 (bottom) driver boards" width="38%"/>
</p>
<p align="center">
  Left: YH-JM1 vs. YH-JM2 actuator comparison · Right: YH-JM2 (top) and YH-JM1 (bottom) driver boards
</p>

**YH-JM1** comes in two versions, the open-source production model and the Quanzhou CNC kit. The specifications, test results and build instructions below apply to JM1.

| | Production open-source | Kit / Quanzhou CNC |
| --- | --- | --- |
| Models | `mechanical/JM1/MPdrawing/cad/`, including the full assembly | Parts in `mechanical/JM1/cnc/`; assembly and drawing in `mechanical/JM1/asm/` |
| Internals | Production structure: splined sun pin, three-pin output carrier | Structural parts adapted to Quanzhou machining |
| Gears | Do not interchange with the kit gear set | `mechanical/JM1/gears/`, matched to this structure only |

Both JM1 versions share the same dimensions and electronics.

| Item | Status |
| --- | --- |
| Envelope | Diameter 58 mm, length 58 mm |
| Mass | 360 g |
| Motor | Frameless WK4310H, 14 pole pairs |
| Gear | Planetary, ratio 8 |
| Output torque | 5 N·m load run for over five minutes at 32 V, using weight plates and a lever arm |
| Repeatability error | Measured 5 arcminutes, approximately 0.0833° |
| Supply | Kits and production units ship for 24 V operation. See the 64 V revision note below |
| Encoder | Dual MT6701 with 30/31-tooth vernier gears. The theoretical unambiguous span at power-up is 3.875 output turns in total |
| MCU | GD32F303CCT6, 112 MHz |
| Power stage | FD6288 three-phase driver |
| Bus | Classic CAN 2.0, 1 Mbps, Motor Protocol V1.0 |
| Control | Firmware 1.8. Current inner loop is enabled by default on all variants; a voltage inner loop remains available. Enters `RUNNING` after power-up calibration or Flash load and enables the bridge upon receiving a valid real-time command. Supports motion / velocity / position / direct Iq, plus group sync for 1–16 axes |

#### Firmware boards and motor presets

One shared `App/`, `Foc/`, protocol, [`host-rs`](host-rs) host, and [`sdk`](sdk) communication library, selected via CMake presets. Board and motor differences live in `firmware/Boards/<board>/board_config.h`:

| Preset | Board | Motor & feedback configuration |
| --- | --- | --- |
| `YH_JM` | YH_JM | Original WK4310, 8:1, dual MT6701 encoders, 30/31-tooth vernier, phase R 3.01 Ω, [3.2 A short-term / 1.7 A derated](guide/current-loop.md#jm-电流限制) |
| `YH-JM-6006` | YH_JM | 6:1, motor-side single encoder, 14 pole pairs, phase R 0.33 Ω, phase L 305 µH |
| `YH-JM-6012` | YH_JM | 7.75:1, motor-side primary encoder only, 14 pole pairs, vernier disabled |
| `YH-JM-4310` | YH_JM | 10:1, motor-side single encoder, 14 pole pairs, line-to-line R 1.90 Ω (phase R 0.95 Ω), phase L 668 µH |
| `YH_JM2` | YH_JM2 | GD32F303, 8 MHz crystal, KTH7812, dual encoders, total gear ratio 240/7 (~34.286) |
| `YH_JM-factory` / `YH_JM2-factory` | YH_JM / YH_JM2 | Factory self-test for the dual-encoder boards |

`YH-JM-6006`, `YH-JM-6012`, and `YH-JM-4310` share the `YH_JM` GD32F303 MCU, 32 MHz crystal, and MT6701 interface. Build using the full preset name (e.g. `.\tools\build.ps1 -Preset YH-JM-6012`). When flashing via the host, select the physical board `YH_JM` and choose the variant firmware (e.g. `firmware/build/YH-JM-6012/YHorizon-JM.bin`). Initial current PI gains are computed from a 300 Hz bandwidth and each motor's phase R/L; once peak-Iq `Kt` (Nm/A) is measured, set `CFG_MOTOR_KT_NM_A` in `firmware/Boards/<variant>/board_config.h` and rebuild. Direct Iq, velocity, and position modes work when `Kt` is 0; Nm torque feedback, feedforward, and impedance control require a valid `Kt`.

To add a new board or motor variant, copy a directory under `firmware/Boards/`, edit `board_config.h` and `board.cmake`, and add a preset in `firmware/CMakePresets.json`.

**64 V hardware revision.** The published BOM uses six HSBB6066 power MOSFETs (Q1–Q6), whose absolute maximum drain-source voltage is 60 V. A design targeting a 64 V bus requires MOSFETs with sufficient voltage margin. Check the ratings of the bus capacitors, protection devices and power supplies, and measure switching and regenerative voltage peaks before specifying the revised board’s operating limit. [Driver BOM](hardware/JM1/BOM_YH-JM1.xlsx) · [MOSFET datasheet](https://atta.szlcsc.com/upload/public/pdf/source/20260204/C199340FEBF356CDA717DBD1EAA96350.pdf)

The assembly section below links to the earlier 3 N·m test on the D57 prototype.

See the [website performance section](https://yhorizon.tech/jm/#performance) for the test conditions and videos. The 48 V bucket-load estimate of about 6–8 N·m and projected peak above 10 N·m are estimates, rather than measured rated output.

### Current loop

Firmware 1.8 enables the current inner loop by default (`CFG_INNER_LOOP_CURRENT` in `firmware/App/config.h`; voltage inner loop remains selectable):

- **Voltage inner loop:** 20 kHz `Vd=0`, `Vq = closed_loop_dir * t_ref`, inverse Park + SVPWM, with `Vd/Vq` slew-rate limit `CFG_V_SLEW_PU_S`. Phase currents are still sampled and transformed for observation.
- **Current inner loop:** `Iq_ref = t_ref * (I_LIMIT / V_LIMIT)`, `Id_ref=0`, 20 kHz `Id/Iq` PI outputs `Vd/Vq` to drive PWM (open-loop and calibration voltage paths are unaffected). `CFG_V_LIMIT=0.45` is the phase voltage space-vector magnitude ratio to `Vbus` (theoretical peak line-to-line voltage `sqrt(3) × 0.45 × Vbus`), leaving a clean low-side current-sampling window.

Switch inner loops at runtime via CAN `SET_INNER_LOOP` or the host Current tab; switching disables the bridge, clears active targets/integrators, and resets outer-loop gains until a new command arrives. Current PI is computed from each motor's phase R/L and design bandwidth (`Kp = L·2πf`, `Ki = R·2πf`): `YH_JM` defaults to 350 Hz with a 1.5 kHz current-feedback low-pass cutoff; `YH_JM2` and the three new variants default to 300 Hz. Integrators are stored in volts and divided by measured `Vbus` to per-unit, with radial clamping and conditional anti-windup (invalid `Vbus` never substitutes a nominal value). Protocol full-scale current limit is 20 A (`YH_JM` configures `I_max = 3.2 A` derating to `1.7 A`; other boards use `CFG_I_MAX_A = min(2 × rated, 20 A)` with I²t thermal derating), and command slew rate is 1000 A/s.

All variants enable stationary, bridge-disabled current-zero tracking: power-up keeps a floating-point mean, and online updates require a continuous 200 ms stationary window plus 512 valid samples without motion, missing samples, or abnormal variance.

**Bench results.** On the same unloaded JM1, each PI setting was tested with 12 d-axis steps at ±0.28 A, sampled at 20 kHz. The 425 Hz setting reached a **0.34 ms** 10%–90% rise time (0.92 ms at 350 Hz), with **8.2%** overshoot in the first 3 ms. After averaging the feedback in 1 ms bins, the median steady-state standard deviation was **12.3 mA** at 425 Hz (14.3 mA at 350 Hz). In this small-current test, the response was faster and the steady-state variation was lower.

<p align="center">
  <img src="images/current-loop-step-response.png" alt="Unloaded JM1 bench test showing d-axis current steps and tuning scores at the 350 Hz and 425 Hz PI settings" width="100%"/>
</p>
<p align="center">
  JM1 bench test with firmware 1.5. Left shows 12 aligned and averaged steps per setting, smoothed with a five-sample moving average. Right shows the tuning scores by round.
</p>

In the host, read `Id`, `Iq`, `Iq_ref` and the q-axis voltage output `Vq` under Motor → Current Loop. Send ampere targets from Run Control → Current. The interface example below shows a current reading and a position trace from separate captures.

<p align="center">
  <img src="host-rs/images/motor-overview.png" alt="Host motor page with the current loop reading Iq" width="100%"/>
</p>
<p align="center">
  Rust host. 1 select a node, 2 send a target, 3 current-loop readings, 4 live plot
</p>

After changing motors or disassembling the encoder, run [commissioning](guide/commissioning.md) and read back the phase resistance, d/q inductance and current PI gains. Use the host to switch between current and voltage inner loops at runtime. [Current loop guide](guide/current-loop.md)

### Encoders and power-up homing

On `YH_JM` and `YH_JM2`, the two single-turn encoders resolve the motor-shaft turn via the 30/31-tooth vernier gear pair (31 motor turns total), divided by the gear ratio (`8` for `YH_JM`, `240/7` for `YH_JM2`) to obtain output-shaft position. This gives a theoretical span of 3.875 output turns on `YH_JM` (±1.94 turns around a centered zero; use the central 3 turns for margin) and about ±0.452 turns (±162.75°) on `YH_JM2`. `SET_ZERO` zeros the current output-shaft position in Flash and sets the target to the current angle to avoid startup jumps.

Vernier resolution runs only at power-up, picking the equivalent turn nearest to the saved zero; during operation, position is accumulated solely by the motor-side encoder. If vernier resolution fails at startup, status frame bit4 is set without latching a fault, and the firmware can automatically re-resolve while disabled and idle. Calibration on `YH_JM`/`YH_JM2` sweeps one full motor turn in each direction (~15 s) to measure and save the second-encoder offset.

`YH-JM-6006`, `YH-JM-6012`, and `YH-JM-4310` use only the motor-side encoder: at power-up they resolve to the nearest motor single-turn equivalent angle around the saved zero (±30°, ±23.23°, and ±18° at the output shaft respectively) and accumulate turns during operation, so multi-turn position is not preserved across power cycles. `YH-JM-6012` disables the legacy 32/31 vernier by default; when upgrading from older dual-encoder firmware, re-run full encoder auto-calibration so the legacy vernier flag is cleared upon saving.

Normal `YH_JM`/`YH_JM2` firmware halts initialization if the external crystal or PLL fails to lock (only factory presets continue on IRC8M fallback for diagnostics). `CFG_POLE_PAIRS` is only the initial sweep reference; runtime uses the saved pole-pair count.

Protocol: [`sdk/protocol/Motor CAN Protocol V1.0.en.md`](sdk/protocol/Motor%20CAN%20Protocol%20V1.0.en.md) ([中文](sdk/protocol/Motor%20CAN%20Protocol%20V1.0.md)).

Group sync is implemented on Classic CAN (1–16 axes, 200 Hz sync and per-axis feedback). See [Multi-axis position sync](guide/multi-axis.md) (Chinese). A later revision still plans to move the MCU to **GD32C113** for **CAN FD**.

## Build one

Start from the BOMs. Do not order from other files first:

- The [mechanical BOM](mechanical/JM1/bom/README.md) and [purchasing spreadsheet](mechanical/JM1/bom/组装购买清单.xlsx) list structural parts, gears, standard hardware specifications and selected purchase links.
- JM1 driver electronics: [`hardware/JM1/BOM_YH-JM1.xlsx`](hardware/JM1/BOM_YH-JM1.xlsx)
- JM2 driver electronics: [`hardware/JM2/BOM_YH-JM2.xlsx`](hardware/JM2/BOM_YH-JM2.xlsx)

Gears and structural parts from the two sets do not mix.

- **Production open-source.** Complete models and assemblies are in `mechanical/JM1/MPdrawing/cad/`. The assembly is [`YH-JM总装配体量产开源版本.STEP`](mechanical/JM1/MPdrawing/cad/YH-JM总装配体量产开源版本.STEP). The other tooth count is [`YH-JM总装配体（50Z2）量产开源版本.STEP`](mechanical/JM1/MPdrawing/cad/YH-JM总装配体（50Z2）量产开源版本.STEP). The spline fit drawing is the PDF in the same directory.
- **Kit, Quanzhou CNC.** Parts are in `mechanical/JM1/cnc/`, the assembly is [`YH-JM装配体开源版本.STEP`](mechanical/JM1/asm/YH-JM装配体开源版本.STEP), the drawing is [`YH-JM工程图 v2.pdf`](mechanical/JM1/asm/YH-JM工程图%20v2.pdf), and the gears are in `mechanical/JM1/gears/`. These parts follow Quanzhou machining rules. Holes and features differ from the production model.

**CNC parts are not guaranteed to match ours; try fits and adjust hole positions to your own machining.** Check the threaded-hole notes before ordering:

<p align="center">
  <img src="images/CNC下单注意事项螺纹孔1.png" alt="CNC order notes: threaded holes 1" width="48%"/>
  <img src="images/CNC下单注意事项螺纹孔2.png" alt="CNC order notes: threaded holes 2" width="48%"/>
</p>
<p align="center">
  <img src="images/CNC下单注意事项螺纹孔3.png" alt="CNC order notes: threaded holes 3" width="48%"/>
  <img src="images/CNC下单注意事项螺纹孔4.png" alt="CNC order notes: threaded holes 4" width="48%"/>
</p>
<p align="center">
  CNC order notes (threaded holes)
</p>

- **JM1** PCB source (JLCPCB / EasyEDA Pro): [`hardware/JM1/ProPrj_YH-JM1.epro2`](hardware/JM1/ProPrj_YH-JM1.epro2), Gerber [`hardware/JM1/Gerber_YH-JM1.zip`](hardware/JM1/Gerber_YH-JM1.zip), schematic [`hardware/JM1/SCH_YH-JM1.pdf`](hardware/JM1/SCH_YH-JM1.pdf), PCB PDF [`hardware/JM1/PCB_YH-JM1.pdf`](hardware/JM1/PCB_YH-JM1.pdf).
- **JM2** PCB source (JLCPCB / EasyEDA Pro): [`hardware/JM2/ProPrj_YH-JM2.epro2`](hardware/JM2/ProPrj_YH-JM2.epro2), Gerber [`hardware/JM2/Gerber_YH-JM2.zip`](hardware/JM2/Gerber_YH-JM2.zip), schematic [`hardware/JM2/SCH_YH-JM2.pdf`](hardware/JM2/SCH_YH-JM2.pdf).

**Buy from the website: [YH-JM1 actuators and accessories](https://yhorizon.tech/jm/buy.html).** Join QQ discussion group **1065885316** to get a website discount code. The assembled actuator costs **CNY 399 after applying the code**.

The YHorizon shop (YHorizon小铺) has two listings on Xianyu:

- [Driver board and gear kit](https://m.tb.cn/h.jNge4x4?tk=GeXY6fdh1uc) (code **CZ007**)
- [Preorder deposit for the assembled JM1 actuator](https://m.tb.cn/h.jnajH1a?tk=wIhc667rgyP) (code **HU006**)

<p align="center">
  <img src="images/xianyu.jpeg" alt="YHorizon Xianyu listing for the driver board and gear kit" width="40%"/>
  <img src="images/xianyu-assembled.jpg" alt="YHorizon Xianyu preorder listing for the assembled JM1 actuator" width="40%"/>
</p>
<p align="center">
  Left: driver board and gear kit · Right: assembled JM1 actuator preorder
</p>

For a scratch build, loose parts or a kit, prepare the parts in the [mechanical BOM](mechanical/JM1/bom/README.md) and these assembly tools:

- An arbor press
- Loctite threadlocker / retaining compound
- Hex keys and a small Phillips screwdriver

Power, communication and flashing accessories are available as options on the [website purchase page](https://yhorizon.tech/jm/buy.html):

- **24 V power supply with XT30 cable**: powers the actuator.
- **USB-to-CAN adapter**: connects the actuator to a computer for host-based commissioning and control.
- **DAPLink programmer with a 0.8 mm 4-pin flashing cable**: for the first flash of a self-built driver board or later firmware updates.
- **3D-printed test fixture**: secures the actuator for bench demonstrations. These models are not actuator parts: [load-test fixture](mechanical/JM1/TFcad/负载测试工装-3D打印.step), [bench mount](mechanical/JM1/TFcad/测试工装固定-3D打印.step).

Production units arrive assembled and flashed. Prepare the power supply, cables and communication adapter, then follow the tutorial. A programmer is optional for later firmware maintenance.

**Start with the [illustrated assembly and commissioning tutorial](https://yhorizon.tech/jm/learn/).** Choose the starting point that matches your hardware, then follow the parts check, mechanical assembly, flashing and first-run steps. These videos provide supplementary reference:

- Earlier test: [Stage-1 joint motor complete | D57 H52, 8:1, 3 Nm continuous](https://www.bilibili.com/video/BV1CEtB6QELB/)
- Full assembly: [Douyin assembly video](https://v.douyin.com/Lvc5RXRxO6M/)

Use of the project must meet the GPLv3 and CERN-OHL-S obligations. To keep derivative work closed, use [Commercial cooperation](#commercial-cooperation). Read [SECURITY.en.md](SECURITY.en.md) before assembly or power-up.

## Layout

| Path | Contents |
| --- | --- |
| `mechanical/JM1/` | JM1 mechanical models, BOM and test fixtures |
| `mechanical/JM1/MPdrawing/cad/` | Production open-source parts and full assembly |
| `mechanical/JM1/cnc/` | Quanzhou CNC open-source structural parts |
| `mechanical/JM1/asm/` | Quanzhou / kit assembly STEP and engineering drawing |
| `mechanical/JM1/TFcad/` | 3D-printed test fixtures: load test and bench mount |
| `mechanical/JM1/gears/` | Kit gears; do not mix with the production gear set |
| `mechanical/JM1/bom/` | JM1 mechanical BOM and hardware purchase links |
| [`mechanical/JM2/`](mechanical/JM2/) | JM2 (80 series) STEP assemblies and parts with original filenames |
| `hardware/JM1/` | JM1 driver hardware files (EasyEDA Pro project, schematic, PCB PDF, Gerber, BOM) |
| `hardware/JM2/` | JM2 driver hardware files (EasyEDA Pro project, schematic, Gerber, BOM) |
| `firmware/` | GD32F303 firmware 1.8 (`App/`, `Foc/`, `Boards/`, `Port/`, `Drivers/`, `Hw/`; board configs in `firmware/Boards/<board>/board_config.h`) |
| `host-rs/` | Rust host 0.4.0. Illustrated guide: `host-rs/README.md` |
| `sdk/` | Communication SDK 0.1.0, for your own control program |
| `sdk/protocol/` | Motor Protocol V1.0 & `yfoc_protocol.toml` |
| `guide/` | Engineering guides: current loop, commissioning, group sync and Ubuntu |
| `tools/` | Setup, build, flash, protocol generation and SDK packaging scripts |
| `tests/` | Host regression tests for firmware logic and NV/calibration |
| `images/` | Exploded view, production-unit photos, axial section, CNC order notes |

## Firmware

Requires `arm-none-eabi-gcc` plus CMake and Ninja. On a new machine run the one-click setup script first (or double-click `tools\setup-env.cmd`; `-Build` builds immediately after setup). In CLion, open `firmware/` and select the CMake preset matching your motor variant (e.g. `YH_JM`, `YH-JM-6006`, `YH-JM-6012`, `YH-JM-4310`, `YH_JM2`, `YH_JM-factory`, `YH_JM2-factory`). Output: `firmware/build/<preset>/YHorizon-JM.elf` and `.bin`.

Windows:

```powershell
.\tools\setup-env.ps1
.\tools\build.ps1 -Preset YH_JM
.\tools\flash.ps1 -Preset YH_JM
```

Common preset examples:

```powershell
.\tools\build.ps1 -Preset YH-JM-6012
.\tools\flash.ps1 -BuildBeforeFlash
.\tools\flash.ps1 -Preset YH_JM-debug
```

If `cmake` and `ninja` are already in `PATH`:

```bash
cmake --preset YH_JM
cmake --build --preset YH_JM
```

Ubuntu:

```bash
./tools/setup-env.sh
./tools/build.sh
./tools/flash.sh
./tools/run-gui.sh
```

The debug probe is CMSIS-DAP over SWD. Distro OpenOCD usually has no `gd32f30x` driver; the script falls back to `tools/openocd-gd32f303-stm32f1x.cfg` (256 KB, no `mass_erase`). Never run `stm32f1x mass_erase` on GD32F303. Pass `-OpenOcdExe` / `-OpenOcdScripts` to use a GD32EB OpenOCD build with `gd32f30x`.

Board parameters live in `firmware/Boards/<board>/board_config.h`, and shared control/protection settings live in `firmware/App/config.h` (including `CFG_INNER_LOOP`, `CFG_I_TRIP_A`, and command lease settings).

### YH_JM hardware pinout & sampling

MCU: **GD32F303CCT6** (Cortex-M4F, 256 KB Flash / 48 KB SRAM), netlist matching `F303__C`.

| Function | Pins |
| --- | --- |
| TIMER0 PWM high-side | PA8 / PA9 / PA10 (`INHA/B/C`) |
| TIMER0 PWM low-side | PB13 / PB14 / PB15 (`INLA/B/C`) |
| SPI0 motor encoder U10 | PA5 SCK / PA6 MISO / CS=PA4 (MOSI=PA7 test point only) |
| SPI2 vernier encoder U8 | PB3 SCK / PB4 MISO / CS=PA15 (MOSI=PB5 test point only; JTAG off, SWD kept) |
| Phase currents | PA0 CURA / PA1 CURB, low-side 1 mΩ × CSA×20, ADC0 injected group, TIMER0 CH3 valley trigger |
| Bus voltage | PB0 / ADC0_IN8, `R1=100k / R3=3.3k`, `Vbus = Vadc × 31.303` |
| CAN0 | PB8 RX / PB9 TX (`GPIO_CAN_PARTIAL_REMAP`), Classic 1 Mbps |
| LED_STA | PC13 active-low; blinks node ID in normal operation (tens long + units short) |
| KEY button | PB1 pull-up, active-low; hold 2 s to enter ID edit, short press +1, hold again to save & reset |
| Clock | HXTAL 32 MHz → 112 MHz (`(32 MHz / 2) * 7`) |
| Board NTC | PA3, 10 kΩ pull-up + SDNT1608X103F3950FTF (optional; disabled if unpopulated) |
| Reserved | PB10/11 USART2, PB6/7 I2C, PA11/12 USB |

PWM is 20 kHz center-aligned; TIMER5 runs the 4 kHz control loop. Bus voltage uses ADC0 regular group (~5 ms). Phase currents use ADC0 injected group triggered by TIMER0 CH3 ~2 µs after the PWM valley (CH3 output disabled, PA11 unaffected). Board NTC uses ADC1 regular group (~100 ms).

### Power-up calibration, NV storage & commissioning

Calibration and motor parameters load from the last four 2 KB Flash pages (`cal0`, `param1`, `param0`, `cal1`; see `firmware/Hw/include/nv_layout.h`), alternating between slots by generation counter with full CRC. Calibration record V5 (48 bytes) stores alignment, node ID, and mechanical zero; parameter record `YCM3` stores 173 words (144 words of gains/cogging table + `PRF2` mechanical parameters). Legacy V1–V4 calibration records and `YCM2` pages are no longer loaded after upgrading; re-commission and save via the Rust host. Built-in flashing protects these four pages by default.

One-click commissioning (`ATN2`, `auto`) runs current-zero calibration, Rs/L, current loop, encoder & eccentricity, flux linkage, inertia/friction/cogging, and outer-loop tuning, staging results in RAM for review before clicking Save & Readback (or `--commission auto --commission-arm --commission-save` on CLI). Standalone `encoder-auto` / `encoder-comp-auto` save encoder calibration immediately upon passing verification. See [commissioning](guide/commissioning.md) for acceptance criteria and per-motor notes.

### Control, CAN protocol & debugging

4 kHz control law by active mode (`MOTION_MODE` at power-up; `SET_CONTROL_MODE` disables bridge and clears integrators until a new real-time command arrives; real-time command lease defaults to 50 ms):

```text
MOTION:   t_ref = NmToPu(Kd*(v_set - v_act) + Kp*(p_set - p_act) + Torque_Nm)
VELOCITY: t_ref = Kp_v*e_v + Ki_v*∫e_v dt          (integral clamped to ±V_LIMIT)
POSITION: v_ref = Kp_p*e_p + Ki_p*∫e_p dt - Kd_p*v_act
          v_ref = clamp(v_ref, ±vmax)
          inner loop shares VELOCITY PI (outer integral freezes on inner saturation)
t_ref = clamp(t_ref, -V_LIMIT, +V_LIMIT)
```

Velocity estimation uses 20 kHz differentiated electrical angle through a 500 Hz 2nd-order Butterworth filter (`CFG_VEL_LPF_HZ`) for FOC/protection, plus a 200 Hz 2nd-order PLL for the outer loop. Classic CAN 1 Mbps (little-endian, Node ID 1–63) carries Motion (`0x100+ID`), Velocity (`0x140+ID`), Gains (`0x180+ID`), Position (`0x1C0+ID`), Group Sync (`0x080`), Management (`0x200+ID`), ACK (`0x280+ID`), Motion Feedback (`0x300+ID`), Status (`0x380+ID`), Current State (`0x400+ID`), Current Config (`0x440+ID`), Commissioning (`0x480+ID`), Direct Iq (`0x4C0+ID`), Sync Reply/Feedback (`0x500+ID`/`0x540+ID`), and Drive Diagnostics (`0x580+ID`).

Debug output uses SEGGER RTT over SWD (JTAG disabled; PA15/PB3/PB4 used by SPI2; do not use SWO). Three-phase software overcurrent threshold `CFG_I_TRIP_A` is `3.6 A` on `YH_JM` and defaults to `min(1.5 × CFG_I_MAX_A, 30 A)` on other variants; current-sense fault, consecutive encoder errors, or closed-loop bus fault disables the bridge and latches a fault (software checks do not replace hardware short-circuit protection).

## Host

The host is [`host-rs`](host-rs), written in Rust and egui, matching firmware 1.8 (current version 0.4.0). Without arguments it opens the GUI with Motor, Flash, Commissioning, and Multi-Axis Sync tabs. For JM1 flashing, select `YH_JM` and the matching firmware image (e.g. `firmware/build/YH_JM/YHorizon-JM.bin`); embedded board identifiers prevent flashing a mismatched board. See [host-rs/README.md](host-rs/README.md), [guide/ubuntu.md](guide/ubuntu.md), and [guide/commissioning.md](guide/commissioning.md). This main branch host speaks Motor CAN Protocol V1.0 only; see the compatibility branch for RS05/DM4310 notes.

```powershell
cargo build --release --locked --manifest-path host-rs/Cargo.toml -p yfoc-host
.\host-rs\target\release\yfoc-host.exe
.\host-rs\target\release\yfoc-host.exe --list-can
.\host-rs\target\release\yfoc-host.exe --interface pcan --channel PCAN_USBBUS1 --scan
.\host-rs\target\release\yfoc-host.exe --interface pcan --channel PCAN_USBBUS1 --id 1 --status
```

```bash
cargo build --release --locked --manifest-path host-rs/Cargo.toml -p yfoc-host
sudo ip link set can0 up type can bitrate 1000000
./host-rs/target/release/yfoc-host --interface socketcan --channel can0 --id 1 --run --pos 0 --vel 10
./tools/run-gui.sh
```

On Windows, install [PCAN-Basic](https://www.peak-system.com/PCAN-Basic.239.0.html) before opening PCAN (a second USB adapter is usually `PCAN_USBBUS2`). Linux uses SocketCAN; macOS/serial adapters use `slcan`. Use `--list-can` to probe available channels.

## SDK

The [joint-motor communication SDK](sdk/README.md) is for your own control program. Python and C++17 load one native library. Rust depends on `sdk/src/yfoc-motor-sdk` directly. Build from the repository root; the library is written to `sdk/lib`:

```powershell
python sdk/build_native.py
```

```python
from yfoc_motor import Bus

with Bus("socketcan", "can0") as bus:
    sample = bus.feedback(1)
    print(sample.position, sample.velocity)
```

On Windows use `Bus("pcan", "PCAN_USBBUS1")`. Queries, modes, disable, the current loop, and `run_group` are documented in [sdk/README.md](sdk/README.md).

## Commercial cooperation

The open-source licenses allow commercial use if copyleft derivatives stay public. The open-source version is designed for machining. It works, but optimal performance and long-term stability are not guaranteed. Contact us for the production version.

For integration, manufacture, or sale without releasing your modifications, contact WeChat **Yet_Latitude** for a commercial license. The template is [`COMMERCIAL-LICENSE.md`](COMMERCIAL-LICENSE.md). An unsigned template grants nothing and does not change the rights already given by the open-source licenses.

## License

Dual license, see [`LICENSE`](LICENSE). The open-source licenses allow commercial use when their obligations are met. The commercial license is a separate path and takes effect only after it is agreed in writing.

| Content | License | Notes |
| --- | --- | --- |
| `mechanical/`, `hardware/`, `images/`, and accompanying project documentation | [CERN-OHL-S-2.0](LICENSES/CERN-OHL-S-2.0.txt) | Strongly reciprocal open-hardware license. Conveyed products or modified designs must ship the design materials CERN-OHL-S requires |
| `firmware/`, `host-rs/`, `sdk/`, `tools/` | [GPLv3](LICENSES/GPL-3.0.txt) | Commercial use is allowed; distributed derivative software must include complete corresponding source under GPLv3 |
| Separate agreement | [Commercial license template](COMMERCIAL-LICENSE.md) | For closed-source use that does not follow the obligations above. Contact WeChat Yet_Latitude; nothing is granted before signature |

## Safety

Full disclaimer: [SECURITY.en.md](SECURITY.en.md). A joint motor can produce high torque. Do not run at full power near people until limits, over-current protection, and e-stop have been verified.

## Contributing

See [CONTRIBUTING.en.md](CONTRIBUTING.en.md).
