/*
Copyright (C) 2026 Diptopal Basu (embeddedfreedom)

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/

# Furuta (Rotary Inverted Pendulum)

Model directory: `models/rotary_inverted_pendulum/`.

## Build

| Command | Output |
|---|---|
| `make` | SIL simulator: `build/furuta/furuta_sim` |
| `make -f Makefile_HIL` | HIL host: `build/furuta/furuta_sim_hil` plus STM32F411 firmware (`MDCS_HIL.out`, `MDCS_HIL.bin`, `output.map`) in the same folder |

`make clean` (either Makefile) removes the whole `build/furuta/` folder, including both SIL and HIL artifacts.

## Run

Create the socat bridges first (see the repo-root `README.md` or `AGENTS.md`), then from this directory:

```bash
../../build/furuta/furuta_sim
```

Keys while running: `S` = enable compensator, `T` = disable, `Q` = quit.

Telemetry is the 6-value stream `<theta1 theta2 theta1_dot theta2_dot torque command_voltage>` (arm angle, pendulum angle, their rates, torque, commanded voltage); the 3D animation and plotter read the socat PTY links from `framework/common/mdcs_config.h` (edit there if you move machines), both at 115200 baud.

## Architecture documentation

Three reverse-engineering documents in `docs/` describe how this model works end to end: `furuta_sim.md` for the C simulator, `furuta_visualiser.md` for the two Python visualisers, and `furuta_hil.md` for the host/MCU path. They are written against Furuta, but they are **largely generic** — the architecture is shared, so the same documents apply to the pendulum, flywheel, and furnace with model-specific details substituted.

| File | Scope | Cross-model coverage |
|---|---|---|
| `docs/furuta_sim.md` | `simulator/furuta_sim.c` line by line: 20 kHz RK4 plant, encoder/decoder, noise models, Z-pulse correction, 1 kHz control boundary, absolute-deadline timing, telemetry | Generic; §10 generalises to the other simulators |
| `docs/furuta_visualiser.md` | `visualiser/furuta_animation.py` and `furuta_telemetry.py`: the socat PTY data path, both parsers, the OpenGL scene, the pyqtgraph dashboard | Generic; §6 compares all four visualiser pairs |
| `docs/furuta_hil.md` | The host/MCU split, the 12-byte frame, the TinyUSB wrapper layer, the STM32 firmware image, and SIL-vs-HIL compensator parity | Generic; documents the shared `hil/hil_STM32F4/` firmware used by every model |

All three are MarkText-ready Markdown and describe the code as it is, including known rough edges; they are not part of the build.

**Scope note:** the documents use Furuta as the reference implementation because it is the cleanest complete example, but the architecture they describe — the fixed-step plant, the 1 kHz control boundary, the socat telemetry path, and the host/MCU split — is shared by the pendulum, flywheel, and furnace. With model-specific details substituted, they are more or less applicable to all four models, and `furuta_hil.md` explicitly covers the shared `hil/hil_STM32F4/` firmware.

## Gain derivation (Python)

The LQR design script is embedded in `models/rotary_inverted_pendulum/docs/Complete_derivation_Rotary_inverted_pendulum.md` §5 (Jacobian) and §6 (Numerical Implementation). It reproduces all four checked-in gains (`k1`, `k2`, `k3`, `k4`).

The older MIT-licensed `Complete_derivation_Rotary_Inverted_Pendulum.pdf` is superseded by the GPLv3 `Complete_derivation_Rotary_inverted_pendulum.md`; it is kept only as a local, untracked copy.

## HIL

Build the host binary and the MCU firmware with `make -f Makefile_HIL`; the MCU law is `compensator/compensator_STM32F411.c`. The 12-byte frame format, flashing steps (`0x08000000`), and runtime notes are in the repo-root `README.md` §6 and in `docs/furuta_hil.md`.

**Firmware:** the law is float-only. It includes `<math.h>` and calls `fabsf`, which compiles to a single-precision instruction; a forced rebuild (`make -B -f Makefile_HIL`) shows no `__aeabi_d*` or libm symbols in `MDCS_HIL.out`.
