# CANSAT

CanSat primary temperature/pressure telemetry, terrain-relative navigation during passive parachute descent, and image-derived wind profiling. The selected design combines a Raspberry Pi Zero 2 W and STM32F405; see the [design baseline](wiki/mission/design_baseline.md) for parts, interfaces and evidence limits.

## Start here

- **New machine?** Follow [SETUP.md](SETUP.md): clone, run `setup.ps1` / `setup.sh`, then verify.
- [Documentation index](wiki/README.md) — mission, hardware, software, studies and mathematics.
- [Mission and current-season requirements](wiki/mission/README.md) — proposal, baseline and the recorded 2026–27 rules changes.
- [Hardware](wiki/hardware/README.md) — POWER / MAIN / RF BOMs, wiring, packaging and calculated budgets.
- [Flight software](wiki/software/README.md) — implementation report, serial protocol, firmware and Pi setup.
- [Local planning index](BOTS/PLANS/README.md) — current work, decisions, PDR and handoffs.

Study results are synthetic or calculated unless explicitly identified otherwise. Host checks and cross-builds do not establish target execution, physical calibration or flight performance. The [study index](wiki/studies/README.md) and [mathematics index](wiki/mathematics/README.md) distinguish the retained evidence and its assumptions.

## Project layout

| Folder | Contents |
| --- | --- |
| `pcb/` | Schematics, layouts and parts libraries |
| `code/` | Firmware, Pi/ground software and data processing |
| `cad/` | Mechanical designs and assembly models |
| [`sim/`](sim/README.md) | Simulation code, analyses and retained results |
| [`wiki/`](wiki/README.md) | Current documentation, references and history |
| [`BOTS/PLANS/`](BOTS/PLANS/README.md) | Plans, status, decisions and evidence records |
| `BOTS/AGENTS/` | Agent role notes, workflow skills and Claude memory seeds (installed by the setup scripts) |

The previous KiCad projects were cleared on 29 October 2026 to restart PCB design. [Earlier hardware reviews](wiki/history/hardware/README.md) describe their dated CAD state, not the current board. Inspect actual project files before manufacturing.

For software checks, start with the [implementation report](wiki/software/flight_software.md) and `code/tools/verify_flight.py`; use the Python environment and toolchain documented for the build. For physical readiness and remaining work, follow the local status and subsystem records.

## Licenses

Following ATLAS, hardware designs in `pcb/` and `cad/`, and hardware circuit netlists in `sim/`, use [CERN-OHL-S-2.0](LICENSE-HARDWARE). Software in `code/` and simulation scripts in `sim/` use [GPL-3.0-only](LICENSE-SOFTWARE).
