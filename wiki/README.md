# CanSat documentation

Start with the [design baseline](mission/design_baseline.md) for the selected configuration and evidence limits, then the [mission proposal](mission/trn_secondary_mission_proposal.md) for the full rationale and targets. Use the [2026–27 rules note](regulations_2026-27_changes.md) for the newer requirements context; it supersedes October statements that current-season rules were unavailable.

## Find a topic

| Section | What you will find |
| --- | --- |
| [Mission and requirements](mission/README.md) | Baseline, proposal, current-season rules and PDR routing |
| [Hardware and packaging](hardware/README.md) | Board and sensor BOMs, wiring, mass/power/descent budget and temperature probe |
| [Flight software and interfaces](software/README.md) | STM32/Pi implementation, serial protocol and setup guides |
| [Navigation and wind studies](studies/README.md) | Acquisition → tracking → navigation → wind/landing, with parameter sources |
| [Mathematics and verification](mathematics/README.md) | Standalone LaTeX source, simulation audit and independent PDF review |
| [References](references/README.md) | Retained rubric, example-report assessment and external source folder |
| [History](history/README.md) | September proposal, October PCB snapshots and archived editorial artifacts |

## Which source to use

- **Selected parts:** [detailed BOM](hardware/flight_computer_bom.md); [board summary](hardware/board_bom_summary.md) for allocation.
- **Mission targets:** [live proposal](mission/trn_secondary_mission_proposal.md). Targets remain distinct from demonstrated performance.
- **Interfaces:** [wiring guide](hardware/flight_computer_connections.md), actual CAD and [serial protocol](software/stm32_pi_link_protocol.md); reference code owns message definitions.
- **Evidence:** the relevant dated report and its original run artifacts. Synthetic experiments, calculations, host/cross-builds and physical measurements are different evidence classes.
- **Current work:** [local planning index](../BOTS/PLANS/README.md), status and decisions. Availability outside this checkout must be checked.

Historical reports keep their original assumptions and dates. Do not combine their results into a claim of current flight-system qualification. Raw simulation outputs stay with their original runs under [`sim/`](../sim/README.md).

[Project README](../README.md)
