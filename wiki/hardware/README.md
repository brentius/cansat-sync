# Hardware and packaging

The BOM defines selected parts. Wiring notes describe intended connections; calculated budgets and dated CAD checks do not qualify a flight article.

| Read | Purpose |
| --- | --- |
| [All-board BOM summary](board_bom_summary.md) | POWER / MAIN / RF allocation and shared offboard purchases |
| [Flight computer BOM](flight_computer_bom.md) | Detailed component selection and dated purchasing observations |
| [Sensor BOM](sensor_bom.md) | Sensor choices, support parts and justifications |
| [Connections and pin map](flight_computer_connections.md) | Proposed wiring reference; reconcile dated designators with the actual schematic |
| [Mass, power and descent budget](mass_power_budget.md) | Model estimates, assumptions, uncertainty and physical checks still needed |
| [Temperature options](temperature_options.md) | Selected analogue probe and alternative circuits |
| [Probe characterisation](temperature_probe_characterisation.md) | Calculated/synthetic response and acquisition study; installed probe remains unqualified |

The [4 October hardware snapshots](../history/hardware/README.md) retain schematic completion, placement and package-review evidence from the earlier PCB design. Inspect current files in `../../pcb/` before using any archived coordinates or connectivity for manufacture.

Use the [design baseline](../mission/design_baseline.md) for the selected architecture, [serial protocol](../software/stm32_pi_link_protocol.md) for processor messages, and [2026–27 rules note](../regulations_2026-27_changes.md) for newer requirements context.

[All documentation](../README.md)
