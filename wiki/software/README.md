# Flight software and interfaces

| Read | Purpose |
| --- | --- |
| [Flight software report](flight_software.md) | STM32 firmware, Pi application, integrated host/cross-build evidence and hardware next steps |
| [STM32–Pi serial protocol](stm32_pi_link_protocol.md) | Framing, messages, shared timebase, camera timestamps and reference vectors |
| [CanSat–ground radio TX/RX protocol](cansat_ground_radio_protocol.md) | Bidirectional LoRa TDD superframe, 40 B/12 B/19 B packets, Rule 14 two-phase retune and ground bridge framing |
| [STM32 build and driver guide](../../code/firmware/stm32/README.md) | Firmware build and bring-up instructions |
| [Pi provisioning](../../code/deploy/pi/README.md) | Service installation and configuration |

Implementation is candidate software. Host tests and cross-builds are distinct from execution on the STM32/Pi and from physical flight qualification. The [local open-items review](../../BOTS/PLANS/2026-11-02-flight-software-open-items.md) records remaining issues; use the [report](flight_software.md) and `code/tools/verify_flight.py` from the repository root for verification guidance.

For navigation algorithms and their synthetic experiments, see [studies](../studies/README.md). For electrical pin assignments, see [hardware connections](../hardware/flight_computer_connections.md).

[All documentation](../README.md)
