---
name: flight-software-targets-the-real-stack
description: "On CANSAT, any flight software must be written for the actual STM32F405 + Pi Zero 2 W stack described in the wiki, and reported without blurring \"written for\" and \"run on\""
metadata:
  node_type: memory
  type: feedback
  originSessionId: 26e1494a-2936-469f-bcf7-57a2c1949606
  modified: 2026-10-10T12:49:28.486Z
---

On 2026-10-10, while I was adding a landing predictor under `code/cansat/`, the user wrote "the flight software itself - it needs to be written so it can run on the cansat's hardware stack (check the folder for exact technical details)", then clarified "(if you're working on flight software that is)". It is a condition on flight code, not a request to switch tasks.

**Why:** code in `code/cansat/` is meant to fly, and simulation-only code that ignores the real processors, links and rates is not useful to them.

**How to apply:** before writing or changing anything that would run on board, read `wiki/flight_computer_connections.md` and `wiki/flight_computer_bom.md` for the split of work: STM32F405RGT6 does timing, sensors (BMI088, MS5611, ADS1115), GNSS (MAX-M10S on USART3), the E22 radio and flash; the Pi Zero 2 W (512 MB, CSI camera) does vision and heavier estimation and talks to the STM32 over a buffered UART (USART1). Python/NumPy code can only live on the Pi. Say in the module where it runs, what it needs from the other processor, keep per-update cost bounded, never raise in the flight loop, and give a way to time it on the target (`code/tests/bench_onboard.py`). See [[kicad-tooling-on-this-machine]] for the board files.

The same day I summarised with "Nothing is run on the real Pi or STM32 ... there is no STM32 firmware" right after saying I was writing flight software, and the user read it as a contradiction. Keep three things separate when reporting: written for the target, executed on the target (not possible from this laptop), and which processor's software it is.
