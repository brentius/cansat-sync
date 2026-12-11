# CanSat-to-ground packet TX/RX protocol

Prepared 18 November 2026. Protocol version 2 (`CS-AIR v2`), backward-compatible extension of the version-1 40-byte `0xC5` downlink packet in [`code/cansat/telemetry.py`](../../code/cansat/telemetry.py) and [`code/firmware/stm32/core/cs_telemetry.h`](../../code/firmware/stm32/core/cs_telemetry.h). Companion to the [design baseline](../mission/design_baseline.md), [connection guide](../hardware/flight_computer_connections.md) (section 8), [2026–27 rules comparison](../regulations_2026-27_changes.md) (Rule 14), [STM32-to-Pi serial link protocol](stm32_pi_link_protocol.md), [flight-software report](flight_software.md), [`code/cansat/lora.py`](../../code/cansat/lora.py), and [`code/cansat/downlink.py`](../../code/cansat/downlink.py).

**Implementation status.** The 40-byte `0xC5` `TELEM` downlink packet, LoRa airtime/duty-cycle calculator and 1 Hz scheduler are implemented and host/SITL-verified in Python and STM32 C firmware ([flight-software report](flight_software.md)). The `0x5C` `CMD` uplink packet, `0xC6` `REPLY` diagnostic packet, SX1262 post-TX receive window (`RADIO_RXEN` on `PD2`), Rule 14 two-phase retune handshake, and ground-bridge serial framing are **design specifications** not yet implemented in firmware or tested on hardware.

Every figure below is tagged: **[calc]** arithmetic shown here, **[sim]** measured in existing repository simulation, **[src]** from a named source, **[recalled]** from a named source not re-read in this session (verify before relying on it), **[assumed]** engineering choice pending bench or field verification.

<details>
<summary>Contents</summary>

- [1. What the radio link has to do](#1-what-the-radio-link-has-to-do)
- [2. Inspiration from Metronome v4.0](#2-inspiration-from-metronome-v40)
- [3. Physical layer and channel plan](#3-physical-layer-and-channel-plan)
- [4. FEC block alignment and duty-cycle budget [calc]](#4-fec-block-alignment-and-duty-cycle-budget-calc)
- [5. TDD superframe and listen-after-TX window](#5-tdd-superframe-and-listen-after-tx-window)
- [6. Over-the-air packet layouts](#6-over-the-air-packet-layouts)
- [7. Uplink command catalogue and flight-phase contract](#7-uplink-command-catalogue-and-flight-phase-contract)
- [8. Rule 14 two-phase frequency retune ("listen, then speak")](#8-rule-14-two-phase-frequency-retune-listen-then-speak)
- [9. Configuration and health digest (MISR-32 and ERRSUM)](#9-configuration-and-health-digest-misr-32-and-errsum)
- [10. Ground receiver to ground host protocol](#10-ground-receiver-to-ground-host-protocol)
- [11. What the STM32 and ground software must implement](#11-what-the-stm32-and-ground-software-must-implement)
- [12. First bench and field tests](#12-first-bench-and-field-tests)

</details>

## 1. What the radio link has to do

The top RF PCB carries an **Ebyte E22-900M22S** (Semtech SX1262 transceiver with internal PA/LNA and RF switch) wired to STM32F405 `SPI2` (`PB13` SCK, `PB14` MISO, `PB15` MOSI) with `RADIO_CS_N` (`PC6`), `RADIO_RESET_N` (`PC7`), `RADIO_BUSY` (`PC8`), `RADIO_DIO1` (`PC9`), `RADIO_TXEN` (`PC12`) and `RADIO_RXEN` (`PD2`) ([connection guide](../hardware/flight_computer_connections.md#8-top-06_radio-and-middle-09_log-shared-spi2-separate-chip-selects)). Both `TXEN` and `RXEN` are already wired to the MCU, though current firmware ([`code/firmware/stm32/drivers/drv_devices.c`](../../code/firmware/stm32/drivers/drv_devices.c)) only drives `TXEN` and leaves the transceiver in `STANDBY_RC` between 1 Hz downlink bursts.

Adding a bounded receive and reply path between the 1 Hz downlink bursts solves four operational requirements without compromising the primary 1 Hz mission:

| Direction | Packet | Size | Purpose |
|---|---|---:|---|
| CanSat → Ground | `TELEM` (`0xC5`) | 40 B | **Primary & secondary 1 Hz mission telemetry:** pressure, temperature, baro altitude, GNSS ENU, TRN position/ellipse/protection/landmarks, selected landing prediction and cell voltage ([`code/cansat/telemetry.py`](../../code/cansat/telemetry.py)) |
| Ground → CanSat | `CMD` (`0x5C`) | 12 B | **Uplink command & control:** Rule 14 launch-day frequency retuning, pre-launch readiness/digest query, pad pressure baseline & GNSS origin re-latch, camera pad-capture trigger control, Pi `PREPARE`/`SHUTDOWN`, and post-landing recovery beacon control |
| CanSat → Ground | `REPLY` (`0xC6`) | 19 B | **On-demand command acknowledgement & diagnostic readback:** command status, sticky error witness (`errsum`), challenge token proof, uplink RSSI/SNR, 16-bit subsystem health bitmap, 32-bit configuration digest (`misr32`), Pi UART stats and comparison predictor snapshots |

## 2. Inspiration from Metronome v4.0

Four architectural patterns from the **Metronome v4.0** protocol-emulator design are adapted directly into `CS-AIR v2`:

| Metronome v4.0 Concept | Mechanism in Metronome v4.0 | Adaptation in `CS-AIR v2` |
|---|---|---|
| **1. "One Score Serves Both Ends"** (unified exchange grammar + dual projection) | A single `.score` file specifies wire framing, turnaround delays, CRC and role projections (`cansat`, `ground`), with a Python reference codec as the definition of correctness. | One deterministic 1000 ms half-duplex TDD superframe (§5) anchored to the CanSat's 1 Hz `TELEM` `TxDone` event defines both the flight transceiver state machine and the ground bridge transmit scheduler. |
| **2. Core-Writable Config (`CW.AL/AH/D`) + Section 12.5/13.1 Contract & `CWOVR`** | Runtime configuration writes are checked against a strict state contract (a line may only be reconfigured while `RUN = ARM = 0`); contract violations are refused and rate overruns latch sticky `CWOVR` in `ERRSUM`. | Ground `CMD` packets mutate a bounded STM32 configuration bank under a **Flight-Phase Contract** (§7): radio retuning, baseline re-zeroing and Pi power commands are legal only when `state ∈ {PAD, LANDED}` and `epoch_target == board_epoch()`. Attempts during `ASCENT` or `DESCENT` fail closed (`STATUS_CONTRACT_VIOLATION`) and latch `ERR_CONTRACT` in `errsum`. Duty-limiter refusals latch `ERR_DUTY_OVR` (analogous to `CWOVR`). |
| **3. "Listen, Then Speak" + Held-Out Challenge Reply (`--reply 0x42`)** | Resident v4 firmware listens to an incoming burst, validates framing and CRC across candidate profiles, and only transmits ("speaks") when validation succeeds unambiguously, encoding a held-out challenge byte at the active settings. | **Rule 14 Two-Phase Transactional Retune (§8):** On `SET_RADIO_STAGE`, the CanSat moves to $f_{\text{new}}$ in **receive-only trial mode** ("listen first") for $5\text{ s}$. It only commits $f_{\text{new}}$ and transmits ("speaks") on $f_{\text{new}}$ after decoding a valid `CONFIRM_RADIO` on $f_{\text{new}}$ carrying a held-out `token`, replying with `token ^ 0xA5`. If unconfirmed within $5\text{ s}$, it automatically rolls back to $f_{\text{old}}$. |
| **4. Execution Digest (`MISR-32`) + Sticky Error Summary (`ERRSUM`)** | A 32-bit Galois LFSR (`poly = 0x04C11DB7`) folds pin and state outputs into `MISR`, paired with a 1-byte `ERRSUM` so one host read verifies the entire run. | Every `REPLY` packet carries a 1-byte sticky `errsum` and (on Page 0) a 32-bit Galois CRC-32 `misr32` over the active RF config, flight phase, pad pressure baseline, GNSS origin, trigger config and command sequence (§9). One pad `PING` verifies full pre-launch state alignment. |

## 3. Physical layer and channel plan

### 3.1 Baseline LoRa modulation
- **Sub-band:** Ofcom IR2030/1/19 (23 October 2026 edition [src]), `869.400–869.650 MHz`, airborne use permitted, $\le 500\text{ mW}$ ERP ($\le +27\text{ dBm}$ ERP), $\le 10\%$ duty cycle over any 1-hour ($3600\text{ s}$) observation window.
- **Modulation parameters:** `SF7`, `BW = 125 kHz` ($T_{\text{sym}} = 2^7 / 125\text{ kHz} = 1.024\text{ ms}$ [calc]), `CR = 4/5` (`coding_rate = 1`), `preamble = 8` symbols, explicit LoRa PHY header (`implicit_header = false`), hardware LoRa payload CRC enabled (`crc_on = true`), low-data-rate optimization off (`ldro = false`, since $T_{\text{sym}} = 1.024\text{ ms} < 16\text{ ms}$ [src: SX1262 datasheet]).
- **Application integrity:** Every packet carries an explicit trailing **CRC-16/CCITT-FALSE** (`poly = 0x1021`, `init = 0xFFFF`, no reflection, `xorout = 0x0000`, check `0x29B1` for `"123456789"`, stored little-endian) over all preceding packet bytes, guarding against residual LoRa PHY header corruption and UART bridge errors.
- **Sync word:** SX1262 private sync word `0x1424` (registers `0x0740..0x0741`, configured in stage 21 of [`code/firmware/stm32/drivers/drv_devices.c`](../../code/firmware/stm32/drivers/drv_devices.c)).

### 3.2 Rule 14 channel grid `[calc]`
The $250\text{ kHz}$ sub-band (`869.400–869.650 MHz`) with $125\text{ kHz}$ occupied bandwidth requires the carrier centre frequency $f_{\text{c}}$ to stay at least $62.5\text{ kHz}$ inside the band edges:
$$f_{\text{c}} \in [869.4625\text{ MHz},\ 869.5875\text{ MHz}]$$
We define **9 pre-validated channel indices (`ch = 0..8`)** stepped by $15.625\text{ kHz}$ (exact integer multiples of $2^{14}\text{PLL steps}$, since $f_{\text{XTAL}} = 32\text{ MHz}$ and $15625\text{ Hz} \times 2^{25} / 32\times 10^6 = 16384$ exact PLL counts in `drv_radio_pll()` [calc]):

| Channel `ch` | Centre Frequency (MHz) | Occupied $125\text{ kHz}$ Span (MHz) | SX1262 `rf_freq` (`drv_radio_pll`) | Role / Orthogonality |
|---:|---:|---|---:|---|
| `0` | `869.462500` | `869.400000 – 869.525000` | `0x36576666` | **Lower orthogonal channel** (zero overlap with `ch 8`) |
| `1` | `869.478125` | `869.415625 – 869.540625` | `0x3657A666` | Intermediate step $+15.625\text{ kHz}$ |
| `2` | `869.493750` | `869.431250 – 869.556250` | `0x3657E666` | Intermediate step $+31.250\text{ kHz}$ |
| `3` | `869.509375` | `869.446875 – 869.571875` | `0x36582666` | Intermediate step $+46.875\text{ kHz}$ |
| **`4`** | **`869.525000`** | **`869.462500 – 869.587500`** | **`0x36586666`** | **Default centre channel (`APP_RADIO_FREQUENCY_HZ`)** |
| `5` | `869.540625` | `869.478125 – 869.603125` | `0x3658A666` | Intermediate step $+78.125\text{ kHz}$ |
| `6` | `869.556250` | `869.493750 – 869.618750` | `0x3658E666` | Intermediate step $+93.750\text{ kHz}$ |
| `7` | `869.571875` | `869.509375 – 869.634375` | `0x36592666` | Intermediate step $+109.375\text{ kHz}$ |
| `8` | `869.587500` | `869.525000 – 869.650000` | `0x36596666` | **Upper orthogonal channel** (zero overlap with `ch 0`) |

Any command requesting a channel outside `ch ∈ 0..8` (or raw frequency outside `[869.4625, 869.5875] MHz` at $125\text{ kHz}$ BW) is rejected by the STM32 before touching the SX1262.

## 4. FEC block alignment and duty-cycle budget [calc]

From [`code/cansat/lora.py`](../../code/cansat/lora.py), the symbol count and time on air for a payload of $B$ bytes at `SF7`, `BW = 125 kHz`, `CR = 4/5` (`coding_rate = 1`), `preamble = 8`, `crc = True`, `implicit_header = False`, `ldro = False` are:
$$N_{\text{blocks}}(B) = \left\lceil \frac{8B - 4(7) + 28 + 16}{4(7)} \right\rceil = \left\lceil \frac{8B + 16}{28} \right\rceil, \qquad N_{\text{sym}}(B) = 20.25 + 5\,N_{\text{blocks}}(B), \qquad T_{\text{air}}(B) = 1.024\text{ ms}\times N_{\text{sym}}(B)$$
Because each 5-symbol FEC block at `SF7 CR 4/5` carries $28\text{ bits}$ ($3.5\text{ bytes}$) after the initial $12\text{-bit}$ header allowance, payload sizes satisfying $8B + 16 \equiv 0 \pmod{28}$, i.e. **$B \equiv 5 \pmod 7$** ($B \in \{5, 12, 19, 26, 33, 40, 47, \dots\}$), fill their final FEC block completely with **zero wasted padding bits**:

| Packet | Magic | Direction | Payload $B$ | $(8B+16)/28$ | Payload Symbols | Total Symbols | Airtime $T_{\text{air}}$ |
|---|---|---|---:|---:|---:|---:|---:|
| **`CMD`** | `0x5C` | Ground → CanSat | **12 B** | $112 / 28 = 4.00$ | $8 + 4\times 5 = 28$ | $40.25$ | **41.216 ms** |
| **`REPLY`** | `0xC6` | CanSat → Ground | **19 B** | $168 / 28 = 6.00$ | $8 + 6\times 5 = 38$ | $50.25$ | **51.456 ms** |
| **`TELEM`** | `0xC5` | CanSat → Ground | **40 B** | $336 / 28 = 12.00$ | $8 + 12\times 5 = 68$ | $80.25$ | **82.176 ms** |

### Hourly duty-cycle accounting (`DutyCycleLimiter` in [`code/cansat/lora.py`](../../code/cansat/lora.py)) `[calc]`

| Quantity | Value | Derivation |
|---|---:|---|
| Regulatory ceiling (10% of $3600\text{ s}$) | `360.000 s` | $0.10 \times 3600\text{ s}$ |
| Continuous 1 Hz `TELEM` (`40 B`) over $3600\text{ s}$ | `295.834 s` (`8.2176%`) | $3600 \times 0.082176\text{ s}$ |
| Total remaining CanSat TX budget at 1 Hz `TELEM` | `64.166 s` (`1.7824%`) | $360.000 - 295.834\text{ s}$ |
| Flight reserve held back on `PAD` ($240\text{ s}$ at 1 Hz, [`config.h`](../../code/firmware/stm32/app/config.h)) | `19.722 s` (`0.5478%`) | $240 \times 0.082176\text{ s}$ |
| Net `PAD` spare airtime available for `REPLY` (`19 B`) | `44.444 s` (`1.2346%`) | $64.166 - 19.722\text{ s}$ |
| Maximum dedicated `REPLY` (`19 B`, `51.456 ms`) frames per hour on `PAD` | **863 replies/h** | $\lfloor 44.4442 / 0.051456 \rfloor$ (~14.3 replies/min) |
| Ground station TX budget per `CMD` (`12 B`, `41.216 ms`) | `0.00114%` / cmd | Independent ground 10% limit allows **8,734 commands/h** |

**Priority rule:** Primary 1 Hz `TELEM` (`0xC5`) is always scheduled first. An on-demand `REPLY` (`0xC6`) requests `cs_duty_allowed(&downlink.limiter, now, 0.051456, reserve + 0.082176)`—holding back both the $240\text{ s}$ flight reserve and the *next* second's `TELEM` packet—so `REPLY` traffic can never starve or delay a `TELEM` packet.

## 5. TDD superframe and listen-after-TX window

### 5.1 Half-duplex timing anchored to `TELEM` `TxDone`
The E22-900M22S must never assert `TXEN` (`PC12`) and `RXEN` (`PD2`) simultaneously ([connection guide](../hardware/flight_computer_connections.md#8-top-06_radio-and-middle-09_log-shared-spi2-separate-chip-selects)). Furthermore, the CanSat and ground station have independent crystal oscillators before GNSS PPS lock. Therefore, the CanSat's 1 Hz `TELEM` transmission defines the time origin ($t = 0$) of each $1000\text{ ms}$ superframe:

```text
1000 ms TDD Superframe (anchored at CanSat TELEM SetTx start t = 0):
|<-- 82.2 ms -->|<2.8>|<--------- 150.0 ms --------->|<5.0>|<--- 51.5 ms --->|<---------- 708.5 ms ---------->|
+---------------+-----+------------------------------+-----+-----------------+--------------------------------+
| Slot T1       |Guard| Slot R1: CanSat RX Window    |Guard| Slot T2         | Radio STANDBY_RC               |
| CanSat TX     |TX->R| TXEN=0, RXEN=1               |R->TX| CanSat TX       | TXEN=0, RXEN=0                 |
| TELEM (40 B)  |     | Ground transmits CMD (12 B,  |     | REPLY (19 B,    | SPI2 uncontested for W25Q128   |
| 0xC5          |     | 41.2 ms) @ t = 95..136.2 ms  |     | 0xC6, optional) | NOR flash; low power           |
+---------------+-----+------------------------------+-----+-----------------+--------------------------------+
t = 0          82.2  85.0                           235.0 240.0             291.5                           1000.0 ms
```

| Phase | Window ($t$ from `TELEM` TX start) | Duration | CanSat Pins (`PC12`/`PD2`) | Action |
|---|---|---:|---|---|
| **Slot T1 (`TELEM` TX)** | `0.0 .. 82.2 ms` | `82.176 ms` [calc] | `TXEN=1, RXEN=0` | CanSat transmits 40-byte `0xC5` `TELEM`. Ground detects `RxDone` at $t \approx 82.2\text{ ms}$. |
| **Guard 1 (`TX → RX`)** | `82.2 .. 85.0 ms` | `2.8 ms` [assumed] | `TXEN=0, RXEN=0→1` | On `TxDone`, STM32 drops `TXEN`, clears SX1262 IRQs (`0x02`), sets `SetPacketParams(max_len=19)`, asserts `RXEN=1`, and issues `SetRx(150 ms)`. |
| **Slot R1 (CanSat RX)** | `85.0 .. 235.0 ms` | `150.0 ms` (`PAD`/`LANDED`), `80.0 ms` (`ASCENT`/`DESCENT`) | `TXEN=0, RXEN=1` | Ground bridge waits $12\text{ ms}$ after `TELEM` `RxDone` ($t \approx 94.2\text{ ms}$) and transmits queued 12-byte `0x5C` `CMD` ($41.216\text{ ms}$ airtime, finishing at $t \approx 135.4\text{ ms}$, with $>99\text{ ms}$ margin before window close). |
| **Guard 2 (`RX → TX/STBY`)** | `235.0 .. 240.0 ms` | `5.0 ms` [assumed] | `TXEN=0, RXEN=0` | On `RxDone` or `RxTimeout`, STM32 drops `RXEN=0`, reads RX buffer & RSSI/SNR if `RxDone`, validates `CMD`, and logs to NOR flash. |
| **Slot T2 (`REPLY` TX)** | `240.0 .. 291.5 ms` | `51.456 ms` [calc] | `TXEN=1, RXEN=0` (if replying) | If a valid `CMD` with `REQ_REPLY` was received and `DutyCycleLimiter` approves $51.456\text{ ms}$, CanSat transmits 19-byte `0xC6` `REPLY`. |
| **Idle (`STANDBY_RC`)** | `291.5 .. 1000.0 ms` | `708.5 ms` [calc] | `TXEN=0, RXEN=0` | Radio in `STANDBY_RC` ($<1\text{ mA}$). `SPI2` is completely free for W25Q128JV NOR page writes. |

### 5.2 Why a bounded 150 ms RX window instead of continuous RX
1. **`SPI2` flash isolation:** `E22-900M22S` and `W25Q128JV` share `SPI2` ([connection guide](../hardware/flight_computer_connections.md#8-top-06_radio-and-middle-09_log-shared-spi2-separate-chip-selects)). Keeping RX open for only $150\text{ ms}$ (and polling `RADIO_DIO1` on `PC9` via GPIO read before issuing SPI `GetIrqStatus`) leaves $>700\text{ ms/s}$ with zero radio SPI transactions.
2. **Power budget:** Continuous E22 RX draws $\approx 14\text{ mA}$ at $3.3\text{ V}$ ($46\text{ mW}$); a $150\text{ ms}$ window reduces average RX current by $85\%$ to $\approx 2.1\text{ mA}$ ($7\text{ mW}$, adding $<0.03\text{ Wh}$ over a 3-hour pad wait [calc]).

### 5.3 Formal Score specification (Metronome `SPEC_V2_SCORE` notation)
```text
protocol cansat_air version 2
roles    cansat, ground
clock    1 Hz
  cansat: generated
  ground: started by cansat.telem_done

crc ccitt16 width 16 poly 0x1021 init 0xFFFF xorout 0x0000

grammar
  superframe =
    cansat -> ground : TELEM(40) crc ccitt16
    turnaround 2800 us
    optional within 150 ms:
      ground -> cansat : CMD(12) crc ccitt16
      turnaround 5000 us
      when cmd.req_reply and cansat.duty_ok:
        cansat -> ground : REPLY(19) crc ccitt16
```

## 6. Over-the-air packet layouts

All multi-byte fields are **little-endian**. Every packet begins with a 1-byte `magic` that uniquely identifies both the packet type and its fixed length (`0xC5` = 40 B, `0x5C` = 12 B, `0xC6` = 19 B) and ends with a 2-byte `CRC-16/CCITT-FALSE`.

### 6.1 `0xC5` — `TELEM` (CanSat → Ground, 40 bytes, 82.176 ms)
Identical in layout, units and NA sentinels (`-32768` for `i16`, `255` for `u8`, `0xFFFF` for `u16`) to [`code/cansat/telemetry.py`](../../code/cansat/telemetry.py):

| Offset | Size | Field | Unit / Coding |
|---:|---:|---|---|
| 0 | 1 | `magic` | `0xC5` |
| 1 | 2 | `seq` | `u16`, downlink telemetry counter, wraps at 65536 |
| 3 | 4 | `t_ms` | `u32`, milliseconds since boot |
| 7 | 1 | `state\|flags` | Bits `1:0`: `state` (`0` PAD, `1` ASCENT, `2` DESCENT, `3` LANDED). Bit `2` (`0x04`): `cmd_ack_toggle` (toggles on each accepted `CMD`). Bit `3` (`0x08`): `errsum_nz` (`1` when sticky `errsum != 0`). Bits `7:4`: `0x10` GPS valid, `0x20` TRN valid, `0x40` prediction valid, `0x80` camera OK |
| 8 | 2 | `pressure` | `u16`, $\text{Pa} - 50000$, $1\text{ Pa}$ steps (`0xFFFF` NA) |
| 10 | 2 | `temperature` | `i16`, $0.01\ ^\circ\text{C}$ steps (`-32768` NA), external NTC air temperature |
| 12 | 2 | `altitude` | `i16`, $0.1\text{ m}$ above pad (`-32768` NA) |
| 14 | 6 | `gps e, n, u` | $3 \times \text{i16}$, $0.1\text{ m}$ from pad GNSS origin |
| 20 | 4 | `trn e, n` | $2 \times \text{i16}$, $0.1\text{ m}$ from pad origin |
| 24 | 3 | `trn ellipse` | `u8` major ($0.1\text{ m}$), `u8` minor ($0.1\text{ m}$), `u8` angle ($180/256^\circ$) |
| 27 | 1 | `protection` | `u8`, $0.5\text{ m}$ steps (`255` NA) |
| 28 | 1 | `landmarks` | `u8`, accepted landmarks in last fix |
| 29 | 4 | `predicted e, n` | $2 \times \text{i16}$, $0.1\text{ m}$ landing coordinates |
| 33 | 1 | `time to go` | `u8`, $0.2\text{ s}$ steps (`255` NA) |
| 34 | 3 | `pred. ellipse` | `u8` major ($0.5\text{ m}$), `u8` minor ($0.5\text{ m}$), `u8` angle ($180/256^\circ$) |
| 37 | 1 | `battery` | `u8`, $2.50\text{ V} + 0.01\text{ V}$ steps, mean cell voltage (2S pack / 2) |
| 38 | 2 | `crc` | `u16`, CRC-16/CCITT-FALSE over bytes `0..37` |

**Backward-compatibility note:** `state` values `0..3` occupy only bits `1:0` of byte 7. Bits `3:2` (`cmd_ack_toggle` and `errsum_nz`) are `0` until an uplink command is received or an error bit latches, so all existing `telemetry.py` and `cs_telemetry.c` test vectors pass unchanged. When decoding `CS-AIR v2` extensions, mask `state = byte7 & 0x03` and `link_bits = byte7 & 0x0C`.

### 6.2 `0x5C` — `CMD` (Ground → CanSat, 12 bytes, 41.216 ms)

| Offset | Size | Field | Type | Coding / Meaning |
|---:|---:|---|---|---|
| 0 | 1 | `magic` | `u8` | `0x5C` (bit-nibble transpose of `0xC5`) |
| 1 | 1 | `cmd_seq` | `u8` | Monotonic command sequence number (`1..255`, wraps to `1`). If `cmd_seq == last_cmd_seq`, the CanSat does not re-execute side effects and re-sends its cached `REPLY` |
| 2 | 1 | `epoch_target` | `u8` | Target STM32 boot counter (`board_epoch()`). Must match current epoch for all state-changing commands; `0x00` wildcard is accepted only for read-only `PING` (`0x01`) |
| 3 | 1 | `opcode` | `u8` | Operation code (§7) |
| 4 | 1 | `cmd_flags` | `u8` | Bit 0 (`0x01`): `REQ_REPLY` (transmit 19 B `0xC6` `REPLY` in Slot T2). Bit 1 (`0x02`): `CLEAR_ERRSUM` (clear sticky `errsum` bits after snapshotting them into `REPLY`). Bit 2 (`0x04`): `PERSIST` (save updated config into backup SRAM) |
| 5 | 1 | `token` | `u8` | Held-out challenge byte (Metronome v4.0 `--reply` pattern); CanSat replies with `token ^ 0xA5` in `REPLY.token_reply` |
| 6 | 4 | `arg` | `u32` / `[4]u8` | Opcode-specific argument payload (§7) |
| 10 | 2 | `crc` | `u16` | CRC-16/CCITT-FALSE over bytes `0..9` |

### 6.3 `0xC6` — `REPLY` (CanSat → Ground, 19 bytes, 51.456 ms)

| Offset | Size | Field | Type | Coding / Meaning |
|---:|---:|---|---|---|
| 0 | 1 | `magic` | `u8` | `0xC6` |
| 1 | 1 | `cmd_seq_echo` | `u8` | `cmd_seq` of the `CMD` answered (`0` for an autonomous retune-revert notice) |
| 2 | 1 | `epoch` | `u8` | Current STM32 RTC backup boot counter (`board_epoch()`) |
| 3 | 1 | `status` | `u8` | Result code: `1` `OK`, `2` `BAD_ARG`, `3` `EPOCH_MISMATCH`, `4` `CONTRACT_VIOLATION`, `5` `STAGE_ARMED`, `6` `RETUNE_REVERTED`, `7` `SUBSYSTEM_FAULT`, `8` `UNKNOWN_OPCODE` |
| 4 | 1 | `errsum` | `u8` | Sticky error witness bitmap at command execution (§9.1) |
| 5 | 1 | `token_reply` | `u8` | `cmd.token ^ 0xA5` (`0xA5` when `cmd_seq_echo == 0`) |
| 6 | 1 | `rx_rssi_dbm` | `i8` | Uplink packet RSSI measured at the CanSat in $\text{dBm}$ (clamped to `-127..0`, `-128` NA) |
| 7 | 1 | `rx_snr_q2` | `i8` | Uplink packet SNR measured at the CanSat in $0.25\text{ dB}$ steps (`-128` NA) |
| 8 | 1 | `page_id` | `u8` | Format selector for bytes `9..16`: `0` `SYS_HEALTH`, `1` `LINK_STATS`, `2` `RADIO_CFG`, `3` `NAV_COMPARISON` |
| 9 | 8 | `data` | `[8]u8` | 8-byte diagnostic page (§6.4) |
| 17 | 2 | `crc` | `u16` | CRC-16/CCITT-FALSE over bytes `0..16` |

### 6.4 Diagnostic pages in `REPLY.data` (bytes `9..16`)

| `page_id` | Name | Bytes `9..10` | Bytes `11..12` | Bytes `13..14` | Bytes `15..16` |
|---:|---|---|---|---|---|
| `0` | `SYS_HEALTH` | `u16 health` (full 16-bit `Status.health` bitmap from [serial protocol §5](stm32_pi_link_protocol.md#5-messages)) | `u16 battery_mv` (whole 2S pack mV) | `u32 misr32` (low 16 bits in `13..14`, high 16 bits in `15..16`; §9.2) | *(upper half of `misr32`)* |
| `1` | `LINK_STATS` | `u16 pi_rx_crc` (frames from Pi rejected by CRC) | `u16 pi_rx_lost` (frames from Pi missed by seq) | `u8 pi_age_ds` ($0.1\text{ s}$), `i8 mcu_temp_c` ($^\circ\text{C}$) | `u16 duty_rem_cs` (remaining hourly CanSat TX budget in $0.01\text{ s}$ steps) |
| `2` | `RADIO_CFG` | `u32 frequency_hz` (low 16 bits in `9..10`, high 16 bits in `11..12`) | *(upper half of `frequency_hz`)* | `u8 ch_idx` (`0..8`, `255` custom), `i8 power_dbm` (`-9..22`) | `u16 rx_cmd_count` (valid uplink `CMD` frames decoded since boot) |
| `3` | `NAV_COMPARISON` | `i16 gps_pred_e` ($0.1\text{ m}$, independent GNSS landing predictor East) | `i16 gps_pred_n` ($0.1\text{ m}$, GNSS landing predictor North) | `i16 imu_pred_e` ($0.1\text{ m}$, inertial-only landing predictor East) | `i16 imu_pred_n` ($0.1\text{ m}$, inertial-only landing predictor North) |

## 7. Uplink command catalogue and flight-phase contract

Following Metronome v4.0's configuration-write contract, the STM32 checks four preconditions in order before executing any decoded `0x5C` `CMD`:
1. **CRC & framing:** Length is 12 bytes, `magic == 0x5C`, and `CRC-16/CCITT-FALSE` matches. (Otherwise discard and set `ERR_RADIO_RX_CRC`).
2. **Duplicate sequence check:** If `cmd_seq == last_cmd_seq`, skip execution and re-queue the last `REPLY` if `REQ_REPLY` is set. If `cmd_seq != ((last_cmd_seq % 255) + 1)` and `last_cmd_seq != 0`, set `ERR_CMD_SEQ_GAP`.
3. **Epoch gate:** Unless `opcode == 0x01` (`PING`) and `epoch_target == 0x00`, require `epoch_target == board_epoch()`. On mismatch, refuse with `status = 3` (`EPOCH_MISMATCH`) and set `ERR_CONTRACT`.
4. **Flight-Phase Contract:** Require `(1u << fsm.state) & allowed_states_mask`. In particular, **no state-mutating command is permitted during `ASCENT` or `DESCENT`**. On violation, refuse with `status = 4` (`CONTRACT_VIOLATION`) and set `ERR_CONTRACT`.

| Opcode | Mnemonic | Allowed States | Epoch Gate | `arg` Layout (offsets `6..9` of `CMD`) | Effect & Returned `page_id` |
|---:|---|---|---|---:|---|
| `0x01` | `PING` | `PAD, ASCENT, DESCENT, LANDED` | `0x00` or exact | `arg[0] = page_id` (`0..3`), `arg[1..3] = 0` | Read-only health/digest poll. Returns `status = OK` with the requested `page_id`. |
| `0x10` | `SET_RADIO_STAGE` | `PAD, LANDED` | Exact | `arg[0] = ch_idx` (`0..8`), `arg[1] = sf` (`7`), `arg[2] = (i8)power_dbm` (`-9..14`), `arg[3] = trial_s` (`3..15`, default `5`) | **Stage 1 of Rule 14 Retune (§8):** Checks parameters, sends `REPLY` (`status = STAGE_ARMED`, `page_id = 2`) on $f_{\text{old}}$, then switches SX1262 to channel `ch_idx` in RX-only trial mode for `trial_s` seconds, latching `staged_token = cmd.token`. |
| `0x11` | `CONFIRM_RADIO` | `PAD, LANDED` | Exact | `u32 magic = 0x52464F4B` (`"RFOK"`) | **Stage 2 of Rule 14 Retune (§8):** Valid only while in trial mode on $f_{\text{new}}$ with `cmd.token == staged_token`. Commits $f_{\text{new}}$ and `power_dbm` to backup SRAM and NOR flash, exits trial mode, and transmits `REPLY` (`status = OK`, `page_id = 2`) on $f_{\text{new}}$. |
| `0x20` | `CAL_BARO_ORIGIN` | `PAD` | Exact | `arg[0] = flags` (`bit 0`: re-latch pressure baseline; `bit 1`: re-latch GNSS pad origin), `arg[1..3] = 0` | Re-zeros pad pressure baseline to the latest valid compensated MS5611 reading and/or refreshes the pad GNSS ENU origin from the latest 3D fix (`h_acc <= 5 m`). Returns `page_id = 0` with updated `misr32`. |
| `0x21` | `SET_TRIG_CFG` | `PAD, LANDED` | Exact | `u16 period_ms` (`50..10000`), `u16 pulse_us` (`100..20000`, nominal `486`) | Configures or stops (`period_ms = 0`) TIM3 camera trigger pulses for pad optical/focus rehearsal. Returns `page_id = 0`. |
| `0x30` | `SET_BEACON` | `PAD, LANDED` | Exact | `arg[0] = mode` (`0` auto, `1` force on, `2` mute), `u16 duration_s` (`arg[1..2]`), `arg[3] = 0` | Overrides recovery buzzer and status LED for `duration_s` seconds (e.g. silencing buzzer on the bench after recovery, or chirp-testing on the pad). Returns `page_id = 0`. |
| `0x31` | `PI_CONTROL` | `PAD, LANDED` | Exact | `arg[0] = action` (`1` send `PREPARE`, `2` request clean `SHUTDOWN`), `u16 timeout_s` (`arg[1..2]`), `arg[3] = 0` | Forwards `CS_CMD_PREPARE` or `CS_CMD_SHUTDOWN` to the Pi over USART1 ([serial protocol §8](stm32_pi_link_protocol.md#8-start-up-shutdown-and-faults)). Returns `page_id = 0`. |
| `0x32` | `RESET_FSM_PAD` | `LANDED` | Exact | `u32 unlock = 0x50414421` (`"PAD!"`) | Resets flight state machine from `LANDED` back to `PAD` after a bench test without cycling power, re-enabling pre-launch ring logging if flash is not launch-protected. Returns `page_id = 0`. |

## 8. Rule 14 two-phase frequency retune ("listen, then speak")

Rule 14 of the 2026–27 UK CanSat Guidelines ([season changes](../regulations_2026-27_changes.md#cansat-requirements)) requires changeable frequency to avoid launch-day cross-contamination when multiple CanSats transmit simultaneously. A naive "fire-and-forget" frequency-change command is hazardous: if the CanSat switches to $f_{\text{new}}$ while the ground station fails to hear the ACK (or if a bit error corrupts a poorly guarded command), the team loses contact with a sealed CanSat.

Borrowing Metronome v4.0's **"Listen, then speak"** and **held-out challenge byte** paradigm, retuning executes as a fail-safe two-phase transaction:

```mermaid
sequenceDiagram
    participant G as Ground Station
    participant C as CanSat (STM32 + E22)
    Note over G,C: Operating on f_old (e.g. ch 4 = 869.5250 MHz)
    C->>G: Slot T1: TELEM (0xC5, 40 B) on f_old
    G->>C: Slot R1: CMD (0x5C, opcode=SET_RADIO_STAGE, ch=8, token=0x42) on f_old
    C->>G: Slot T2: REPLY (0xC6, status=STAGE_ARMED, token_reply=0xE7) on f_old
    Note over C: Switch E22 PLL to f_new (ch 8 = 869.5875 MHz)<br/>Enter TRIAL_LISTEN (RX-only, silence 1 Hz TELEM, 5 s timer)
    Note over G: Switch Ground E22 PLL to f_new (ch 8)
    G->>C: CMD (0x5C, opcode=CONFIRM_RADIO, "RFOK", token=0x42) on f_new
    Note over C: Verify CRC-16, magic=="RFOK", token==0x42<br/>Commit f_new to Backup SRAM + NOR log
    C->>G: REPLY (0xC6, status=OK, page=RADIO_CFG, token_reply=0xE7) on f_new
    C->>G: Resume 1 Hz TELEM (0xC5, 40 B) on f_new
```

### Rollback guarantee
1. During `TRIAL_LISTEN` on $f_{\text{new}}$ (default $5\text{ s}$, bounded to $3..15\text{ s}$), the CanSat **does not transmit on $f_{\text{new}}$** ("listen before speaking"). It keeps `RXEN = 1` continuously on $f_{\text{new}}$ waiting for `CONFIRM_RADIO`.
2. If `CONFIRM_RADIO` with matching `epoch_target`, `"RFOK"` magic and `cmd.token == staged_token` is not received before `trial_deadline_us`, the CanSat restores `f_old` in the SX1262 PLL, exits trial mode, sets `status = RETUNE_REVERTED (6)`, and resumes 1 Hz `TELEM` on $f_{\text{old}}$.
3. Even if the ground station misses the initial `STAGE_ARMED` reply on $f_{\text{old}}$ and still switches to $f_{\text{new}}$ to send `CONFIRM_RADIO`, the transaction succeeds; conversely, if the ground station stays on $f_{\text{old}}$, the CanSat automatically returns to $f_{\text{old}}$ after $5\text{ s}$.

## 9. Configuration and health digest (MISR-32 and ERRSUM)

### 9.1 Sticky `errsum` register (1 byte)
Modeled on Metronome's `ERRSUM` (`SPEC_V2 §12.2 / §13.1`), `app.radio_errsum` is a sticky bitwise-OR summary of every radio, command, contract or subsystem anomaly since boot (or since the last `CMD` with `CLEAR_ERRSUM = 1`). Whenever `errsum != 0`, bit 3 (`0x08`) of `TELEM` byte 7 (`state|flags`) is set to `1`, alerting the ground operator in the standard 1 Hz stream:

| Bit | Mask | Name | Condition |
|---:|---:|---|---|
| 0 | `0x01` | `ERR_RADIO_RX_CRC` | SX1262 `CrcErr` IRQ or `CS-AIR` application CRC-16 mismatch in Slot R1 |
| 1 | `0x02` | `ERR_CMD_SEQ_GAP` | Uplink `cmd_seq` jumped by more than $+1$ |
| 2 | `0x04` | `ERR_CMD_BAD_ARG` | Unknown `opcode` or out-of-range parameter in `arg` |
| 3 | `0x08` | `ERR_CONTRACT` | Command rejected by Flight-Phase Contract or `epoch_target` mismatch |
| 4 | `0x10` | `ERR_DUTY_OVR` | `DutyCycleLimiter` refused a `REPLY` transmission (Metronome `CWOVR` analogue) |
| 5 | `0x20` | `ERR_PI_LINK` | Pi heartbeat lost (`!pi_alive`) or Pi UART `rx_crc` incremented |
| 6 | `0x40` | `ERR_SENSOR` | Any primary/navigation sensor unhealthy (`!IMU || !BARO || temp_disabled`) |
| 7 | `0x80` | `ERR_STORAGE` | NOR flash not ready/stopped, log queue drop, or invalid backup SRAM on warm reset |

### 9.2 Configuration and baseline digest `misr32` (4 bytes) `[calc]`
To let the ground station verify before launch that the sealed CanSat holds the exact expected frequency, power, pad pressure baseline, GNSS origin, trigger configuration and command state without reading back dozens of individual fields, the STM32 computes a 32-bit Galois signature (`poly = 0x04C11DB7`, initial `0xFFFFFFFF`, no reflection, matching Metronome's `MISR_POLY = 0x04C11DB7`) over a canonical 28-byte state tuple `S`:

| Offset in `S` | Size | Field | Source in `app_t` |
|---:|---:|---|---|
| 0 | 4 | `frequency_hz` | Active RF carrier frequency in Hz (`u32`) |
| 4 | 1 | `sf` | Active LoRa spreading factor (`u8`, nominal `7`) |
| 5 | 1 | `power_dbm` | Active SX1262 TX power (`i8`, nominal `14`) |
| 6 | 1 | `epoch` | STM32 boot counter (`board_epoch()`) |
| 7 | 1 | `last_cmd_seq` | Sequence number of last accepted `CMD` (`u8`) |
| 8 | 4 | `baseline_cpa` | Pad pressure baseline in $0.01\text{ Pa}$ (`u32`, `0xFFFFFFFF` if invalid) |
| 12 | 4 | `origin_lat` | Pad GNSS latitude in $10^{-7}\text{ deg}$ (`i32`, `INT32_MIN` if invalid) |
| 16 | 4 | `origin_lon` | Pad GNSS longitude in $10^{-7}\text{ deg}$ (`i32`, `INT32_MIN` if invalid) |
| 20 | 4 | `origin_h_mm` | Pad GNSS height MSL in $\text{mm}$ (`i32`, `INT32_MIN` if invalid) |
| 24 | 2 | `trig_period_ms` | Requested camera trigger period in $\text{ms}$ (`u16`) |
| 26 | 2 | `trig_pulse_us` | Requested camera trigger pulse in $\mu\text{s}$ (`u16`) |

```python
def misr32(state_bytes_28: bytes) -> int:
    m = 0xFFFFFFFF
    for b in state_bytes_28:
        m ^= (b << 24) & 0xFFFFFFFF
        for _ in range(8):
            m = (((m << 1) & 0xFFFFFFFF) ^ 0x04C11DB7) if (m & 0x80000000) else ((m << 1) & 0xFFFFFFFF)
    return m
```

## 10. Ground receiver to ground host protocol

The ground receiver is a second **Ebyte E22-900M22S** attached over SPI to a 3.3 V USB microcontroller (e.g. RP2040 Pico or STM32F4 board) connected to the ground station laptop. Because the SPI-only E22-900M22S cannot connect directly to a passive USB-UART cable, the ground microcontroller runs a thin **Ground Bridge** that handles real-time Slot R1 transmit timing ($t_{\text{RxDone}} + 12\text{ ms}$) and speaks to the laptop using the exact **COBS + CRC-16/CCITT-FALSE** framing already implemented in [`code/cansat/link.py`](../../code/cansat/link.py) ([serial protocol §4](stm32_pi_link_protocol.md#4-framing)):

```text
COBS( id | seq | payload | crc_lo | crc_hi )   0x00
```

| ID | Name | Direction | Payload Size | Payload Layout (little-endian) |
|---:|---|---|---:|---|
| `0x40` | `GndRx` | Bridge → Laptop | $11 + B$ (`51 B` for `TELEM`, `30 B` for `REPLY`) | `u32 rx_tick_us` (bridge capture of `DIO1` `RxDone`), `u32 freq_hz`, `i8 rssi_dbm`, `i8 snr_q2`, `u8 rx_flags` (`bit 0`: air CRC OK; `bit 1`: in trial scan), `u8 raw[B]` (exact 40 B `0xC5` or 19 B `0xC6` air packet) |
| `0x41` | `GndStatus` | Bridge → Laptop | `20 B` | `u32 tick_us`, `u32 freq_hz`, `u8 ch_idx`, `u8 sf`, `i8 power_dbm`, `u8 bridge_state` (`0` SCAN, `1` LOCKED, `2` TX_ARMED, `3` RETUNE_TRIAL), `u8 errsum`, `u16 rx_ok`, `u16 rx_crc_err`, `u16 tx_sent`, `u8 duty_rem_pct` |
| `0xC0` | `GndTxCmd` | Laptop → Bridge | `16 B` | `u8 tx_mode` (`0` wait for next `0xC5` Slot R1, `1` transmit immediately for `CONFIRM_RADIO`), `u8 delay_ms` (default `12`), `u8 max_retries` (`0..3`), `u8 target_ch` (`0..8`, `255` current), `u8 cmd_wire[12]` (complete 12-byte `0x5C` `CMD` packet) |
| `0xC1` | `GndCfg` | Laptop → Bridge | `8 B` | `u8 ch_idx` (`0..8`), `u8 sf` (`7`), `i8 power_dbm` (`-9..14`), `u8 scan_mode` (`0` fixed channel, `1` auto-discover across `ch 0..8`), `u32 reserved` |

### Ground auto-discovery ("play by ear" channel scan)
When `scan_mode = 1` (e.g. after a ground laptop reboot), the Ground Bridge steps through `ch = 4, 0, 8, 1, 2, 3, 5, 6, 7`, dwelling $1.15\text{ s}$ per channel until it receives a packet with `magic ∈ {0xC5, 0xC6}` and a valid `CRC-16/CCITT-FALSE`. It then transitions to `bridge_state = LOCKED (1)`, reports the discovered channel in `GndStatus`, and aligns its Slot R1 transmit trigger to $12\text{ ms}$ after each `0xC5` `RxDone`.

## 11. What the STM32 and ground software must implement

1. **SX1262 driver receive & `DIO1` support ([`code/firmware/stm32/drivers/drv_devices.h`](../../code/firmware/stm32/drivers/drv_devices.h), [`drv_devices.c`](../../code/firmware/stm32/drivers/drv_devices.c), [`board.h`](../../code/firmware/stm32/board/board.h), [`board/stm32/board.c`](../../code/firmware/stm32/board/stm32/board.c)):**
   - Add `void (*rxen)(void *, bool on)` and `bool (*dio1)(void *)` to `drv_radio_io_t`, wired to `PD2` (`RADIO_RXEN`) and `PC9` (`RADIO_DIO1`). Ensure `txen(true)` clears `PD2` first and `rxen(true)` clears `PC12` first.
   - Update stage 15 (`SetDioIrqParams 0x08`) to mask `TxDone | RxDone | CrcErr | Timeout` (`0x0243`) onto `DIO1`.
   - On `TxDone` of a `0xC5` `TELEM` packet, transition to `RX_WINDOW`: assert `RXEN = 1`, issue `SetRx (0x82)` with timeout ($150\text{ ms}$ on `PAD`/`LANDED`, $80\text{ ms}$ in flight), and poll `dio1()` before reading `GetIrqStatus (0x12)`. On `RxDone`, read `GetRxBufferStatus (0x13)`, `ReadBuffer (0x1E)` and `GetPacketStatus (0x14)`, deassert `RXEN = 0`, and queue the frame for `board_radio_recv()`.
2. **Core codec and golden vectors ([`code/cansat/telemetry.py`](../../code/cansat/telemetry.py), [`code/firmware/stm32/core/cs_telemetry.h`](../../code/firmware/stm32/core/cs_telemetry.h)):**
   - Keep `MAGIC = 0xC5` (`40 B`) `encode()` / `decode()` unchanged.
   - Add `CMD_MAGIC = 0x5C` (`12 B`, `encode_cmd` / `decode_cmd`), `REPLY_MAGIC = 0xC6` (`19 B`, `encode_reply` / `decode_reply`), and `misr32()`.
   - Add golden vectors for all 8 command opcodes, all 4 reply pages, contract rejections, and `misr32` to [`code/tests/test_telemetry.py`](../../code/tests/test_telemetry.py) and [`code/firmware/stm32/tests/test_core_a_vectors.c`](../../code/firmware/stm32/tests/test_core_a_vectors.c).
3. **Application command handler and retune state machine ([`code/firmware/stm32/app/app.c`](../../code/firmware/stm32/app/app.c), [`persist.c`](../../code/firmware/stm32/app/persist.c)):**
   - Process received `0x5C` packets in `app_poll()`, enforce the §7 Flight-Phase Contract, record every received `CMD` and outgoing `REPLY` in the NOR flash journal, and persist committed `ch_idx`/`power_dbm` in backup SRAM so warm resets retain the launch-day frequency.

## 12. First bench and field tests

1. **Codec & lockstep oracle check:** Run Python-to-C golden vector tests covering `0xC5` (`40 B`), `0x5C` (`12 B`), `0xC6` (`19 B`), `misr32`, single-bit corruption rejection, duplicate `cmd_seq` idempotence, and Flight-Phase Contract refusals in `ASCENT`/`DESCENT`.
2. **Turnaround & `SPI2` contention test on the board:** Scope `RADIO_TXEN` (`PC12`), `RADIO_RXEN` (`PD2`), `RADIO_DIO1` (`PC9`), `RADIO_CS_N` (`PC6`) and `FLASH_CS_N` (`PB12`) during 1 Hz `TELEM` + Slot R1 `CMD` + Slot T2 `REPLY` while the W25Q128JV NOR logger runs at full $8.3\text{ kB/s}$ rate. Confirm `TXEN` and `RXEN` never overlap, `SPI2` error count remains zero, and GNSS `C/N0` does not degrade.
3. **Rule 14 two-phase retune & rollback test:**
   - *Happy path:* Issue `SET_RADIO_STAGE(ch=8, token=0x42)` on `ch 4` (`869.5250 MHz`), verify `REPLY(STAGE_ARMED)`, send `CONFIRM_RADIO("RFOK", token=0x42)` on `ch 8` (`869.5875 MHz`), and confirm `REPLY(OK, token_reply=0xE7)` plus continuous 1 Hz `TELEM` on `ch 8` within $<2\text{ s}$.
   - *Rollback path:* Issue `SET_RADIO_STAGE(ch=0, token=0x99)` on `ch 8` and withhold `CONFIRM_RADIO`. Confirm the CanSat emits zero RF energy on `ch 0` during the $5\text{ s}$ trial window and automatically resumes 1 Hz `TELEM` on `ch 8` with `status = RETUNE_REVERTED` at $t = +5\text{ s}$.
4. **10-minute 600-packet primary + uplink stress test:** Over $600\text{ s}$ at $500\text{ m}$ clear line of sight, send one uplink `PING` every $15\text{ s}$ ($40$ commands). Pass criteria: $\ge 95\%$ of 1 Hz `TELEM` packets received, $100\%$ of accepted commands reflected in `cmd_ack_toggle` / `REPLY`, zero `TELEM` scheduling jitter $>5\text{ ms}$, and CanSat rolling duty cycle $\le 8.5\%$ (inside the $10\%$ IR2030 limit).
