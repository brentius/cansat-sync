# Ground support equipment: what to buy and why (PDR section 4.4)

Prepared 24 November 2026 for PDR section 4.4 "Ground Support Equipment" (2 marks, top band "required equipment identified and choices justified"). Draws on the [CS-AIR v2 radio protocol](../software/cansat_ground_radio_protocol.md), [design baseline](../mission/design_baseline.md), [flight computer BOM](flight_computer_bom.md), [PDR plan §4.4](../../BOTS/PLANS/PDR_2026-27_PLAN.md), the 2026–27 guidelines and PDR guidance text in [`pdr_draft_2026-11-14/`](../../BOTS/PLANS/pdr_draft_2026-11-14/), plus web research on 24 November.

Tags: **[calc]** arithmetic shown here; **[src]** named source; **[recalled]** from memory or a secondary source, verify before quoting; **[assumed]** engineering choice; **[est]** price estimate, not a quote. Nothing in this report has been bought, built or tested.

## 1. What the ground station must do

| Need | Source |
|---|---|
| Receive the 1 Hz 40-byte `0xC5` TELEM packet at 869.525 MHz, LoRa SF7 / BW125 / CR4/5, 8-symbol preamble, explicit header, CRC on, private sync word `0x12` (registers `0x1424`) | [protocol §3](../software/cansat_ground_radio_protocol.md#3-physical-layer-and-channel-plan), `code/firmware/stm32/app/config.h` |
| Log raw packets, decode, compute altitude, plot altitude–time and temperature–altitude | Guidelines primary mission |
| Survive missing or garbled packets without crashing | PDR guidance example test table |
| Follow a frequency change (Rule 14), on 9 channels from 869.4625 to 869.5875 MHz | Rule 14, [protocol §3.2, §8](../software/cansat_ground_radio_protocol.md#8-rule-14-two-phase-frequency-retune-listen-then-speak) |
| Send 12-byte `0x5C` CMD uplinks 12 ms after each TELEM (pad checks, retune, beacon) | [protocol §5, §7](../software/cansat_ground_radio_protocol.md#5-tdd-superframe-and-listen-after-tx-window) |
| Show secondary-mission data live (TRN fix, landing prediction) and guide recovery | [protocol §6.1](../software/cansat_ground_radio_protocol.md#61-0xc5--telem-cansat--ground-40-bytes-82176-ms) |
| Work all day with no mains power or internet | Launch-site conditions [assumed] |

Ground equipment does not count towards the £400 flight budget. The school pays for it (guidelines, cost section) [src].

## 2. The receiver: decision

### Do not use the kit radio or a "USB LoRa dongle"

- **Kit RFM96W (433 MHz, SX1276).** The guidance example uses it, but it is the wrong band for our 868 MHz E22, so it cannot hear the CanSat. Leave both kit radios unused, or use one for bench practice only.
- **Ebyte E22-900T22U USB dongle (~£8) [src].** It looks like an easy plug-in, but it runs Ebyte's own UART firmware. Its channels sit on a 1 MHz grid from 850.125 MHz (default 868.125), so it **cannot tune to 869.525 MHz** or to our 15.625 kHz Rule-14 grid. It also does not expose the sync word or raw SF/BW settings [src: listings; E22 user manual]. It is not compatible with a raw-SPI SX1262 transmitter.

### Recommended: Waveshare Pico-LoRa-SX1262-868M on the kit's ground Raspberry Pi Pico

| Why | Detail |
|---|---|
| Same transceiver chip | SX1262, the same as inside the E22-900M22S. With identical modem settings and sync word the two are compatible by construction. Board-level TCXO and RF-switch setup differ but are local to each board and do not change the air interface. |
| Uses supplied kit | The 2026–27 kit lists one Pico "for the ground station" [src: guidelines kit list]. The HAT plugs straight onto its headers, so no soldering of the SMD E22 is needed. |
| Raw SPI control | Supports exact frequency, sync word, the 12 ms CMD slot and the 9-channel scan the protocol needs. |
| Cheap and in stock in the UK | £14.40 inc. VAT at The Pi Hut. Includes a 2 dBi 868 MHz antenna and an IPEX-to-SMA pigtail [src]. |
| Software path | Arduino-Pico core + RadioLib `SX1262` class. Its default "private" sync word `0x12` already maps to `0x1424` [recalled: RadioLib]. A Pico C SDK port is the fallback. |

This replaces the "second E22-900M22S on a Pico" idea in [protocol §10](../software/cansat_ground_radio_protocol.md#10-ground-receiver-to-ground-host-protocol) and the PDR draft. It has the same chip and the same bridge protocol (`GndRx`, `GndStatus`, `GndTxCmd`, `GndCfg` over COBS + CRC-16, as modelled in `code/cansat/ground.py`), with no SMD soldering.

**Buy two sets** (two HATs and a second Pico). Unit A is the primary receiver and the only one that transmits commands. Unit B is a second receiver on the directional antenna, and also the spare (section 4).

**Backup option:** a Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262, USB-C, OLED, 863–870 MHz variant) [src]. Its built-in screen makes it a self-contained "is the CanSat alive?" display if the laptop fails. Same RadioLib settings.

## 3. Will it reach? Link budget [calc]

Inputs: flight TX +14 dBm (`APP_RADIO_POWER_DBM`) [src]. Flight antenna net −3 dBi (Taoglas FPC inside the can, orientation and body losses) [assumed]. Ground omni +2 dBi, cable and adapters −1 dB [assumed]. SX1262 sensitivity at SF7/BW125 about −124 dBm boosted gain, −121 dBm power-saving [src: module datasheet table; confirm in the Semtech datasheet]. Free-space path loss at 869.5 MHz = 20 log10(d m) + 31.2 dB.

| Case | Path loss | Received | Margin vs −121 dBm |
|---|---:|---:|---:|
| Descent, 0.5 km slant | 85.2 dB | −73 dBm | 48 dB |
| Descent, 1 km slant | 91.2 dB | −79 dBm | 42 dB |
| Descent, 2 km slant | 97.3 dB | −85 dBm | 36 dB |
| Landed, 0.5 km, can antenna 0.1 m high, ground antenna 2 m (plane-earth: 40 log d − 20 log(h_t·h_r)) | 121.9 dB | −110 dBm | 11 dB |
| Landed, 1 km, same heights | 134.0 dB | −122 dBm | about −1 dB |
| Landed, 1 km, with a ~9 dBi Yagi instead of the omni | 134.0 dB | −115 dBm | about 6 dB |

ERP check: 14 dBm conducted + about 0 dBd antenna ≈ 25 mW ERP, far below the 500 mW IR2030/1/19 limit [calc].

What this means:

1. **During descent the link has 35–50 dB of margin.** Apogee is 300–400 m and drift is a few hundred metres, so slant range stays under about 1.5 km [assumed]. An omni antenna is enough to meet the primary mission. The margin's job is to absorb antenna-pattern nulls and fading.
2. **The real weakness is the overhead null.** Both a vertical FPC in the can and a vertical whip on the ground have a null along their axis. If the ground station is near the pad, the CanSat sits at a steep elevation at apogee, which is exactly where both nulls line up. Mitigation: the second receiver (B) uses a different, tilted antenna and polarisation, and the ground software merges both by `seq`.
3. **After landing, range collapses.** With the can on the grass, the recovery beacon is marginal beyond about 1 km with an omni. Two things justify buying the Yagi and a mast: **raising the ground antenna** (each doubling of height gains 6 dB) and **directional gain** for the recovery search.

## 4. Equipment list

Prices: [src] for retailer listings found on 24 November, otherwise [est].

| # | Item | Qty | Purpose and justification | Approx. cost |
|---|---|---:|---|---:|
| 1 | Waveshare Pico-LoRa-SX1262-868M | 2 | Receivers A (primary, TX enabled) and B (diversity and spare). See section 2. | £28.80 [src] |
| 2 | Raspberry Pi Pico (H) | 1 + kit | The kit supplies the first. Buy one for unit B. | £5 [est] |
| 3 | 868 MHz omni, SMA, 3 dBi (e.g. RF Solutions ANT-8WHIP3H-SMA) | 2 | Unit A on the mast. A spare doubles as unit B's antenna if the Yagi breaks. | £10–15 each [est] |
| 4 | 868 MHz Yagi, SMA, 5-element plastic boom (~10 dBi, ~105 g) or LPRS 868 Yagi (9 dBi, SMA) | 1 | Unit B: hand-pointed or on a tripod during descent, then used for direction finding during recovery (section 3, landed cases). | £30–70 [est] |
| 5 | Low-loss coax, 1–2 m, SMA-M to SMA-F (LMR-200/240 class), plus SMA adapters | 2 | Lets the radio sit at the laptop while the antenna goes up the mast. Keep runs short, since RG-174 loses about 1 dB/m at 868 MHz [recalled]. | £15 [est] |
| 6 | Telescopic mast or painter's pole + tripod, 2–3 m | 1 | Lifts antenna A above people and vehicles. Worth +6 to +12 dB on the landed link [calc]. | £20–30 [est] |
| 7 | Laptop running Python 3 + the project `code/cansat` package | 1 (+1 spare) | Runs the ground program, logging and live plots. Battery should last 3 h+. Everything installed and tested **offline**. | School |
| 8 | 20,000 mAh USB-C PD power bank, plus USB-A to micro-USB data cables (2 + spares) | 1 | Powers the laptop or Picos away from mains. Without it, the 3-hour pad wait plus flight is a laptop-battery risk. | £25 [est] |
| 9 | USB memory stick | 1 | Second copy of raw logs after landing. | £5 [est] |
| 10 | RTL-SDR Blog V4 + included dipole (optional but recommended) | 1 | Independent spectrum view at the launch site: checks our channel is clear before declaring a frequency, confirms the can is actually transmitting, and records raw IQ as a last-resort backup. See section 5 for the Meshtastic issue. | £40–80 [src: Pi Hut £81.60 kit] |
| 11 | ST-LINK V3MINIE (or V2) + SWD lead | 1 | Rule 14 fallback (rebuild and reflash the frequency) and field recovery of flight firmware. | £12 [est] |
| 12 | 2S Li-ion charger (SkyRC B6neo per [BOM](flight_computer_bom.md)) + spare charged flight pack | 1 | Recharge or swap after pad delays. Needs a balance lead. | already listed |
| 13 | Handheld anemometer (e.g. Benetech GM816 class) | 1 | Surface wind at launch time anchors the bottom of the wind-profile science, since "roughness inference needs near-surface support" ([PDR checklist](../../BOTS/PLANS/PDR_FULL_MARKS_CHECKLIST.md)). Include only because the secondary mission relies on it. | £15–25 [est] |
| 14 | Ground reference barometer: kit BMP280 on unit A's Pico I²C | 1 | Logs pad pressure during the flight, so altitude can be corrected for weather drift over the 3-hour wait. Free, from the kit. | £0 (kit) |
| 15 | Phone or handheld GPS with offline map of the site | 1 | Navigates to the last downlinked GNSS/TRN landing position. | Team |
| 16 | Field box: kitchen scale (300–350 g check), 66 × 115 mm go/no-go tube, multimeter, small tools, tape, cable ties, spare SMA/U.FL pigtails | 1 | Pre-flight checks and quick repairs. | £20 [est] |

**Estimated new spend: about £180–300** (excluding the laptop and items already in the BOM). This is outside the £400 flight budget.

## 5. Frequency and regulatory points to settle

- **Band:** Ofcom IR2030/1/19, 869.40–869.65 MHz, airborne use permitted, ≤500 mW ERP, ≤10% duty cycle [src: as recorded in the [design baseline](../mission/design_baseline.md), checked 13 October and 23 October]. The ground station's own CMD transmissions are tiny (41 ms each, under 0.002% per command, [protocol §4](../software/cansat_ground_radio_protocol.md#4-fec-block-alignment-and-duty-cycle-budget-calc)). Before the CDR, re-read the current IR2030 PDF and quote the clause.
- **869.525 MHz is a crowded frequency.** It is the default EU_868 Meshtastic channel [recalled: verify on meshtastic.org]. Hobby mesh nodes near a launch site may transmit on it. Their different sync word stops false decodes but not collisions. Take the SDR and look before launch, and be ready to move to `ch 0` (869.4625) or `ch 8` (869.5875).
- **Ask the organisers now.** Most teams will be on the kit's 433 MHz. Confirm that 869 MHz is acceptable at the regional launch and how frequencies are allocated. This is already an open item in the [rules comparison](../regulations_2026-27_changes.md).
- **Rule 14:** the ground side supports retune through `GndCfg` and the 9-channel auto-scan ([protocol §10](../software/cansat_ground_radio_protocol.md#ground-auto-discovery-play-by-ear-channel-scan)). Until the flight firmware implements the uplink, the fallback is to reflash with item 11 and retune the ground units by `GndCfg`.

## 6. Ground software: what exists and what is missing

| Piece | Status |
|---|---|
| 40-byte packet decoder, CRC check | Exists and host-tested (`code/cansat/telemetry.py`) |
| Ground station and bridge protocol model (seq-gap counting, Slot R1 timing, retune, channel scan) | Exists as a host model (`code/cansat/ground.py`, `code/tests/test_ground.py`). Touches no hardware. |
| Pico bridge firmware (RadioLib SX1262 → COBS frames over USB serial) | **Missing.** Needed by the 18 Dec "telemetry to ground" milestone. |
| Laptop app: serial reader, raw `.bin` + CSV log with arrival time and RSSI/SNR, two-receiver merge by `seq`, live matplotlib plots (altitude–time, temperature–altitude, ground track), packet-loss counter | **Missing.** Build it on `ground.py`. It must keep going through bad packets (guidance test). |
| Post-flight analysis notebook (graphs, ground-pressure drift correction, GNSS vs TRN comparison) | Missing. Can wait until after the CDR. |

## 7. Suggested PDR text (about 170 words, edit as the team decides)

> **4.4 Ground Support Equipment.** Our ground receiver is a Waveshare SX1262 868 MHz LoRa board on the kit's ground Raspberry Pi Pico. It uses the same SX1262 chip as the CanSat's E22-900M22S, so it can be set to identical modem settings (869.525 MHz, SF7, 125 kHz, CR 4/5, same sync word). The kit's 433 MHz RFM96 cannot be used, and off-the-shelf USB LoRa dongles cannot tune to our frequency. The Pico forwards each packet over USB to a laptop running our Python ground program. The program logs raw packets with arrival time and signal strength, skips corrupt packets, and plots altitude against time and temperature against altitude live, all offline. A 3 dBi omni antenna on a 2–3 m mast gives an estimated 35–50 dB descent-link margin (calculated). A second receiver on a hand-pointed Yagi covers antenna nulls overhead and helps us find the landed CanSat. A power bank, a spare receiver, an ST-Link (Rule 14 frequency fallback), an SDR spectrum check and a handheld anemometer for surface wind complete the kit. We will confirm range in a 500 m test before CDR.

## 8. Next actions

1. Order two Waveshare HATs, one Pico, an omni, a Yagi and coax now. Lead times matter for the 18 Dec milestone.
2. Write the Pico bridge firmware. First test: receive SITL-generated 40-byte packets from a second HAT acting as the transmitter, then from the real flight board.
3. Ask the organisers about 869 MHz acceptance and frequency allocation.
4. Range test (PDR test table): ≥95% of 600 packets at 500 m line of sight in flight configuration, plus a landed-can test at 0.5 and 1 km with omni vs Yagi.

## Sources

- [Ebyte E22-900T22U listing (Ebyte store)](https://ebyteiot.com/products/ebyte-e22-900t22u-sx1262-long-distance-230-400-900mhz-usb-module-22dbm-wireless-lora-spread-spectrum-module), [RobotShop listing](https://www.robotshop.com/products/ebyte-e22-900t22u-ebyte-lora-solution-long-distance-900mhz-usb-module-22dbm-wireless-lora-spread-spectrum-module), [E22 user manual](https://cdn.hackaday.io/files/1614916909230944/E22_Usermanual_EN_v1.10.pdf)
- [Waveshare Pico-LoRa-SX1262-868M wiki](https://www.waveshare.com/wiki/Pico-LoRa-SX1262-868M), [The Pi Hut listing](https://thepihut.com/collections/waveshare/products/sx1262-868mhz-lora-node-module-for-raspberry-pi-pico), [Raspberry Pi magazine review](https://magazine.raspberrypi.com/articles/waveshare-sx1262-lora-review)
- [Heltec WiFi LoRa 32 V3](https://heltec.org/project/wifi-lora-32-v3/), [Meshtastic Heltec page](https://meshtastic.org/docs/hardware/devices/heltec-automation/lora32/)
- [SX1262 sensitivity table (module datasheet, Farnell)](https://www.farnell.com/datasheets/2801230.pdf), [Semtech SX1262 product page](https://www.semtech.com/products/wireless-rf/lora-connect/sx1262)
- 868 MHz antennas: [RF Solutions ANT-8WHIP3H-SMA](https://uk.rs-online.com/web/p/telemetry-antennas/7934363), [7 dBi Yagi](https://pileupdx.com/product/outdoor-yagi-antenna-868-mhz-7-dbi/), [plastic-boom 868/915 Yagi](https://flasharmy.com.ua/en/antena-yagi-868-915-mhz-plastik-10dbi)
- [RTL-SDR Blog V4 (The Pi Hut)](https://thepihut.com/products/rtl-sdr-blog-v4-usb-dongle-with-dipole-antenna-kit)
- [Ofcom IR2030](https://www.ofcom.org.uk/siteassets/resources/documents/spectrum/interface-requirements/ir-2030.pdf) (as cited in project records)
