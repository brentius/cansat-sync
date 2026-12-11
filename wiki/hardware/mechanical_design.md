# Mechanical design (preliminary, PDR)

Prepared 26 November 2026 for PDR section 4.1. This is a **preliminary, calculated layout**: nothing has been printed, assembled or weighed. Every number comes from `sim/mechanical/layout.py` (tests: `sim/mechanical/test_layout.py`; output: `sim/mechanical/results/2026-11-26-layout/layout.json`). Inputs are tagged *vendor* (listing/datasheet), *kicad* (read from the current board file), *design* (a choice made here) or *assumed* (an allowance to replace with a measurement).

Rules used: 2026-27 UK CanSat Guidelines, requirements 1-11 (`BOTS/PLANS/pdr_draft_2026-11-14/guidelines_drive_text.txt`, lines 149-180).

## 1. Architecture

A **tie-rod stack inside a thin PETG sleeve**.

- Four **M3 nylon tie rods** at (±23.5, ±12.5) mm clamp, bottom to top: the **bottom bulkhead** (window and camera bay posts), the **battery cradle**, the **RF board** edge and the **top bulkhead**. Nuts sit in pockets and counterbores so nothing stands proud of either end.
- The **battery cradle** is a box round the 2S pack. The camera hangs under its floor. MAIN (+y), Pi (−y) and POWER (−x) mount on its outer walls with nylon standoffs, so the IMU on MAIN and the camera share one rigid part (their alignment is calibrated once).
- The **sleeve** (OD 64.0 mm, 1.0 mm wall) closes the sides. It is not the main load path. It carries the temperature duct, four static-pressure vents and the switch slot.
- **Load path rule:** printed layers are weak in tension across layers. Bulkheads are printed flat, and every flight load reaches the rods or presses printed parts together. No printed layer is pulled apart, and no PCB carries a recovery load.

Plan positions (looking down, mm): battery centred (37.5 × 19.5); MAIN board 40 × 60 at y = 13.75-15.35 with parts outward; Pi at y = −14.25; POWER at x = −22.75 with parts outward; radio FPC on a 1 mm carrier at r = 28.5-29.7, centred on −y; temperature duct 8 mm wide at +y between r = 25.8 and the sleeve.

## 2. How the envelope is met (rules 1 and 2)

Height stack, bottom up:

| z (mm) | Item | Thickness | Basis |
|---|---|---:|---|
| 0.0-2.5 | Bottom bulkhead; 1.5 mm PC window in a counterbore, outer face recessed 1.0 mm | 2.5 | design |
| 2.5-3.0 | Air gap, window to lens | 0.5 | design |
| 3.0-33.0 | Optical stack: lens front to the back of the camera board | 30.0 | **assumed** (body listed 19.8 mm deep; lens 18 mm long; adapter depth unpublished) |
| 33.0-35.0 | Cradle floor | 2.0 | design (landing case, §4) |
| 35.0-103.8 | Battery 67.8 mm + 0.5 mm foam each end | 68.8 | vendor |
| 103.8-105.4 | RF board, all parts on top | 1.6 | design |
| 105.4-112.8 | GNSS patch | 7.4 | vendor |
| 112.8-113.4 | Top bulkhead skin over the patch | 0.6 | design |
| **Total** | | **113.4** | **1.6 mm under 115 mm** |

Diameter: 64.0 mm nominal, which leaves 1.0 mm radially for print tolerance and the gauge. Nothing stands proud of the sleeve. The switch actuator, duct and vents are all recessed. Both antennas are internal, so the external-antenna exemption is not used.

Plan-view clearances (all calculated):

| Check | Clearance (mm) |
|---|---:|
| MAIN part corner to sleeve | 2.8 |
| MAIN edge to rod boss | 1.0 |
| Pi part corner to sleeve | 6.7 |
| POWER part corner to sleeve | 2.2 |
| POWER edge to rod boss | 1.0 |
| Rod boss to sleeve | 1.9 |
| Duct wall to MAIN parts | 6.0 |
| Radio antenna carrier to Pi parts | 9.4 |
| Camera board corner to sleeve | 4.1 |
| Camera board edge to post | 2.0 |

The battery box corners and rod bosses are one printed part joined by a web.

**Biggest fit risk:** the 30 mm optical allocation has not been measured. If the measured stack is over 31.6 mm, the height fails. Fallbacks, in order:
1. A board-level IMX296 module with an M12 holder. This saves about 8 mm and, from the budget's figures, about 28 g. Check that it has a trigger input.
2. Mount the GNSS patch externally on the top face. Rule 1 allows external antennas up to 30 mm. This saves 7.4 mm of internal height.

## 3. Mass (rule 3)

| Printed PETG part | Calculated (g) |
|---|---:|
| Sleeve with duct walls | 30.2 |
| Bottom bulkhead + 4 posts | 8.7 |
| Battery cradle | 15.8 |
| Radio antenna carrier | 2.3 |
| Top bulkhead | 8.3 |
| **Printed total** | **65.3** (budget allocation 65.2) |

Other mechanical items:

| Item | Calculated (g) |
|---|---:|
| Nylon rods and nuts | 3.2 |
| Nylon board screws | 2.1 |
| PC window | 1.3 |
| Foam | 0.6 |
| Bridle loop | 0.4 |
| **Total** | **7.6** (allocation 9.9) |

The structure therefore matches the 11 October budget's allocation. The **335 g expected all-up mass (15 g margin) stands** as a calculation; this layout neither improves nor worsens it materially. Mass levers if weighing comes out high:

| Lever | Saving (g) |
|---|---:|
| Board-level camera | ~28 |
| Smaller cells | ~30 |
| 0.8 mm sleeve | ~6 |
| Wider lightening windows in the cradle | ~3 |

Ballast, if needed, is brass, screwed into the camera-bay side segments. It is non-magnetic, so it keeps the optional compass usable.

## 4. Loads (rules 9 and 11, plus landing)

Hand calculations. The design strength for flat-printed PETG is assumed to be 40 MPa; a wet nylon-66 M3 rod is assumed to break at 250 N.

| Case | Load | Member | Stress / SF |
|---|---:|---|---|
| Launch 20 g, whole can | 65.7 N | bottom rim bearing on the rocket floor | 0.03 MPa |
| Launch 20 g, battery | 19.6 N | 2.0 mm cradle floor, 20.5 mm fixed span | 1.3 MPa, SF 30 |
| Launch 20 g, camera hanging | 10.6 N | 4 × M2.5 nylon screws | SF > 60 |
| Rule 9: 50 N on one bridle point | 50 N | top-bulkhead bridge, 3.5 × 8 × 2 mm | 8.2 MPa, SF 4.9 |
| Rule 9: 50 N on two rods | 25 N each | M3 nylon rod | SF 10 |

**Landing sets the floor thickness, not the launch.** At 11 m/s the deceleration is a = v²/2s:

| Stopping distance | Deceleration | Battery load | Floor SF (2.0 mm) | Floor SF (1.5 mm) |
|---:|---:|---:|---:|---:|
| 50 mm (soft ground) | 123 g | 121 N | 4.8 | 2.7 |
| 25 mm (grass) | 247 g | 242 N | 2.4 | 1.4 |
| 10 mm (hard ground) | 617 g | 605 N | 1.0 | 0.5 |

The floor is therefore 2.0 mm, at a cost of 0.5 mm of height. A landing on hard ground can still break printed parts. The design aims for no part coming loose and for the logs surviving. The primary data are downlinked, the flash journal is on MAIN, and the window is a cheap spare.

Deployment-load analysis is not included. Rule 9 is met by test: 60 N for 30 s on the complete path.

## 5. Materials

| Part | Material | Why | Rejected |
|---|---|---|---|
| Sleeve, bulkheads, cradle, carriers | PETG, FDM | RF-transparent, needed for the internal LoRa FPC and GNSS patch. Tougher and less brittle than PLA in impact. Tg ≈ 80 °C against ≈ 60 °C for PLA (sun on the pad, Pi heat). Prints on ordinary printers. Inert. | Aluminium or carbon tube: blocks the antennas. PLA: brittle, softens. ABS/ASA: warps. SLS PA12: best, but outsourced, so kept as an upgrade |
| Tie rods, nuts, board screws | Nylon 66 | Non-metallic (antennas, optional compass). About 0.6 g per rod against about 5 g for stainless. SF 10 at rule-9 load | Stainless: mass, RF/magnetic |
| Camera window | Polycarbonate 1.5 mm | Impact toughness far above acrylic or glass. About 88-90 % visible transmission. Recessed and replaceable because it scratches | Glass: shatters. Acrylic: cracks on impact. Open hole: grass and dust on the lens |
| Pads | Closed-cell EVA/PE foam 0.5 mm | Preload and vibration isolation of the battery | |
| Vent filters | Open-cell PU foam | Shades the light-sensitive MS5611; damps gusts | |
| Bridle loop | 1.5 mm Dyneema (UHMWPE) | Very high strength for its mass, non-metallic, low stretch. Radiused holes against abrasion | Steel wire: mass, RF |
| Canopy and lines | Bright ripstop nylon, braided lines, ball-bearing swivel | Rule 8 colour; reusable; swivel limits line twist | |

Rule 4: all are inert polymers. The only hazardous item is the protected Li-ion pack, which needs its supplier safety data sheet.

## 6. Interfaces and access (rules 5-7)

- **Master switch (rule 7):** on POWER's outer face near the top. The actuator sits in a 7 mm slot open at the sleeve's top edge, so the sleeve slides on past it. The actuator stays inside the 64 mm OD.
- **Battery (rule 6):** remove the 4 top nuts, lift the top bulkhead with the bridle still attached, lift the RF board (it stays connected by its FFC and antenna cable), unplug the XT30 and lift the pack out. Target: 2 minutes or less, demonstrated in test. Charge spares outside the can under supervision; the pack's balancing arrangement is not established.
- **SD card:** the Pi is mounted with its CSI end down, so the SD slot faces up and is reachable once the top is off.
- **Temperature probe:** an 8 × 4 mm axial duct at +y, open at the bottom and top faces, so descent airflow passes through it. The tip sits at mid-span, shaded and away from the warm interior. Leads run straight to MAIN J3.
- **Pressure:** four 1.5 mm side vents at mid-height, with foam behind them. A side port reads close to static pressure in axial flow. Ram pressure at 11 m/s is about 74 Pa (≈ 6 m), so do not face a port into the flow. Measure the vent lag.
- **Design inputs to the electrical owners:**
  - RF board: 58 mm disc, four rod notches, a duct notch at +y, all parts on the top face and no taller than 5.5 mm, patch central.
  - POWER: 18 × 60 mm or less, parts 3 mm or less, outer face only.
  - MAIN: 4 × M2 holes on the 40 × 60 mm outline. These still need placing.
  - Camera: a shorter Zero CSI cable if one is available.

## 7. Open items before the CDR

1. Print a fit-test sleeve, bulkheads and cradle. Measure the optical stack and check the 113.4 mm height with the real camera and lens.
2. Weigh every part and update `mass_power_budget.md`.
3. Proof-load the bridle path at 60 N for 30 s. Run the 20 g retention screen and a drop test onto grass.
4. Measure radio match/range and GNSS fix with the sleeve on, and the probe response in the duct.
5. Draw the parts in CAD (`cad/` is empty). This layout is the dimensioned starting point.
