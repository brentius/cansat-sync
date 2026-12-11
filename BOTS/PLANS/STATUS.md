# CANSAT status

## Repo packaged for a move to a new machine - 11 December 2026

**Objective.** Make a plain `git clone` ready to work on a new development machine.

**Verified delta.** Commit `bbbaeb0`, pushed to `origin/main` on the public `brentius/cansat-sync` repo:
- Restored the deleted `.gitignore` and stopped ignoring `BOTS/`. The user chose to make the plans public.
- Added `requirements.txt`, which pins ziglang 0.16.0, plus `setup.ps1`, `setup.sh` and `SETUP.md`.
- Bundled the sol-loop and full-stop skills and the Claude memory seeds under `BOTS/AGENTS/`.
- Committed the pending working tree: the wiki reorganisation, CS-AIR v2, the mechanical layout, the PDR sources and the KiCad restart.

**Evidence.** A fresh clone from GitHub ran `setup.ps1` successfully. On that clone, `verify_flight.py` (run `20261211T220736Z-fc86903e`) passed every gate except python-flight-and-bridge: 369 passed, 5 failed. The 5 failures were Pi-writer and shell timing tests. Rerun alone, the 24 tests in that set passed, so the failures were load and timing flakes.

**Next action.** On the new machine: clone, run setup, and install Tectonic. Check the old-laptop memories in `BOTS/AGENTS/claude-memory/` (KiCad path, shell quirks) and edit them to match the new machine.

## PDR section 4.1 Mechanical Design - 26 November 2026

**Objective.** Write PDR 4.1 against the guidance ("structure, materials and how the can volume/mass constraints will be met. Include a sketch") and the reference rubric's top bands (mechanical description/sketch, 1 mark; materials identified and justified, 2 marks).

**Verified delta.**
- New preliminary layout: four M3 nylon tie rods clamp the bottom bulkhead and window, the camera bay, a box-section battery cradle, the RF board and the top bulkhead. The cradle's outer walls carry MAIN, the Pi and POWER. A 1.0 mm PETG sleeve has an axial NTC duct and side static vents.
- `sim/mechanical/layout.py` calculates:
  - a height stack of 113.4 mm against the 115 mm limit;
  - OD 64.0 mm;
  - plan clearances of 1.0 mm or more;
  - printed mass of 65.3 g against the 65.2 g budget allocation;
  - load cases: 20 g, rule-9 50 N, and landing at 11 m/s.
- `test_layout.py`: 6 tests pass (KiCad Python).
- New record: `wiki/hardware/mechanical_design.md`.
- PDR tex: main 4.1 rewritten with to-scale two-view TikZ, a materials table and constraint bullets. New Appendix E holds the mechanical detail; references moved to Appendix F, with L11 and an AI-register row added. Appendix A rows 1, 2, 6, 7, 9 and 11 updated.
- Pre-edit tex copy: session scratchpad only.

**Limits.**
- Nothing printed, weighed or modelled in CAD.
- The 30 mm optical stack (camera + adapter + M12 lens) is an assumption. Above 31.6 mm, the height fails; fallbacks are a board-level camera or an external patch.
- RF and POWER outlines are allocations, issued as design inputs: RF a 58 mm disc with all parts on top; POWER 18 x 60 mm or less.
- MAIN mounting holes lie off the board in KiCad.
- The PDF was **not rebuilt**: Tectonic was not found on PATH, and the user asked for plaintext instead. The tex is spliced but has never been compiled.

**Next action.** Compile the tex when Tectonic is available and check that it is still 8 main pages with no overfull boxes. Then print a fit article, measure the optical stack, and model the parts in `cad/`.

## PDR section 4.4 Ground Support Equipment - 25 November 2026

**Objective.** Write PDR 4.4 to the guidance ("laptop, antenna and any other ground equipment required") and the top band of the mark scheme ("required equipment identified and choices justified", 2 marks).

**Verified delta.** Main 4.4 in `output/pdf/pdr/cansat_pdr_preliminary.tex` now has a five-row equipment and justification table plus ERP, duty-cycle and range-test lines. New Appendix D gives requirements, a costed item list with rejected alternatives, and a calculated link budget. References are now Appendix E, with L10 (`wiki/hardware/ground_support_equipment.md`) and W1 added, plus an AI-register row. The rebuilt PDF (Tectonic) is cover + 8 main + 5 appendix pages, with 0 overfull boxes, checked with pdftotext.

**Limits.** Equipment is selected, not bought or tested. The link budget is calculated with assumed antenna and loss values. SX1262 sensitivity, Ofcom wording and the 869.525 MHz Meshtastic overlap still need primary-source confirmation. `BOTS/PLANS/pdr_draft_2026-11-14/verify.py` still expects the 14 Nov 13-page layout and was not rerun. The previous PDF is not retained in the repo.

**Next action.** The team reviews the wording, orders receivers and antennas, writes the Pico bridge firmware, and asks the organisers about the 869 MHz allocation.

## CanSat-to-ground packet TX/RX protocol (`CS-AIR v2`) — 18 November 2026

**Objective:** design and implement a bidirectional CanSat-to-ground packet TX/RX protocol (`CS-AIR v2`) drawing on Metronome v4.0 ("one score serves both ends" TDD projection, core-writable configuration contract with sticky `errsum`, "listen, then speak" two-phase Rule 14 frequency retuning with a held-out challenge token, and 32-bit Galois `misr32` configuration digest). Document the specification in [wiki/software/cansat_ground_radio_protocol.md](../../wiki/software/cansat_ground_radio_protocol.md) and implement it across the Python codec, ground station package and STM32F405 firmware using parallel `opencode-go/deepseek-v4.1-flash#high` subagents. Baseline is `702439e456775dc6e8673f02be7a0e1375dcf61a` plus the existing working tree.

**Verified delta:**
- **Specification ([wiki/software/cansat_ground_radio_protocol.md](../../wiki/software/cansat_ground_radio_protocol.md), [wiki/software/README.md](../../wiki/software/README.md)):** preserves the 40-byte `0xC5` `TELEM` packet (`82.176 ms`) and adds two zero-padding LoRa `SF7 CR 4/5` FEC-aligned packets ($B \equiv 5 \pmod 7$): 12-byte `0x5C` `CMD` (`41.216 ms`, Ground → CanSat) and 19-byte `0xC6` `REPLY` (`51.456 ms`, CanSat → Ground). Defines 9 IR2030 channels (`869.4625–869.5875 MHz` in exact $15.625\text{ kHz}$ PLL steps), a 150 ms post-TX Slot R1 receive window (`80 ms` in flight), an 8-opcode Flight-Phase Contract, a fail-safe two-phase Rule 14 retune with 5 s automatic rollback, `misr32`/`errsum`, and COBS Ground Bridge framing (`0x40 GndRx`, `0x41 GndStatus`, `0xC0 GndTxCmd`, `0xC1 GndCfg`).
- **Python codec & ground station ([code/cansat/telemetry.py](../../code/cansat/telemetry.py), [code/cansat/ground.py](../../code/cansat/ground.py), [code/tests/test_telemetry.py](../../code/tests/test_telemetry.py), [code/tests/test_ground.py](../../code/tests/test_ground.py)):** append-only `CS-AIR v2` codecs, diagnostic page helpers, `misr32`/`config_misr32`, Ground Bridge COBS codec/streaming decoder, `CanSatAirEndpoint` reference responder, and `GroundStation` controller with Slot R1 scheduling, two-phase retune orchestration and 9-channel auto-discovery scan.
- **STM32 C core, SX1262 RX driver & application ([cs_telemetry.h](../../code/firmware/stm32/core/cs_telemetry.h), [cs_telemetry.c](../../code/firmware/stm32/core/cs_telemetry.c), [drv_devices.h](../../code/firmware/stm32/drivers/drv_devices.h), [drv_devices.c](../../code/firmware/stm32/drivers/drv_devices.c), [board.h](../../code/firmware/stm32/board/board.h), [board/stm32/board.c](../../code/firmware/stm32/board/stm32/board.c), [board/sitl/board.c](../../code/firmware/stm32/board/sitl/board.c), [app/config.h](../../code/firmware/stm32/app/config.h), [app/app.h](../../code/firmware/stm32/app/app.h), [app/app.c](../../code/firmware/stm32/app/app.c), [app/persist.c](../../code/firmware/stm32/app/persist.c)):** C99 freestanding `CMD`/`REPLY`/`misr32` twin and Python-generated golden vectors ([generate_core_a.py](../../code/firmware/stm32/tools/generate_core_a.py)); staged SX1262 RX state machine driving `RADIO_RXEN` (`PD2`) with mutual exclusion against `RADIO_TXEN` (`PC12`), `RADIO_DIO1` (`PC9`) GPIO gating, and $\le 18\text{-byte}$ chunked SPI2 transfers; application command execution, Flight-Phase Contract, two-phase Rule 14 retune with automatic rollback, NOR journal records (`0x34`, `0x35`), and backup-SRAM channel/power persistence (`bytes 144..147`).

**Evidence and checks:** C host and target-object suite (`code/firmware/stm32/tools/host_test.py --cflags="-O2 -g0" --target-check`) passed all **16 test programs (211 tests, 7,433,604 checks, 0 failures)** and Cortex-M4F freestanding compilation of all core, driver, board and application modules. The full Python flight, ground, Pi service, C-bridge, NOR dump, SITL and rendered replay suite (`pytest code/tests code/piapp/tests code/firmware/stm32/tests/test_flashlog_dump.py code/firmware/stm32/sitl/test_sitl.py sim/nav/test_flight_replay.py -q`) passed **373 tests and 14 subtests (0 failures)** in 302.76 s, including **78/78** in `test_telemetry.py` and `test_ground.py`. All verification is host, cross-compile and SITL evidence; no physical STM32, E22-900M22S or RF measurement was performed.

**Unresolved and next action:** full target ELF linking in `code/firmware/stm32/build.py` checks for exact `ziglang 0.16.0` whereas the local Python 3.12 installation provides `ziglang 0.17.1`. Hardware bring-up must verify `RADIO_TXEN`/`RADIO_RXEN` turnaround on a scope, `SPI2` coexistence with W25Q128JV NOR writes, GNSS `C/N0` during Slot T2 replies, and physical Rule 14 retuning range with a second E22-900M22S ground bridge.

## Secondary-mission novelty review - 18 November 2026

**Objective.** Assess whether the proposed camera-based terrain-relative navigation (TRN) and wind profiling have enough originality for the UK competition, and identify practical alternatives. Reviewed the [mission proposal](../../wiki/mission/trn_secondary_mission_proposal.md), [design baseline](../../wiki/mission/design_baseline.md) and preliminary PDR against the working tree at `702439e`.

**Verified delta.** The [2026-27 Guidelines](https://drive.google.com/file/d/1CqrLnBajyVfQ7YMIJLVT1tdNgBAfVKk6/view) permit missions inspired by prior satellite missions and assess originality alongside performance and scientific relevance. The [PDR guidance](https://drive.google.com/file/d/1hNw26tLk7Iz-TagNiDK-bo2z6jWvUOva/view) asks for a clear experiment beyond the primary measurements. Canada's [Team Swordfish](https://fiona-cai.github.io/Team-Swordfish/) won the 2024 Canadian Technical Achievement and Best Science Mission awards for camera-and-inertial TRN. The challenge manager confirmed the use of live images and a reference map. The public account gives no position-error figures and leaves the onboard flight result unresolved. [2024 award coverage](https://spaceq.ca/cansat-challenge-has-students-designing-and-building-can-sized-satellites/) The European competition organisers report that the UK's [Team Eclipse](https://adsabs.harvard.edu/pdf/2011ESASP.700..285W) derived a descent wind profile in 2010 using accelerometer and compass data after its GNSS failed. [Huygens imaging analysis](https://spiftp.esac.esa.int/data/SPICE/HUYGENS/misc/documents/DSIR_IMAGING-EKARKOSCHKA.PDF) also has precedent for recovering drift from descent imagery. The defendable contribution is a same-descent school-scale comparison of a map-matched trajectory and its derived wind estimate against a separately logged GNSS comparison branch, with data availability and failure cases reported. The source search is bounded and does not establish priority.

**Evidence and limits.** [Acquisition results](../../wiki/studies/acquisition_first_fix.md) show in simulation that visually sparse farmland can undermine acquisition. [Wind retrieval results](../../wiki/studies/wind_retrieval_end_to_end.md#5-s1-cannot-see-any-of-this) show in simulation that shared canopy glide can bias both wind estimates even if they agree. The target Pi throughput, real-terrain matching and flight performance remain unverified. This checkpoint reviewed documents, source and existing study evidence without generating new measurements.

**Recommendation and next action.** Keep the current mission for the PDR due 26 November. Make the image-versus-GNSS comparison the main experiment and define valid layers before scoring. Test representative real imagery and actual Pi timing before committing to a live demonstration. Preserve offline replay as the first fallback, with passive touchdown prediction as stretch. If real imagery cannot support a meaningful comparison, consider a controlled radio-fading experiment comparing one ground antenna polarisation against two orthogonal receive paths using the same transmissions, or a paired-probe test of atmospheric temperature measurement lag. These are proposals for team selection. No mission or PDR decision was adopted in this review.

## Current handoff - preliminary PDR, 14–18 November 2026

**Objective:** read the new PDR guidance and produce a neatly rendered preliminary report grounded in the current project. Deliverables are [the PDF](../../output/pdf/cansat_pdr_preliminary.pdf), [editable LaTeX](../../output/pdf/pdr/cansat_pdr_preliminary.tex) and [build notes](../../output/pdf/pdr/README.md). Baseline is `702439e456775dc6e8673f02be7a0e1375dcf61a` plus the existing dirty working tree; no commit was made. Earlier wiki relocation, source modifications, PCB artifacts, `.gitignore` deletion and raw evidence were preserved.

**18 November electrical section draft.** Checked Section 4.2 against the Drive guidance and reference rubric. Drafted processor rationale, sensor capability and interface choices, a power diagram and a modelled endurance estimate. Current KiCad files contain a populated MAIN schematic and footprint placement. POWER and RF remain empty project shells. Assembly, rail checks, sensor calibration and endurance remain open. Check layout when integrating the draft.

**18 November mark-scheme revision.** Read the [reference mark scheme](https://drive.google.com/file/d/11Vy_lmZl5IOop-UIJo3-M98J3fZ7pV9n/view) directly and confirmed that its three-point software band calls for a block diagram of each mission. This revision supersedes the shorter reply below. It provides about 300 words, both figures and short indicative pseudocode in the main section. Appendix work is deferred. The report's eight-page main limit still comes from the current guidance. Verify layout when the text and figures are incorporated.

**18 November software section draft.** Re-read Section 2 of the [Drive guidance](https://drive.google.com/file/d/1hNw26tLk7Iz-TagNiDK-bo2z6jWvUOva/view) and drafted replacement text in the task reply. It targets the existing one-page allocation with roughly 190 words, one diagram per mission and an appendix reference for the code. Checked the design against the [implementation report](../../wiki/software/flight_software.md), [Pi deployment](../../code/deploy/pi/README.md) and [packet decoder](../../code/cansat/telemetry.py). Five local decoder-example cases passed, covering a valid packet, short packet, bad CRC, foreign identifier and missing readings. The revised page still needs a layout check if adopted into LaTeX. The existing PDF and source retain the 14 November wording.

**Verified delta:** re-listed the CANSAT 2027 Drive folder and read the five-page PDR guidance and 2026-27 Guidelines through the plugin. The guidance controls the six headings, anonymity, dated AI references and eight-main/ten-appendix limits; the older May rubric is not treated as current authority. The report has one cover, eight main pages and four appendix pages. It includes original conceptual mission/power diagrams and a mechanical sketch, proposed milestone/risk/outreach tables, canopy sizing, measurable test criteria, all fourteen constraints, source references and an AI-use register. The sketch is not CAD/as-built evidence. Independent Luna evidence investigation/review found potentially overstated milestone statuses; physical/real-image gates now say Not started and host/synthetic groundwork is separate.

**Evidence and checks:** [source snapshots and verification folder](pdr_draft_2026-11-14/), [verification JSON](pdr_draft_2026-11-14/verification.json), and [repeatable checker](pdr_draft_2026-11-14/verify.py). Tectonic 0.17.0 compiled the PDF; page/section placement, no overfull boxes or missing-glyph warnings, canopy arithmetic and five local decoder-example cases were checked. All thirteen final pages were raster-inspected for legibility, tables, diagrams, margins and footers. Ofcom's official IR2030 is now dated 23 October 2026; its candidate band/airborne/ERP/duty conditions were rechecked for the report, without certifying hardware emissions. No firmware gate, costly simulation, target execution or physical measurement was performed.

**Unresolved and next action:** students/Team Leader must replace proposed four-person roles, confirm skills, registration, any mandatory template/new rubric, support, actual event bookings and final hardware choices. Full flight cost, physical construction, fit/mass, calibration, endurance, radio and real-image performance remain unproved. The software report's generated verification directory is absent here, so historical counts are explicitly reported claims rather than re-inspected logs. Complete historical AI/source dates, obtain dated physical evidence and revise the student-owned draft before submission. Current PDR drafting does not change selected hardware or mission targets.

## Wiki cleanup handoff - 10 November 2026

**Objective:** make the large local wiki easier to navigate while retaining engineering detail, provenance and raw evidence. The starting revision is `702439e456775dc6e8673f02be7a0e1375dcf61a`; this work is uncommitted. The pre-existing `.gitignore` deletion, modified `AGENTS.md`, PCB files, caches and generated work were left alone.

**Verified delta:** moved 25 documents into mission, hardware, software, studies, mathematics, references and historical hardware sections. The wiki top level now has two files rather than 27: its index and the unchanged, previously untracked season-comparison note. Short section indexes explain the authority and evidence scope of each report. The root README now routes readers to those indexes. Long current reports have collapsible contents lists; all original report headings remain. The four explicitly historical 4 October PCB reviews are grouped separately from current BOM/wiring references. High-confidence stale rules-availability statements now point to the existing 2 November comparison; historical calculation inputs, numbers and results were not recalculated or relabelled as physical evidence.

**Evidence:** [relocation map and original hashes](wiki_cleanup/relocation.json), [verification report](wiki_cleanup/verification.json), and [repeatable checker](wiki_cleanup/verify.py). The latest check covered 53 Markdown files and 477 local file/heading links, with zero missing active targets or anchors; every relocated document is reachable from the wiki index. It confirmed original headings in all 24 moved Markdown reports, LaTeX changes limited to reference paths, 12 protected files byte-identical (including source snapshots, reference artifacts, rules note and pre-existing agent instructions), and 192 retained result files unchanged. Two retained-run navigation READMEs received path-only repairs. Seven Python files received comment/docstring path updates; their ASTs match HEAD after docstrings are removed. Independent Luna review found one archive-index link, now fixed, and no other important prose/scientific issues.

**Limits and next action:** this was documentation housekeeping. No flight software tests, target execution, hardware measurements, simulation reruns, LaTeX/PDF build or Drive re-verification occurred. The byte-preserved archived proposal draft still has its original relative links; use the live destinations in the history index. Missing local firmware handoffs are labelled unavailable rather than linked as present. All moved paths are recorded for recovering older references; no compatibility stubs were added. Continue engineering work from the relevant section and local open-items plan; commit the relocation as a coherent change when requested, preserving unrelated work.

## 2026-27 guidelines received - 2 November 2026

The user added the 2026-27 UK CanSat Guidelines to the Drive folder. Differences from the 2025-26 edition are in `wiki/regulations_2026-27_changes.md`. This supersedes every earlier note below that the current rules are absent from the folder. Both PDFs were read in full, key sections word-diffed, and the Drive text cross-checked against `pdftotext`. Nothing was built, measured or rerun; no design, code or requirement was changed.

- **Deadlines:** PDR 26 November 2026, CDR 4 February 2027, FDR 19 April 2027, National Final 27-29 April 2027. Registration closed on 2 October; records do not show whether the team registered.
- **PDR:** now 8 pages plus 10 of appendices (was 20 plus unlimited) and now counts towards finalist selection with the CDR. **CDR:** 20 plus 15 pages and a required 2-minute video of the physical CanSat. **FDR:** 30 plus 15 pages.
- **Templates and rubrics:** the template is no longer in the guidelines and goes to Team Leaders separately. No 2026-27 template or guidance is in Drive, and the mark schemes there date from May 2026.
- **Rules:** only 1, 5 and 14 changed in substance. External antennas are limited to 30 mm (the current internal antennas are unaffected). Battery is now mandatory (no effect). Rule 14 adds a reason, launch-day interference; our frequency is a compile-time constant, so changing it needs a reflash.
- **Removed:** the Rocket Launches section (5-10 minute pad wait, thrust time, coast). Those figures are now assumptions, not rule text. Published marking percentages are also gone.

Later the same day the user added `PDR guidance.pdf` to Drive. `PDR_2026-27_PLAN.md` now gives the section-by-section plan against it and the 36-mark scheme, which still says 20 pages and may be out of date. Largest gaps: no physical build evidence in the repository, no ground receiver specified, and no real team, schedule, mechanical or outreach content yet. Nothing was built or tested.

Open: confirm registration; ask the Team Leader whether a separate template or newer rubric exists; ask the launch provider about the launch profile and whether reflashing satisfies rule 14; make the stale references listed in the changes note current.

## Second review of the 30 September maths PDF - 13 October 2026

Request: re-check all the maths in `cansat_maths.pdf` and compare it with the current mission scope and implementations. Report: `wiki/mathematics/cansat_maths_pdf_review.md`. The file is byte-identical (SHA-256 `771cacde…1a4f`) to the attachment audited on 1 October as `type_shit.pdf`. This was a check of derivations, arithmetic and document/code consistency: no simulation was rerun, nothing was measured, and no source, proposal, PDF or code was changed.

- **Maths:** all 249 numbered equations re-derived by hand; sections 6 to 9 re-derived a second time independently. About 115 stated values in sections 2 to 5 and every table entry in section 9 recomputed or matched to `sim/maths/results/verification.json`: no mismatches. Found: the known transfer-function comma (still at `wiki/mathematics/cansat_mathematics.tex:2192`, and also at `sim/maths/core_fragment.tex:91`), "3.670" for 3.671 in section 2.6, an unnamed pitch axis for the blur figures, and stale "46 tests" / "compilation failed" sentences still in the current source (lines 2588, 2814).
- **Scope:** the PDF's worked numbers use 1280 x 800 / f = 640 px, 10.5 m/s, a 300 m start and 15 filter states; the report tabulates them at the current baseline. Its error-budget crossover, plain filter, lag-only wind error and matched-parameter landing coverage have been overtaken by the 9 to 11 October studies.
- **Proposal:** the 13 October appendices still print about a dozen statements the PDF corrected. Most concrete: I.3 defines the eddy coordinate increasing upward while I.6 gives it a positive rate during descent, and I.1 contradicts the revised F.6/F.7. Also K.2/K.3, Appendix C wording, G.4 "N ≈ 24", L.2, L.3, J.6 "open".
- **Code:** conventions, Jacobian signs, gate, turbulence model and smoother match the PDF. `landing.py:262-268` adds position covariance as an independent term, which PDF section 8.1 warns against; the cross term has not been measured. The proposal's coordinate-sign slip does not reach `windprofile.py` (it uses the absolute increment).

Open: the suggested fixes in the report's section 6 are not applied. Check scripts are in the session scratch folder only. Only file page 34 was seen as a rendered image; the Drive folder (listed 13 October) still holds only the 2025 regulations.

## Documentation alignment — 13 October 2026

The user authorised rewriting the mission proposal and all related documents to the current BOM. [Current design baseline](../../wiki/mission/design_baseline.md) now records parts, rates/interfaces, mission interpretation, evidence and unresolved qualification. [Live proposal](../../wiki/mission/trn_secondary_mission_proposal.md) was rewritten, with its September source preserved in `wiki/history/`; mathematical derivations and historical simulation inputs/results remain traceable. Older dated entries below are session records, not competing current configurations. Statements that the proposal was not edited describe those earlier sessions only.

Aligned electronics/temperature docs, navigation/acquisition/wind/link/budget studies, maths source/audit, README and PDR checklist. Current design: Pi Zero 2 W + STM32F405, BMI088, MS5611, GA10K3MCD1 with ADS1115/OPA333/150 kOhm, IMX296/Edmund optics, protected 2S pack, E22 and MAX-M10S. Reference radio telemetry is 40 bytes; serial Nav is a separate 32-byte payload, at the 230400-baud reference link rate. Hardware and both mission software diagrams are in proposal section 8. Proposed MAIN designators were reconciled with saved schematic references; no hardware files were edited.

Mission targets T1 (10 m / 5 s) and S1 (0.5 m/s method agreement) remain. T2 now assesses uncertainty rather than asserting the original crossover shape; S2 is conditional on ground-reference and identifiability evidence. Hardened 17-state navigation is the candidate implementation. Canopy near-11 m/s calibration remains a recommendation, not a measured/frozen selection; prior 10.5 m/s studies remain unchanged.

Verification: independent study and hardware reviews; main Markdown local links checked (zero missing file targets in 25 documents at integration); all 23 proposal sections and A-L appendices retained; radio airtime independently recalculated (40 bytes, 82.176 ms, 8.2176% at 1 Hz under stated settings); reference code cross-check confirms 40-byte radio and 17 ESKF error states. The editable standalone LaTeX compiled successfully with the built-in compiler. No simulations/tests were rerun because execution code and retained results were unchanged; no physical verification or source-PDF regeneration was claimed. See `DOCUMENT_ALIGNMENT_2026-10-13.md` for the file inventory and limits.

Open build work remains: STM32 firmware and full application, fine matcher/acquisition-filter handoff, actual imagery and Pi timing, calibrated lens/probe/canopy/side force, mechanical packaging and full landed cost. The <=6% thermistor excitation goal conflicts with the unadopted 128 SPS/10 Hz (~19.41%) bench schedule; a compliant setting needs qualification. RF mate/harness endpoints remain unresolved. The supplied rules remain 2025-26; current-season rules/dates need confirmation. Actual student owners, weekly Gantt, mechanical sketch and booked outreach/support are still needed for a final PDR.

## First fix, STM32-to-Pi link, mass and power budget - 11 October 2026

Workstream: the first fix with heading unknown (the proposal's coarse mode, an October schedule item, and open issue 5 of 9 October), with two open items delegated: the STM32-to-Pi protocol (open issue 3 of 10 October) and the stale sizing (open issue 7 of 9 October). Reports: `wiki/studies/acquisition_first_fix.md`, `wiki/software/stm32_pi_link_protocol.md`, `wiki/hardware/mass_power_budget.md`. Everything is SYNTHETIC or calculated: no flight, drop, bench or real-imagery data, nothing weighed or metered, nothing run on the Pi or the STM32, and no firmware.

### Completed

- `code/cansat/coarse.py`: flight code for the Pi Zero 2 W that gets the first fix from one image with no compass and no GPS. `Leveller` (tilt from mean specific force, heading carried by the gyro), `CoarseMap` (1 m/px map prepared on the pad), `acquire` (search over position and 60 headings, landmark matches, interim solve, refinement at 1 m/px, final solve; refuses with a reason and never raises), `Acquirer` (a fix counts only when two images agree through the gyro). 31 tests.
- `sim/nav/farmland.py` (helper): procedural farmland in five styles with a map-day and a flight-day version of the same ground. 21 tests. `sim/nav/scene.py`: camera views of a raster world and the onboard map cut from it. 10 tests.
- `sim/nav/run_acquisition_mc.py`: simulated descents, rendered images, the flight code, scored against truth. 36 scenarios (11,664 images) before the review's fixes, then five scenarios on the final code. 5 tests.
- `code/cansat/link.py`, `code/tests/link_vectors.json`, `sim/nav/run_link_mc.py` (helper): the serial protocol between the two processors, its reference codec, golden vectors for a future C implementation, and a closed-loop check through the navigation Monte Carlo. 52 + 7 tests.
- `sim/systems/budget.py`, `run_budget.py` (helper): mass, power and descent for the current BOM, with every item tagged measured (none), datasheet, vendor, calculated or assumed. 44 tests.
- `sim/nav/test_acquisition_independent.py` (independent reviewer): own renderer, terrain, brute-force matcher and pendulum. 24 tests, one of them a recorded limit.
- `code/tests/bench_onboard.py` now times map preparation, one acquisition with and without a compass, and the leveller.

### Strongest evidence

- First fix, synthetic mixed farmland, default seasonal change (70 % of fields redrawn, sun 20 degrees lower), 96 descents: a fix from 91 % of images, 1 % of fixes over 10 m, 3.1 m RMS; a confirmed fix within 5 s of the canopy settling in 84 % of descents and within 7 s in 94 %; none of the 90 first confirmed fixes over 10 m.
- By terrain: pasture 97 % of images and none wrong; arable (9 ha fields) 41 %, 9 % of fixes over 10 m, confirmed within 5 s in 35 % of descents; open (30 ha) 20 %; tramline-dominated 3 %. Stage 1 was right in 65 % of arable images, so the heading search is not what fails; corner-like landmarks are what is short.
- Wrong fixes are a trade of tilt for shift (about 3 degrees of false tilt). 17 fixes in 7,530 were over 20 m out, with 4 to 17 degrees, and the two-image check rejected all 17. It does not reject the 10 to 15 m ones: 5 of 93 confirmed fixes on arable terrain.
- What changed since the map: nothing 0.24 m; sun only 0.9 m; fields only 1.7 m; both 4.3 m. Edge strength against brightness: 91 % of images against 27 %. 1 m/px map against 2 m/px: 91 % and 3.1 m against 57 % and 5.0 m. Compass: 89 % against 91 %, with 17 large FFTs in place of 123.
- Final code on the same 24 descents of five scenarios: identical counts of fixes over 10 m and over 20 m, 12 fewer fixes in 720 images.
- Independent re-derivation: stage 1 lands on a brute-force optimum; mean match error (-0.002, 0.014) m with 0.01 m standard error; 151 malformed calls neither raised nor returned a wrong fix; no fix in 48 images of scenes with no right answer.
- Link, closed loop, 160 descents: through the codec 0.607 m RMS against 0.607 m; 5 % frame loss 0.607 m; under 19 degree swing (64 descents) a 0.5 s outage gives 0.39 m with cumulative integrals and 41 m with per-interval increments. 230400 baud is 22.7 % used.
- Budget: expected mass 335 g (sigma 9 g) against 350 g, 6 % chance of exceeding it with independent items and 15 % if the printed parts err together; 3 h on the pad with the Pi idle, a flight and a 1 h beacon use 4.3 of 19.6 Wh; a canopy that does 10.5 m/s in standard air does 10.1 m/s on a cold dense day.

### Report check

`wiki/studies/acquisition_first_fix.md` was checked number by number against `sim/nav/results/acquisition_first_run/` and `acquisition/` by the author, not by a separate reviewer: the usage limit was reached once and a separate fact-check was not run. Figures from exploratory runs that were not retained are marked as such in the report. The link report's results table was left unfilled when its helper was cut off; it was filled from the helper's result files and the helper confirmed the numbers when it resumed. The budget report was spot-checked by hand (shell mass, drag area, descent sensitivity, cold-day rate).

### Defects found and fixed this session

- By the independent review, in `coarse.py`: a view that fits the map in two places gave a confident fix at the wrong one (520 m out on a map with a duplicated tile), and stage 1 kept one peak per heading so the rival was never seen; `Acquirer` confirmed the same frame delivered twice; a missing timestamp raised on that and every later image; one absurd IMU sample disabled the leveller for the rest of the flight, and wrong-shaped samples raised; a wide compass prior created hypotheses without limit; an attitude that is not a rotation was accepted. All fixed, each with a test. The review also showed a 16 g shock would leave tens of degrees of false tilt in the leveller; samples outside 0.5 g to 2 g are now left out of its average.
- By the Monte Carlo: the solver's covariance was two to two and a half times too small for the errors it made; the returned covariance is now scaled.
- By the unit tests while writing: `acquire` raised when given no map; a NaN prior radius was accepted.

### Open issues

1. **Decisions needed from the team** (acquisition report section 9; budget report): an orthoimage of the launch site, which decides whether a first fix within 5 s is achievable; T1's first-fix wording; the magnetometer; whether to build matching on boundaries; whether the parachute counts toward 350 g; trimming the canopy to 11.0 m/s measured. These add to the eight decisions of 9 and 10 October, which are still open.
2. **Large fields.** On the terrain that most resembles a rocketry field the first fix comes from four images in ten and one fix in eleven is over 10 m out. Straight boundaries are not used, because the solver takes one scalar precision per match.
3. **The full Monte Carlo has not been rerun on the final code.** The laptop was on battery when the review's fixes were done. `python sim/nav/run_acquisition_mc.py --trials 48 --workers 5` takes about an hour on mains and rewrites `sim/nav/results/acquisition/`.
4. A can near the edge of the map window may not be searchable (250 m of cover from the default 1024 m window, whatever the tilt). Recorded as an expected failure in the reviewer's tests.
5. The confirmed fix has not been handed to the navigation filter in simulation, and there is no flight-code fine matcher: the one the 9 October study used is simulation code.
6. Nothing is timed on the Pi. The acquisition takes 1.4 to 2.1 s per image on the laptop; the Monte Carlo assumes one attempt per second.
7. Link: no firmware on either side, no C checked against the vectors, GNSS frames not yet fed into `landing.py`, timeouts assumed, Pi serial settings recalled and not re-read.
8. Budget: no enclosure design (55 % of the mass variance), nothing weighed, converter efficiencies recalled. It lists 19 disagreements between project documents, among them that `wiki/history/hardware/mainboard_placement.md` no longer matches the saved board (44 x 64 mm outline against 44 x 65 mm in the note) and that the BOM's 32-byte packet is 40 bytes in the code.
9. Carried over and unchanged: canopy choice, the can's side force, coherent false matches in tracking, no real imagery or map, no visual odometry below 80 m, 2026-27 rules absent from the Drive folder (top level checked 11 October: unchanged).

### Next

Highest value: obtain an orthoimage of a candidate launch site, ideally a summer and a winter one, and run it through `scene.py` and `coarse.py` in place of the synthetic farmland. It replaces the two largest assumptions at once and decides items 1 and 2. Then: `code/tests/bench_onboard.py` on the Pi Zero 2 W; the full Monte Carlo rerun on mains; a solver and filter update that accept a 2 x 2 precision per match so that boundaries can be used; weigh the camera stack and print a first shell.

### Checks

Run on the final code on 11 October, laptop on battery: `code/tests` 193 passing (110 existing, 31 acquisition, 52 link); `sim/nav` new suites 67 passing (scene 10, farmland 21, acquisition Monte Carlo 5, independent review 24 with one expected failure that records the map-window limit, link Monte Carlo 7); `sim/systems` 60 passing (budget 44, existing sizing 16). Not rerun, because nothing they cover was changed: the 187 existing `sim/nav` tests, `sim/maths` (76) and `sim/temperature` (23). The 36-scenario acquisition run predates the review fixes; the five-scenario run is on the final code (open issue 3).

### Files

New: `code/cansat/coarse.py`, `link.py`; `code/tests/test_coarse.py`, `test_link.py`, `link_vectors.json`; `sim/nav/farmland.py`, `scene.py`, `run_acquisition_mc.py`, `run_link_mc.py`, `test_farmland.py`, `test_scene.py`, `test_acquisition_mc.py`, `test_acquisition_independent.py`, `test_link_mc.py`; `sim/nav/results/acquisition/`, `acquisition_first_run/`, `acquisition_ab/`, `farmland/`, `link/`; `sim/systems/budget.py`, `run_budget.py`, `test_budget.py`, `results/2026-10-11-budget/`; `wiki/studies/acquisition_first_fix.md`, `stm32_pi_link_protocol.md`, `mass_power_budget.md`. Modified: `code/cansat/__init__.py` (docstring), `code/tests/bench_onboard.py` (new cases), `README.md`, this file, `DECISIONS.md`. Not touched: the proposal, BOM, connection guide, PCB, `sim/maths/`, `sim/temperature/`, `eskf.py`, `firstfix.py`, `run_nav_mc.py`, the 1 October sizing and all earlier results.

## Wind retrieval and landing prediction, end to end - 10 October 2026

Workstream: the rest of the science chain after the navigation filter (open issue 6 of 9 October): wind retrieval and landing prediction run on the filter's output, tested against S1, S2 and T3. Report: `wiki/studies/wind_retrieval_end_to_end.md`; sources: `wiki/studies/wind_science_parameter_sources.md`. All results are SYNTHETIC: no flight, drop, bench, wind-tunnel or real-imagery data, and nothing was run on the Pi or the STM32.

### Completed

- `code/cansat/windprofile.py`: Appendix J retrieval as a 14-state Kalman filter and smoother with the mean wind, release velocity, correlated navigation error, canopy glide and accelerometer offset as optional unknowns; streaming `WindFilter` for flight, `retrieve` and layer means for post-flight; `lateral_airspeed`, which turns the can's lateral specific force into its sideways airspeed. 20 tests.
- `code/cansat/landing.py`: flight landing predictor written for the Pi Zero 2 W (drift table built on the pad, bounded cost per update, never raises, fills the existing telemetry fields). 13 tests. Not yet run on a Pi. `code/tests/bench_onboard.py` times the onboard code on the machine it is run on.
- `sim/nav/run_wind_mc.py` and `analyse_wind_mc.py`: descent to the ground -> navigation filter -> wind retrieval (eight variants) and landing prediction (five predictors), 160 descents x 5 canopy classes, plus five sensitivity runs. 7 tests. `run_nav_mc.py` gained `imu_stream` (refactor; four descents bit-identical before and after).
- Helper studies: `sim/nav/similarity_fit.py` (S2 roughness-length feasibility, 21 tests), `wiki/studies/wind_science_parameter_sources.md` (literature; most rows are search excerpts because primary sources could not be opened), `sim/nav/test_wind_independent.py` (independent reviewer, 20 tests).
- Suites passing at close: see "Checks" below.

### Strongest evidence

- Proposal's retrieval against true wind, per axis in 20 m layers, 80-300 m (requirement 0.5 m/s): stable canopy 0.06 m/s from GPS velocity and 0.22 from the navigation filter's; 5 degree trim 0.40 / 0.43 (still inside); 12 degree trim 1.25 / 1.26; 25 degree trim 3.03 / 3.04; 19 degree RMS swing 0.89 / 0.83. Its stated 95 % interval contains the error 92 % of the time on the stable canopy and 2-26 % on the others.
- S1 (image minus GPS wind) reads 0.22-0.33 m/s in all five classes: it passes whatever the wind error is. By layer it is flat at 0.15-0.18 m/s from 80 m to about 220 m; the rise above that is filter start-up.
- With the can's lateral specific force used as an airspeed measurement (side-force gain known to 10 %, body-fixed offset from a hang test to 1 mg): 0.18 / 0.20 / 0.26 / 0.38 / 0.33 m/s from GPS velocity and 0.27-0.41 from image velocity; 87-100 % inside the stated 95 % interval. With the offset found from the can's spin alone: 0.22-0.47. A glide state without airspeed makes things worse (0.79 on the stable canopy).
- Independent re-derivation: the lateral-force relation holds as a time average (residual explained to within 2 % by the line sitting 0.8-2.2 degrees off the can's axis; 2 s averaging leaves 0.07 / 0.26 / 0.33 m/s for stable / gliding / swinging with ideal sensors) and fails sample by sample; the retrieval converges at second order to an exact Gaussian-process solve (1.8e-4 m/s).
- S2: one descent's 80-300 m winds put z0 within a factor 10 of truth in 29 % of cases (24 % for the proposal's least-squares fit, whose own interval is about 9 times too narrow); with a 6 m anemometer mean good to 0.2 m/s, 98 %.
- T3, stable canopy: landing error 17.6 m RMS at 250 m, 6.9 m at 100 m, 2.3 m at 20 m from GPS; TRN the same above 80 m and 3.0 m at 20 m; dead reckoning 34 m growing to 96 m; 93-98 % of touchdowns inside the GPS-fed predictor's 95 % ellipse. With a 12 degree trim the ellipse holds 62-84 % above 80 m unless the predictor carries a glide state.

### Report check

`wiki/studies/wind_retrieval_end_to_end.md` was fact-checked against the result files by a separate read-only reviewer: about 330 numeric claims, 6 wrong or unsupported numbers and about 14 statements scoped too widely, all corrected. The most important was a headline that said the proposal's retrieval works only without any glide; the 5 degree class passes at 0.40-0.43 m/s. Figures quoted from the independent reviewer's own runs are marked as such in the report.

### Defects found and fixed this session

- Independent review of the flight predictor: no bound on the time step (one bad timestamp stopped predictions for the rest of the descent); NaN gain or absurd velocity poisoned the state permanently; malformed input raised out of `update`; no gate on a wild velocity; negative position covariance crashed the ellipse code. All fixed, each with a test.
- The first gate then refused about one GPS velocity in ten under violent swing (found by the Monte Carlo); it now refuses only values that also miss by more than 4 m/s.
- Airspeed window too short for a swinging canopy (1 s gave 1.7 m/s error on a 0.8 m/s signal); now 2 s. Docstrings that claimed the lateral-force relation holds instantaneously, and that the descent-rate rescaling is exact, corrected.

### Open issues

1. **Decisions needed from the team** (report section 10): S1's wording; S2's wording and the anemometer's role; whether to pursue the airspeed measurement; glide state in the flight predictor. These add to the four decisions of 9 October, which are still open.
2. **The can's real side force is unmeasured and is the main risk to the airspeed result.** The simulator's can obeys the law the analysis assumes. Literature gives a bracket of roughly 0 to 2.3 times the assumed gain and an unverified hint of near-zero force at small angles for short flat-ended cylinders. A 30 % gain error already fails the requirement on the 12 degree canopy. The calibration test is in report section 6.
3. No STM32-to-Pi serial protocol exists, so the GPS-driven predictor has no GNSS velocity on the Pi; no C port exists for a predictor that survives loss of the Pi; nothing is timed on the Pi.
4. GPS velocity is modelled as truth plus white noise; receiver filter lag under swing is not modelled.
5. Carried over from 9 October and unchanged: coherent false matches, no real imagery or map, no visual odometry below 80 m, coarse matcher and yaw search not in the loop, stale `sim/systems` sizing, 2026-27 rules absent from the Drive folder (top level checked 10 October: still only the 2025 regulations).

### Next

Highest value: the hang-in-airflow calibration of the can's side force (report section 6), before the canopy is chosen, because it decides whether glide can be measured or must be designed out. Then: run `code/tests/bench_onboard.py` on the Pi Zero 2 W; define the STM32-to-Pi protocol with forwarded GNSS velocity; log the BMI088 lateral axes at 100 Hz on the first drops and replay them through `lateral_airspeed`.

### Checks

Run on the final code on 10 October: `code/tests` 110 passing (77 existing, 20 wind profile, 13 landing); `sim/nav` 187 passing (139 existing, 7 wind Monte Carlo, 21 roughness study, 20 independent). `sim/maths` (76), `sim/systems` (16) and `sim/temperature` (23) were not touched and not rerun. The full Monte Carlo was rerun after the last code change so every figure in the report comes from one code state; the five sensitivity runs predate a change to the landing predictor's gate, which affects none of the wind figures quoted from them.

### Files

New: `code/cansat/windprofile.py`, `landing.py`; `code/tests/test_windprofile.py`, `test_landing.py`, `bench_onboard.py`; `sim/nav/run_wind_mc.py`, `analyse_wind_mc.py`, `test_wind_mc.py`, `similarity_fit.py`, `test_similarity_fit.py`, `test_wind_independent.py`; `sim/nav/results/wind_mc/`, `sim/nav/results/similarity_fit/`; `wiki/studies/wind_retrieval_end_to_end.md`, `wiki/studies/wind_science_parameter_sources.md`. Modified: `sim/nav/run_nav_mc.py` (`imu_stream` refactor only), `code/cansat/__init__.py` (docstring), `README.md`, this file, `DECISIONS.md`. Not touched: the proposal, BOM, PCB, `sim/maths/`, `sim/systems/`, `sim/temperature/`, yesterday's results under `sim/nav/results/nav_mc/`. Truth batches and raw per-descent records are regenerated under `sim/nav/generated/` (git-ignored).

## Closed-loop navigation simulation - 9 October 2026

Workstream: the October "filter in simulation" milestone, i.e. the nonlinear image-to-filter coupling the 1 October audit lists as missing. Report: `wiki/studies/navigation_closed_loop_simulation.md`; sourced inputs: `wiki/studies/navigation_parameter_sources.md`. All results are SYNTHETIC: no flight, drop, bench or real-imagery data.

### Completed

- `code/cansat/eskf.py`: candidate flight filter, 17-state error-state Kalman filter (position, velocity, attitude, accel and gyro bias, baro bias, camera time offset) with iterated update, post-fit rejection, prior recovery and rate-dependent gyro noise, each switchable. 21 tests.
- `code/cansat/firstfix.py`: pose from one image with unknown yaw (2-point consensus, 6-DoF refinement, refusal with a reason). 20 tests.
- `sim/nav/truth.py`: batch multibody descent (canopy with apparent mass and angle-of-attack force law, inextensible line, rigid can, drop-Dryden wind), IMU from rigid-body kinematics. 11 tests.
- `sim/nav/run_nav_mc.py`: 109 scenarios x 160 descents over four canopy classes, including a start from the first-fix solver. 16 tests. `fix_bounds.py`: single-image Cramer-Rao bounds and the section 12 budget. `analyse_nav_mc.py`, `plotting.py` (36 tests): tables and 17 figures.
- Helper studies, each with results under `sim/nav/results/`: `ncc_attitude_tolerance.py` (8 tests), `image_in_loop.py` (15 tests), `characterise_descent.py` (30 configurations), and `test_independent_checks.py` (53 independent checks).
- Suites passing at close: code/tests 77 (36 existing, 21 filter, 20 first fix), sim/nav 139 (truth 11, nav_mc 16, independent 53, ncc 8, image-in-loop 15, plotting 36), sim/maths 76 and sim/systems 16 untouched.

### Strongest evidence

- Matched model (filter told everything): horizontal RMS 0.082 m equals filter 1-sigma 0.081 m; mean NEES 16.29-16.39 +/- 0.25 against 16 in all four canopy classes. Independent reviewer's own matched world: 16.7-17.5 against 17. Descent model agrees with a separately derived Lagrangian double pendulum to 1.5e-7 rad; energy and angular momentum conserved to 1e-8.
- The proposal's filter (one EKF update per image, chi-square gate) with the baseline error set: 22.7 m RMS, 92.5 % of descents within 10 m. A 1 ms camera delay alone: 75 % within 10 m. A 15 m / 4-6 degree first fix: 44 %.
- Full filter, same errors: 0.61 m RMS, 1.1 m 95th percentile, 2.7 m worst, 100 % within 10 m (benign, moderate, severe); 0.40 m RMS for the violent class (19 degree RMS swing). Protection level exceeded in 0-3 % of epochs against 5 % allowed. This is error relative to the map: a 2.5 m rigid map offset passes straight through.
- Error is flat with height (0.48-0.74 m from 300 m to 80 m), set by landmark map and height error. One image bounds tilt to 0.03 degrees at 300 m. The proposal's attitude-dominated regime and ~290 m crossover do not appear.
- Sensitivities: landmark height error 0.3 / 1 / 5 m gives 0.44 / 0.61 / 1.79 m RMS; central half of the image only gives 1.42 m; 8 landmarks at 1 Hz gives 1.04 m RMS, 5.1 m worst; ICM-42688-P gyro gives no gain; uncalibrated gyro scale and cross-axis gives 0.96 m if the filter is told and 2.09 m if not; constant camera delay up to 20 ms is estimated and harmless, 10 ms of jitter costs attitude only.
- First fix from 16 coarse matches with 30 % wrong: fix on the first image in 96.3 % of descents, within 5 s in 100 %, 1.66 m RMS; needs at least 8 good matches. The fine matcher tolerates 5-10 degrees of yaw error, so unknown yaw needs about 36 coarse hypotheses or the magnetometer.
- Image in the loop (21 runs, sinusoid terrain): locked runs match the geometry model (0.381 m against 0.377 m RMS); no steady-state false matches in 34,917; one of six first-fix draws (9.6 m, 3 degrees out) locked onto a texture repeat 26 m away while reporting 0.9 m. Rectify plus correlate took 0.19 s per image for 21.5 landmarks on a loaded laptop.
- Canopy glide: a canopy trimming at 12 degrees glides at 1.9 m/s and gives 1.32 m/s of false wind per axis in 20 m layers (requirement 0.5); 25 degrees gives 3.05 m/s; a stable canopy 0.03 m/s. Common to image and GPS winds, so S1 cannot detect it. Navigation velocity error itself is 0.18 m/s per axis in 20 m layers, correlated over 1.6 s.

### Report check

`wiki/studies/navigation_closed_loop_simulation.md` was fact-checked against the result files by a separate read-only reviewer: about 380 numeric claims, 20 corrections (12 numbers, 8 wordings), all applied. Claims it could not trace to a result file are worded as such in the report.

### Defects found and fixed this session

- Iterated update reset its covariance twice (found by the independent checks).
- Prior recovery could be triggered by a single image of mostly bad matches (found by the independent checks); now needs three starved images and a majority that agree.
- First-fix solver raised an exception when a trial pose put a landmark in the camera plane (found by the Monte Carlo).
- Monte Carlo offered landmarks whose search patch did not fit in the image (found by the image-in-the-loop run).

### Open issues

1. **Decisions needed from the team** (report section 10): canopy type; restating T2's predicted error shape; magnetometer or yaw search for the first fix; designing for 8-12 landmarks at 1-2.5 Hz instead of 50 at 5 Hz.
2. Coherent false matches are unsolved: 5 of 30 landmarks sharing one 8 m shift put half of descents beyond 10 m. Must be prevented in landmark selection and the matcher.
3. No real imagery, no real map, no Pi Zero 2 W timing, no measured canopy behaviour, no bench timing of the camera trigger. Every "assumed" row of the report's input table is unmeasured.
4. No visual odometry below 80 m: error grows to 3.0 m RMS by the ground.
5. The coarse matcher was characterised but not run in the loop; the yaw search is not implemented.
6. Wind retrieval has not been run on the filter's output.
7. Stale elsewhere: the proposal still names an Orange Pi H618 and an OV9281; `sim/systems/run_sizing.py` uses that camera and a single 18650 (47 g) where the BOM has a 34 g camera body and a ~100 g 2S pack, which by my arithmetic (assuming a further 15 g for lens and adapter; the script was not rerun) moves its typical mass estimate from about 209 g to about 290 g and its high case from about 276 g to about 350 g, at the limit. `sim/systems/run_flight_state_mc.py` has no retained output. The chosen lens is fisheye-like (about 110-115 degrees on this sensor), not the 90 degree pinhole the BOM text implies.
8. The 2026-27 rules are still absent from the Drive reference folder.

### Next

Highest value: decide the canopy (item 1), because it sets whether the wind science can meet its target at all, then measure glide and swing on the first drops. For navigation: time one coarse and one fine correlation on the Pi Zero 2 W, then replay real orthoimagery of a candidate site through `image_in_loop.py` in place of the sinusoid terrain.

### Files

New: `code/cansat/eskf.py`, `firstfix.py`; `code/tests/test_eskf.py`, `test_firstfix.py`; everything under `sim/nav/`; `wiki/studies/navigation_closed_loop_simulation.md`, `wiki/studies/navigation_parameter_sources.md`. Modified: `README.md`, this file, `DECISIONS.md`. Not touched: the proposal, BOM, PCB, `sim/maths/`, `sim/systems/`, `sim/temperature/` and earlier results. Truth batches and raw per-descent records are regenerated under `sim/nav/generated/` (git-ignored).

## Mathematics status - 1 October 2026

## Current attachment audit

- Read the supplied 52-page `type_shit.pdf`, local project context, all existing mathematical models/tests and connected reference folder. This is not a Git checkout; there are no additional role instructions, flight software or measured flight logs. Drive Control Systems and Design Reviews remain empty; available rules are for 2025-2026.
- Created `wiki/mathematics/mathematics_simulation_audit.md` and a complete 249-equation coverage table across 56 mathematical families. Every entry names checks, experiments and restrictions. Representative family tests are not universal theorem proofs or physical certification.
- Expanded the suite from 46 to **76 passing tests**. Added independently rendered image matching/pose experiments (144 trials, 1,296 attempted landmarks), 1,000 matched 15-state linear navigation descents, 20,000-draw uncertainty experiments, 1,000 covariance-model comparisons and processing/radio sweeps.
- Fixed NCC normalization's memory growth: a roughly 2.97 GB coarse-window array is avoided; new traced temporary peak is about 7.70 MB. Existing NCC tests and all new checks pass.
- Reran the previous 2,000-descent scenarios separately. Scenario dictionaries reproduce exactly; original evidence remains untouched.
- Recorded a PDF page-34 transfer-function typo: numerator should be `1 + sqrt(3) i omega`, not the printed comma expression. State-space resolvent and spectrum tests confirm the correction. Source PDF/proposal/LaTeX remain unchanged.
- Retained inputs, synthetic ensembles, matched/rejected image records, individual host timings, source hash, plots and checks in `sim/maths/results/attachment_audit/`.

### Strongest current evidence

- Flat procedural-image position RMS 0.049 m; unmodelled 2 m / 5 m relief increases it to **2.170 / 5.359 m**, with local nominal 95% containment **66.7% / 33.3%**. All periodic-texture trials are rejected. These are half-resolution local synthetic experiments, not satellite-map flight performance.
- Assumed 15-degree swing on a 1.5 m line produces **2.059 m/s instantaneous false-wind RMS** while both sensor inversions agree exactly. Shared physical error must be calibrated; image-versus-GPS agreement is insufficient.
- Matched 15-state navigation mean NEES is 14.71-15.09 versus expected 15. With map updates stopped below 80 m, final horizontal RMS is 0.832 m for the assumed independent velocity channel. There is no actual nonlinear image-to-ESKF coupling.
- The exact generating covariance model wins only 223/1,000 fixed-candidate likelihood comparisons. A single short noisy descent is weak evidence for a unique turbulence prior.
- Assumed 250 ms serial service at 5 Hz produces 7.45 s final queue wait over 150 frames. H618/full-pipeline timing is unmeasured. Illustrative SF7 40-byte airtime is 82.176 ms; the 1% budget used in arithmetic is not a regulatory assertion.

### Open issues / next actions

1. Highest value: synchronised suspension/captive-carry calibration with independent reference-point motion and velocity truth; estimate lateral lag, shared swing error and temporal measurement covariance, then validate on held-out logs.
2. Replay representative terrain/DEM imagery through the actual H618 pipeline with logging/radio active. Measure first fix, errors, throughput, queue growth, memory and rejected matches; couple image outputs to a nonlinear ESKF and wind model.
3. Current rules, actual radio settings, power/endurance, load tests, thermistor response and independent atmospheric truth remain missing. Safe-target divert remains hypothetical for the passive canopy. General noisy SDP solve is not implemented.
4. A supplied rendered PDF now exists, superseding the earlier absence of a PDF artifact. Local editor compilation is still unverified; the audit does not claim a complete layout review.

### Files changed this audit

Modified `sim/maths/models.py` (NCC), `README.md`, this status and `DECISIONS.md`. Added `feasibility.py`, `test_feasibility.py`, `equation_coverage.py`, `run_feasibility.py`, `plot_feasibility.py`, `check_feasibility_outputs.py`, `wiki/mathematics/mathematics_simulation_audit.md` and retained results/plots under `sim/maths/results/attachment_audit/`. Original sources and earlier experimental evidence were preserved.

## Prior work - 30 September 2026

The following sections retain the previous session's findings and limitations as historical context; current audit updates are above.

## Completed

- Read the goal objective, local proposal, project instructions and connected CANSAT 2027 reference folder. Control Systems and Design Reviews folders were empty; available regulations describe 2025–2026, not confirmed 2026–2027 rules. This local folder has no Git history.
- Created one standalone deliverable: `wiki/mathematics/cansat_mathematics.tex`. All derivations, numerical results, plotted coordinates, topic coverage and handoff are embedded; no external includes/images/bibliography are required.
- Covered the proposal's entire Appendix E mathematics index and supporting data-collection arithmetic. Preserved the original proposal; documented corrections and model restrictions in the new document.
- Established exact two-state transverse covariance, positive spectral density, Gaussian-process/Kalman/RTS equivalence, and monotonic conditioning for a fixed final landing point. Explained why changing remaining-drift variance has no general monotonic guarantee.
- Added reproducible NumPy reference models, 46 passing tests and 2,000 independent synthetic descents per scenario, including lag mismatch, correlated vision errors, nonlinear drag and ground-floor/substep sensitivity.
- Continued verification with an augmented AR(1) observation-error state, full smoother cross-height covariance and a jointly estimated uncertain release velocity. Added readable derivations, a two-sample covariance example and comparison tables to the same document.

## Evidence

- Matched-model vision-labelled velocity retrieval: mean component 20 m layer RMS 0.2085 m/s (80–300 m); worst layer 0.2346 m/s. These are synthetic wind-truth errors, not image matching or actual GPS comparison.
- Matched-model nominal 95% ellipse coverage at 100.5 m: 95.15%; mean squared Mahalanobis error 2.0032.
- True AR(1)=0.85 vision noise, incorrectly treated as independent: coverage at 100.5 m falls to 81.6%, and mean layer RMS becomes 0.4904 m/s.
- Correctly tracking the same AR(1) errors on the same trajectories and observations restores landing coverage at 100.5 m to 94.85% and at 20.7 m to 95.10%. Corrected mean component layer RMS is 0.4279 m/s. This assumes known correlation and noise variance, not fitted real-flight errors.
- Joint release-velocity prior experiment: first-cell wind interval coverage improves from 17.275% when release velocity is incorrectly fixed to 94.625% when jointly marginalised. Its first-cell RMS changes from 1.813 to 0.291 m/s. Wind-cell centre and observation endpoint are explicitly distinguished.
- Augmented correlated-error RTS posterior means and the entire cross-height covariance agree with an independent batch GP calculation within 3e-13. The marginal initial-condition formula agrees with a separate joint Gaussian inversion. These are five additional tests.
- At the 160–180 m layer, full matched-vision posterior SD is 0.2146 m/s, versus 0.1132 when off-diagonal terms are wrongly omitted; observed RMS is 0.2192 m/s. For the corrected coloured-error case these are 0.4345, 0.1735 and 0.4473 m/s. GPS posterior correlations in the example instead make the diagonal-only value too large.
- Independent nonlinear lateral-drag ratio sensitivity: nominal lag inversion RMS 0.5700 / 0.4929 m/s for ratios 0.5 / 2, even with noiseless motion. Calibrated linear inverses reduce these to 0.0112 / 0.0008 m/s for the tested smooth gust.
- Persistent evidence: `sim/maths/results/verification.json`, `tests.txt`, `synthetic_profile.csv` and `document_checks.json`. No experimental measurements were created or altered.

## Limitations / unresolved work

- **PDF compilation unverified.** Built-in compiler attempts, including the continuation, returned `Unable to find standard directories for platform`; no local TeX executable was available. Source structure/reference checks pass, but rendered layout and macro/package support cannot be asserted. Editor opening was requested; the app reported it queued. No TeX/plugin installation was attempted.
- No actual image matcher, onboard ESKF, first-fix benchmark, flight data, measured canopy drag, temperature calibration or independent atmospheric truth exists here. Simulation verification cannot establish real-flight T1/S1/S2/T3 performance.
- Need calibrated lateral response, sensor timing/extrinsics and temporal error covariance; joint datum/truth covariance; thermistor response; mast representativeness; atmospheric model identification; actual radio, load, power and current-rule inputs.
- SDP exactness conditions are derived; no semidefinite solve or certificate was issued. Passive CanSat reachability remains a hypothetical decision exercise.

## Files created / modified

- Deliverable: `wiki/mathematics/cansat_mathematics.tex`.
- Reproducibility: `sim/maths/models.py`, `test_models.py`, `test_navigation_extra.py`, `test_physics_extra.py`, `test_retrieval_extra.py`, `run_verification.py`, `build_document.py`, `check_document.py` and the results above.
- Internal reviewed assembly sources: `sim/maths/physics_fragment.tex`, `navigation_fragment.tex`, `core_fragment.tex`. Final document contains their text directly; they are not compile dependencies.
- State: this file and `DECISIONS.md`; README links the deliverable.

## Next

Use a synchronised suspension/drop calibration to measure lateral canopy response and temporal image/velocity errors; replace the two dominant simulation assumptions with measured uncertainties and rerun. Separately, compile the standalone source once the app's compiler environment is available and inspect the rendered pages.

## Independent temperature workstream — 9 October 2026

Completed analogue probe models, offline air-step fitting and retained synthetic evidence independently of Claude's navigation work. See `BOTS/PLANS/TEMPERATURE_STATUS.md` for scope, files, decisions, evidence and unresolved measurement requirements, and `wiki/hardware/temperature_probe_characterisation.md` for the engineering report. Verification: 23 tests pass; 180,000 noise-equivalent draws, 512 synthetic fits, output/hash checks and visual plot inspection completed. No measured installed sensor performance or hardware change is claimed. Highest-value next action is the mounted air-step experiment with a calibrated independent reference. Earlier navigation entries are retained for their owner to update.
