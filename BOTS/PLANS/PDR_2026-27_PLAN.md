# 2026-27 PDR plan - 2 November 2026

## Preliminary draft - 14 November 2026

The [rendered preliminary PDR](../../output/pdf/cansat_pdr_preliminary.pdf) and [editable LaTeX](../../output/pdf/pdr/cansat_pdr_preliminary.tex) now follow the six guidance headings, with a cover, eight main pages and four appendix pages. [Build instructions](../../output/pdf/pdr/README.md), [document verification](pdr_draft_2026-11-14/verification.json) and [repeatable checker](pdr_draft_2026-11-14/verify.py) accompany it. Current guidance and guidelines were re-read through Drive; the Design Reviews folder is still empty. Extracted source text and the raw guidance PDF are preserved in that evidence folder.

This is an internal preliminary draft. Four student roles, schedule/owners, support routes, canopy/material/ground receiver suggestions and outreach targets are explicitly proposed. Skills, registration/template status, full flight cost, actual construction and physical tests remain unconfirmed. Independent Luna evidence review prompted the physical/real-image milestone statuses to be marked Not started; host/synthetic software groundwork is described separately. Historical software counts are attributed to the retained implementation report because its generated verification directory is absent here. No mission software, raw evidence or simulations were changed or rerun.

Next: students and Team Leader verify those facts, replace proposed allocations, secure physical evidence and review the separate issued-template requirement. The report's own attribution covers current drafting; historical AI/source dates still need completion. The May rubric is not treated as this season's authority. Ofcom IR2030 was rechecked at its newer 23 October 2026 edition for the report's candidate radio paragraph; radiated/emissions compliance remains unverified.

## Original section-by-section plan

Replaces the page plan, template structure and rule table in `PDR_FULL_MARKS_CHECKLIST.md`. That checklist's evidence ideas per criterion are still useful.

**Due 23:59, 26 November 2026, as a PDF only.** Limit: 8 pages excluding cover, plus an optional 10 pages of appendices. Content beyond the limit will not be read.

## Sources and how far to trust them

- [PDR guidance](https://drive.google.com/file/d/1hNw26tLk7Iz-TagNiDK-bo2z6jWvUOva/view): 5 pages, added 2 November 2026. It sets the sections, formats and limits. It agrees with the 2026-27 guidelines on 8 + 10 pages.
- [PDR mark scheme](https://drive.google.com/file/d/11Vy_lmZl5IOop-UIJo3-M98J3fZ7pV9n/view): 36 marks, uploaded May 2026. **It still says "20 pages plus unlimited appendices", so it predates this guidance and may not be the rubric used this year.** It is the only itemised scheme we have, so this plan targets its top bands while keeping to the guidance format. The right edge of its secondary-mission top band is clipped in the PDF.
- The guidance also names four judging categories per section: Scientific value, Technical achievement, Professional competencies and Outreach. These match the competition's judging categories.
- A separate Word template may still exist: the guidelines say one is issued to Team Leaders, while this guidance has blank "Your plan" tables that may serve as the template. **Ask the Team Leader.** The Drive Design Reviews folder is empty.

Everything below marked "proposed" is a recommendation for the team to accept or change. Student names, skills, mentors, dates and outreach bookings must be real.

## Marks by guidance section

| Section | Scheme rows | Marks | Suggested main pages |
|---|---|---:|---:|
| Whole report | Reporting template | 2 | - |
| 1 Team & Mission | Roles 2, Primary 3, Secondary 3 | 8 | 1 |
| 2 Software Design | Software 3 | 3 | 1 |
| 3 Project Planning | Plan 3, Competencies 3, Risk 3 | 9 | 1.25 |
| 4 CanSat Design and Initial Build | Mechanical 1 + 2, Electrical 3, Ground support 2 | 8 | 3 |
| 5 Testing | Testing 3 | 3 | 1.25 |
| 6 Outreach | Outreach 3 | 3 | 0.5 |
| **Total** | | **36** | **8** |

Section 4 gets the most pages because the guidance calls it "the core evidence of a workable idea", even though section 3 has more scheme marks. Do not add a contents page: only the cover is excluded from the 8.

**Where the marks are today.** About 15 marks have strong material to condense (primary, secondary, electrical, software, risk). The 2 template marks depend on format. **The other 19 need work that does not yet exist:** roles, plan, competencies, mechanical, ground support, testing and outreach.

## Where guidance and mark scheme pull apart

| Topic | Guidance | Mark scheme top band | Do this |
|---|---|---|---|
| Plan | 6-8 gating milestones, not task-by-task | Gantt with detailed information on all aspects (3) | Milestone table in the main report; one-page weekly Gantt in an appendix |
| Risks | Three most significant | Range and consequences across all areas (2), plus mitigations (3) | Three risks from three different areas, consequence in the Risk cell; full register in an appendix |
| Primary | One to two sentences only | Radio and ground station (2), hardware and software solutions (3) | Two sentences that name all of these |
| Roles | One line each | Understanding of what each role covers (2) | One line per student that states concrete responsibilities |
| Testing | Test, verifies, pass criteria | All key guidelines and consequences discussed (3) | Keep three columns and write "Pass: ... If it fails: ..." in the third; all 14 rules in an appendix |
| Support | Skills, gaps, support secured | How support will be obtained (3) | Skills table, then gap, route, status for each gap |
| Build evidence | Hands-on evidence expected | No row | Include it anyway; the guidance lists it as what judges look for |
| Landing | Type and sizing required | No row | Keep short but do it; there is no marks row, but the guidance requires it |

Using the guidance columns as written avoids any risk of being treated as off-template.

## Section by section

### Whole report (2 marks)

- Follow the guidance headings exactly; use the template if one is issued.
- No names or photographs of team members anywhere. Use Student 1, Student 2 and so on. Check the backgrounds of build photos.
- **Reference all AI use, with tool name and date.** Unreferenced material cannot be marked, and this applies "even after editing" to code snippets, component images and AI-generated reports. Our proposal, simulations and flight code were heavily AI-assisted, so a one-page AI and source table in the appendix is essential. The report must also be the team's own work: students should write it and be able to explain it.
- Reference component images, datasheets and adapted code.
- Keep every figure to one configuration: Pi Zero 2 W, STM32F405, E22-900M22S, 40-byte packet. Never state simulated numbers as measured.

### 1 Team & Mission (8 marks)

**1.1 Roles (2).** One line per student naming what they own, for example "Student 2 - Flight software lead: STM32 sensor timing, telemetry and logging". Cover software, electronics, mechanics and recovery, science and navigation, testing, ground station, project management and outreach. Missing: real student allocation; the proposal only has workstreams.

**1.2 Primary (3).** Proposed two sentences, to be reworded by the team:

> After release and during descent, our CanSat will measure air temperature (external NTC probe) and pressure (MS5611) and transmit both once per second from an STM32F405 through an E22 LoRa radio to our ground station. A Python ground program will log the packets, calculate altitude and plot altitude against time and temperature against altitude.

**1.2 Secondary (3).** One paragraph covering what, why, hypothesis, hardware and software. Proposed content:

- What: terrain-relative navigation, matching downward camera images to an onboard map to locate the CanSat without GPS in the loop, then using that track to retrieve a wind profile.
- Why: navigation without GNSS, the technique used by planetary landers, on a student budget. GPS is flown only as independent truth.
- Hypotheses: horizontal error of at most 10 m above 80 m (T1), and image and GPS winds agreeing within 0.5 m/s RMS per axis in 20 m layers from 80 to 300 m (S1).
- Hardware and software: IMX296 camera, BMI088 IMU, Pi Zero 2 W, Python navigation filter.
- Feasibility: one clause on the fallback to logged imagery and post-flight analysis if live navigation fails.

Leave S2-S4, T2-T4 and the maths for an appendix or for later. Word S1 as method agreement, not absolute wind accuracy.

### 2 Software Design (3 marks)

Guidance: languages, libraries, hardware compatibility, block diagrams, indicative code. Top band: basic block diagrams for **both** missions.

- Language table: C for STM32F405 firmware, Python with NumPy on the Pi Zero 2 W, Picamera2 and libcamera for the camera, pyserial for the link. Say why the split exists: primary telemetry survives a Pi or Linux failure.
- Modules: sensing, flight states, telemetry, logging, Pi link, acquisition, navigation filter, wind and landing prediction, ground decoder and plots.
- Two diagrams, from proposal section 8. **The secondary diagram is out of date**: it still shows the fine matcher and handoff as outstanding, though both are now integrated per `wiki/software/flight_software.md`. A flight-state diagram is a useful third if space allows.
- Indicative code: 10-20 lines in an appendix, for example the telemetry packet. Reference it.
- State status plainly: host tests and software-in-the-loop only, no target execution yet.

### 3 Project Planning (9 marks)

**3.1 Milestones (3).** Table of Milestone, Target date, Owner, Status, from now to 4 February 2027. Proposed eight:

| Milestone | Proposed date |
|---|---|
| PDR submitted | 26 Nov 2026 |
| Flight parts in hand; landed cost under £400 confirmed | 4 Dec 2026 |
| First canopy drop test at flight mass | 12 Dec 2026 |
| Primary telemetry from flight board to ground station | 18 Dec 2026 |
| Camera and navigation timed on the Pi; real imagery run through the pipeline | 8 Jan 2027 |
| Full stack in the can, weighed at 300-350 g | 15 Jan 2027 |
| Range, 3-hour and full-system drop tests complete | 25 Jan 2027 |
| CDR report and video submitted | 4 Feb 2027 |

Fit these to the team's real availability, including exams and the Christmas break. The appendix Gantt adds science, procurement, electronics, mechanics, software, integration, testing, reports, outreach and effort per step. It also shows PDR feedback (w/c 14 Dec).

**3.2 Skills and support (3).** Skills table by student, then each gap with its support route, what help is needed and whether it is secured. The proposal names likely gaps: radio and embedded integration, mechanical load testing, atmospheric and thermal calibration. Top band needs a stated route. STEM Ambassadors is the route named in the guidelines. Show proposed help as proposed.

**3.3 Top three risks (3).** Proposed, from different areas:

1. Delivery: live navigation not integrated on real hardware by CDR, so the secondary mission stalls. Mitigation: protected primary path, go/no-go gates, cut stretch work first, fall back to logged imagery.
2. Technical: mass or fit exceeds limits, with about 335 g expected, a modelled 6-15 % chance above 350 g, and no enclosure design. Consequence: failed launch check. Mitigation: early weighing, printed fit test, named parts to trim.
3. Team or supply: skill gaps and part lead times delay integration. Mitigation: support route, spares, weekly review. A real-terrain risk is the alternative: first-fix results depend strongly on field type in simulation.

Give likelihood and impact for each. Full register in the appendix.

### 4 CanSat Design and Initial Build (8 marks)

"Rather than a plan only": each subsection should show something real. **The repository holds PCB layouts, renders, simulations and test logs, but no photographs or physical measurements. If physical work exists, photograph it with dates. If not, this is the most urgent gap.** Proposed minimum before 26 November: print a dummy shell and check the fit, sew a canopy, drop it at about 335 g, and pull-test a hardpoint. Add a breadboard sensor or radio test if parts are available. Simulation results and PCB renders count as engineering progress only if labelled as such.

**4.1 Mechanical (1 + 2).** High-level description and a labelled sketch (section or stack-up): top RF board, MAIN, side Pi, battery, bottom camera with window, probe and shield, antennas, switch and battery access, parachute hardpoint. Materials table with justified choices: frame and shell, window, fasteners, canopy, lines. Include why the wall must be non-metallic (internal radio antenna), and how the camera window stays optically clear. Missing: all of it. Polymers, window and enclosure are not selected. The guidance example allows a sketch in the appendix, but keep it in the main report because it carries the mark.

**4.2 Electrical (3).** Justify the STM32 and Pi split. Sensor table: function, why chosen, key capability, **limitation**, interface and compatibility. Top band is capabilities, limitations and compatibility, so include MS5611 (I2C or SPI as built), BMI088, thermistor chain, IMX296 (CSI to Pi), MAX-M10S and E22. Limitations already known include the probe's unmeasured in-air response and the Pi's unmeasured throughput. Include the power tree and the 3-hour result: about 4.3 of 19.6 Wh used in the modelled idle-pad, flight and beacon scenario, calculated and not measured. Cost: the full landed flight cost against £400 is still not established and should be, at least as an estimate.

**4.3 Landing and recovery (no row).** Parachute type and sizing. Proposed sizing, using the guidance formula with m = 0.335 kg, Cd = 0.75 (assumed), rho = 1.225 kg/m3 and v = 11 m/s: A = 2mg / (Cd rho v^2) = 0.059 m2, or about 27 cm diameter for a round canopy (calculated). The canopy type is undecided, and glide matters for the wind science, so justify the choice. Say the drop test will calibrate Cd. Include the 50 N attachment plan.

**4.4 Ground support (2).** Top band is justified choices. **No ground receiver is specified anywhere in the project documents.** Choose and justify: receiver (a matching 868 MHz-band radio at the ground, not the 433 MHz kit radio), antenna and whether a Yagi is needed, laptop, logging and plotting software, power, and spare frequency setting. Show that it receives the 40-byte packet at 869.525 MHz with the same LoRa settings. The ground program does not yet exist. Include any anemometer or mast only if the science relies on it. **Update 24 Nov 2026:** recommended equipment, link budget and draft text are in [ground_support_equipment.md](../../wiki/hardware/ground_support_equipment.md).

### 5 Testing (3 marks)

Tests before CDR with numeric pass criteria. "You must include your own tests, not replicate the examples". Top band: all key guidelines plus consequences.

Proposed main table, numbers to be agreed by the team:

| Test | Verifies | Pass, and if it fails |
|---|---|---|
| Sensor-to-ground timed run | Primary mission, 1 Hz | At least 95 % of packets received and plotted over 10 min. If not: fix scheduler or receiver |
| Radio range in flight configuration | Link | Same rate at 500 m line of sight. If not: change settings, add a ground Yagi |
| Frequency change (rule 14) | Retuning | Link restored on a second frequency within an agreed time. If not: add a command or simpler reflash |
| Stowed fit and weighing | Rules 1-3 | Fits a 66 x 115 mm gauge; 300-350 g including parachute. If not: trim or ballast, recheck canopy |
| 3-hour endurance (rule 5) | Power | Primary telemetry still running after 3 h at pad load, then a flight sequence. If not: reduce load |
| Attachment pull (rule 9) | 50 N | Holds 60 N for 30 s with no damage. If not: reinforce and retest |
| Launch load (rule 11) | 20 g | No movement or failure at about 66 N on the stack (335 g at 20 g, calculated), with a function check. State that static load is not a full launch. If not: add retention |
| Drop at flight mass (rule 10) | Descent | Settled speed 10-15 m/s from at least 15 m. If not: resize canopy |
| Battery and switch access (rules 6-7) | Field use | Change in under 2 min, assembled. If not: redesign access |
| Link fault test | Robustness | Corrupted and missing packets leave the ground log running. If not: fix decoder |
| Pi camera and matcher timing | Secondary mission | Sustained capture and matching at an agreed rate for a full descent. If not: reduce load |
| Real imagery replay | T1 feasibility | Fix rate and error measured on a real orthoimage. If not: reduce the claim, fall back to offline analysis |
| Probe response | Temperature | Installed response measured against a reference. If not: revise mount or limit science |

**Do not copy the guidance's drop-test criterion.** "Falls from 10 m in more than 1 second" passes even with no parachute: free fall over 10 m takes about 1.4 s (calculated). A 10 m drop is also too short to measure terminal speed: at 11 m/s, reaching 95 % of terminal speed takes about 14 m (calculated). Use a higher drop and time only the settled part.

Put all 14 rules in the appendix, including safe materials, reusable recovery, the recovery-not-guaranteed plan and the £400 ledger. Note the 30 mm antenna rule as not applicable while the antennas are internal.

### 6 Outreach (3 marks)

Who, how and when before 4 February 2027, with target numbers. Top band: varied methods and audiences, creative and engaging. A useful model is the DHSB example (3/3 on our own estimate in `wiki/references/example_review_assessment.md`, not a judge's mark): a Year 7 competition to design the can's exterior, plus school channels and a society. Proposed ideas from the proposal, to be booked for real:

- Younger pupils: a hands-on "find where you are from the map" terrain-matching activity.
- School audience: live primary telemetry demo with graphs.
- Community and online: descent imagery over a map, explaining uncertainty.

Give a reason for each audience and method, a date, an owner and a reach estimate. Do not use student names or faces. Keep to half a page.

## Proposed appendix plan (10 pages maximum)

| Page(s) | Content |
|---|---|
| 1 | Weekly Gantt |
| 1 | Full risk register |
| 2 | 14-rule requirements-to-test matrix |
| 1 | Mass, power and cost budgets |
| 1 | Sensor detail and interfaces |
| 1 | Mechanical CAD or extra sketches |
| 1 | Indicative code |
| 1 | Navigation feasibility evidence, labelled as simulated |
| 1 | References and AI-use table |

The 52-page maths PDF and full proposal cannot be attached. Summarise them.

## Order of work

1. Now: ask the Team Leader whether a template or newer rubric exists, and confirm registration. Agree roles, skills, support and outreach.
2. This week: mechanical sketch, materials, ground station selection, canopy prototype.
3. By about 16 November: physical evidence, test table with thresholds, milestones and Gantt, updated diagrams.
4. By about 20 November: first full draft within 8 + 10 pages, to mentor or Team Leader.
5. By 24 November: final check, leaving two days' margin. Use the list below.

## Final check

- [ ] 8 pages or fewer excluding cover; appendices 10 or fewer; PDF
- [ ] Guidance headings used; template used if issued
- [ ] No names or team-member photographs; photos dated
- [ ] AI, code, image and text sources referenced with tool or source and date
- [ ] Primary statement names temperature, pressure, 1 Hz, radio, ground station, hardware and software
- [ ] Secondary paragraph has a hypothesis, purpose, hardware and software
- [ ] Block diagrams for both missions
- [ ] Every test has a numeric pass and a failure consequence; own tests, not the examples
- [ ] Planned, calculated, simulated and measured results labelled
- [ ] Figures agree across sections
