# PDR full-mark checklist — 13 October 2026

> **2 November 2026: partly out of date.** The 2026-27 guidelines set the PDR at **8 pages plus 10 pages of appendices, due 26 November 2026**, and the template now comes from the Team Leader. The page limits, Annex 1 references and rule table below are from 2025-26, and the rubric may also have changed. Use [the 2026-27 PDR plan](PDR_2026-27_PLAN.md) and [the 2026-27 changes note](../../wiki/regulations_2026-27_changes.md).

This is a criterion checklist and evidence-gap assessment, not a judge's grade or a completed PDR. The supplied PDR rubric has 14 criteria totalling 36 marks. Full marks remain a judging decision. Suggested evidence below makes the top-band requirements reviewable; extra suggested detail is not an additional official criterion.

## Sources and limits

- Supplied PDR rubric: https://drive.google.com/file/d/11Vy_lmZl5IOop-UIJo3-M98J3fZ7pV9n/view . Read through Drive and all five pages inspected visually. Local reference: `wiki/references/pdr_mark_scheme_reference.pdf`.
- Supplied regulations: https://drive.google.com/file/d/1LubKeC729i9NbmgHwG-wzu4gwhDO1PfJ/view . The filename says 2025; the document itself is **UK CanSat Competition Guidelines 2025–2026**. Read primary mission, all 14 requirements, reporting/originality and Annex 1 through Drive.
- The right edge of the secondary-mission top-band cell is clipped in the source PDF itself. Its visible content establishes scientific/technical justification, a hypothesis/why, and identified hardware/software; the checklist paraphrases that intent rather than claiming a complete verbatim transcription.
- Top-level CANSAT 2027 folder and Design Reviews folder searched on 13 October. Top level still contains last season's regulations; Design Reviews returned no files. Public searches did not establish a replacement UK 2026–27 rulebook or current PDR deadline. Confirm the team leader's current issued template/rubric and dates before submission. Do not carry last year's dates into the Gantt chart.
- Project evidence: README, latest BOTS/PLANS/STATUS.md, mission proposal, flight computer BOM, mass/power budget; a read-only Luna subagent reviewed project gaps independently. No design, flight code or raw results were changed. No hardware compliance was physically verified in this review.

## All 36 marks

| Criterion | Maximum | Top-band requirement | Concrete report evidence |
|---|---:|---|---|
| Reporting template | 2 | All template guidelines followed | Use Annex 1 headings and cover; 20 main pages maximum plus clearly separated appendices; anonymous student identifiers; references and AI acknowledgement. Keep mark-bearing summaries in the main report. |
| Organisation and roles | 2 | Understanding of each assigned role | Student identifier, role, specific responsibilities/deliverables and coordination links. Cover science, hardware, software, mechanics, testing, ground station, project management and outreach. Members may hold multiple roles. |
| Primary mission | 3 | Complete mission understanding, radio/ground station and possible hardware/software solutions | Explicitly measure air temperature and pressure during descent and transmit once per second; name sensors, processor, radio, receiver and software; explain logging and planned altitude/time/temperature graphs. |
| Secondary mission | 3 | Scientific/technical justification, hypothesis/why and identified hardware/software | State TRN and wind-profile purpose; measurable hypotheses, outputs and analysis; explain camera/IMU/map/Pi chain and independent GNSS comparison. Separate nominal objectives and stretch work. |
| Project plan | 3 | Detailed schedule covering all aspects | Weekly Gantt or equivalent, tasks and effort estimates; include science, procurement, electronics, mechanics, software, integration, testing, reports, outreach and analysis. Add owners, dependencies, review dates, fallback gates and contingency as practical evidence. |
| Competencies/support | 3 | Skills mapped, gaps identified and how required external support will be obtained | Honest skills matrix; gap-to-support table with support route, intended help, owner and target date. Distinguish confirmed help from proposed help. Include available tools/facilities. |
| Risk analysis | 3 | Risks and consequences across the project plus mitigations | Risk register: cause, effect, likelihood, impact and mitigation. Practical additions: owner, warning trigger and fallback. Include staffing/time/lead times/budget as well as technical risks. |
| Mechanical description/sketch | 1 | High-level description and early sketch | Labelled section/stack-up of the can: dimensions, boards, battery, camera/window, probe, antennas, retention, switch/access and parachute hardpoint. A clear hand sketch is sufficient; CAD is optional. |
| Mechanical materials | 2 | Materials identified and uses justified | Part-to-material table with strength, mass, heat, manufacture, RF/optical implications and cost rationale. Include frame/shell, window, fasteners, parachute and lines. A preliminary shortlist is acceptable. |
| Electrical design | 3 | Processor justification; sensor capabilities, limitations and compatibility understood | Justify STM32/Pi division; sensor table with function, needed capability, relevant range/accuracy/rate/response, power/interface and limits; simple power/data architecture. Use current BOM, not stale proposal parts. |
| Software design | 3 | Overarching approach and basic block diagrams for both missions | Languages/platforms and modules; primary sensor/calibration/time/log/packet/radio/ground graph chain; secondary camera/IMU/map/acquisition/tracking/filter/wind/prediction/log/telemetry chain. Show GNSS truth and fault/fallback paths. |
| Ground support | 2 | Required equipment identified and choices justified | Receiver/antenna/laptop/logger/plotter/power, configuration and recovery kit; justify compatibility/range/portability/offline operation. Include anemometer/mast/calibration if relied upon by science. |
| Testing | 3 | Initial test plan covers all key guidelines and discusses consequences | Requirements-to-test matrix: threshold, method/equipment, planned date/owner, evidence to collect and action on failure. Cover every rule below and mission success requirements. Explain full-system rehearsal. Completed physical qualification is not required at PDR. |
| Outreach | 3 | Varied methods and audiences; creative and engaging plan | Several justified audience/activity combinations with schedule and owners. Example proposals: younger pupils build/match terrain features; school audience sees a live mission demo; local community sees descent imagery over a map and wind results. Add feedback/reach evidence to collect. |
| **Total** | **36** | | |

## Requirements to map into design and test plan

The following are from the supplied **2025–26** document, not confirmed 2026–27 rules. Do not describe planned tests or calculations as physical compliance.

| Requirement | Proposed PDR evidence / verification plan | Consequence if unmet |
|---|---|---|
| Primary mission: air temperature and pressure, once-per-second downlink during descent; analyzable/graphable data | End-to-end sensor-to-ground timestamped log, units/calibration and graph pipeline; quantify packet loss and sampling gaps | Repair sensor/packet/receiver pipeline; prioritise primary over secondary traffic |
| 1. Body 115 mm high, 66 mm diameter; parachute exempt; possible top/bottom radio/GPS antenna exceptions | Dimensioned assembly sketch; later gauge/fit check in flight configuration | Repackage and redesign |
| 2. No antenna/transducer/etc extends beyond can diameter before ejection | Stowed-envelope inspection and deployment/clearance check if relevant | Reposition elements |
| 3. Mass 300–350 g; ballast below 300 g | Itemised estimated budget and margin; later weigh complete flight configuration | Trim components or add retained ballast; recheck canopy |
| 4. Safe materials; no explosives, detonators, pyrotechnics or flammable/dangerous materials | Materials/component review; safety datasheets if required | Substitute materials/components |
| 5. Battery and/or solar power; systems can be on for three continuous hours | Power/energy calculation by operating mode and planned endurance test | Reduce load or revise power source within mass budget |
| 6. Easily accessible battery for replacement/recharge | Sketch access and planned field replacement/recharge demonstration | Revise access/retention |
| 7. Easily accessible master power switch | Sketch and planned demonstration with assembled can | Reposition/protect switch |
| 8. Reusable recovery system; bright fabric recommended; no motorised drone/paraglider conversion | Passive canopy sketch, reuse/packing plan and deployment/recovery tests | Revise recovery system |
| 9. Parachute connection survives 50 N; strength must be tested | Controlled proof-load test of complete load path, with before/after inspection and function check | Reinforce and retest before drops |
| 10. Around 10–15 m/s recommended; minimum should be 10 m/s; launch provider may replace canopy | Calculate area/drag assumptions; planned settled-descent measurement under flight mass, accounting for conditions | Resize/trim canopy and evaluate science sensitivity |
| 11. Survive up to 20 g launch acceleration | Load-path calculation and suitable supervised structural/functional verification; equivalent static load limitations stated | Reinforce/retain parts and recheck mass |
| 12. Recovery not guaranteed | Ground logging, live downlink priorities and planned lost-can/recovery procedure | Mission analysis remains limited to received data |
| 13. Flight budget should not exceed £400; excludes ground support; £50 kit counts if supplied | Complete costed flight BOM with quote status and sufficient procurement allowance; separate ground equipment | Substitute/reduce flight hardware |
| 14. Alterable radio frequency and transmission within UK regulations | Configuration demonstration and current official band/power/duty-cycle/airtime verification for chosen radio mode | Change settings/radio/packet rate before transmitting |

Radio legality is not established by this checklist. Verify current official parameters separately before making a compliance claim.

For the preliminary parachute calculation use `A = 2 m g / (rho Cd v^2)`, defining canopy reference area, mass, air density, assumed drag coefficient, velocity target and sensitivity. For a circular reference area `D = sqrt(4 A / pi)`. This is an initial sizing model, not proof of settled descent speed. A short-drop average speed is not automatically terminal speed.

## Required template coverage beyond separately scored rows

Use cover (team name, organisation, PDR, date), 1.1 roles, 1.2.1 objectives, 1.2.2 measurements/why/how/analysis, 2.1 schedule, 2.2 support, 2.3 risks, 3.1 mechanics, 3.2 electrical, 3.3 software, 3.4 landing/recovery, 3.5 ground support, 3.6 testing, 3.7 overall testing for launch, 3.8 evidence of build, 4 outreach.

3.4 requires preliminary recovery calculations and sketches despite no separate PDR rubric row. 3.7 should explain a representative integrated rehearsal. Retain 3.8: include dated, anonymous photographs of actual existing work/prototypes if available; if there is no assembly, state that honestly and give planned evidence dates. The generic template asks for build photos, while its stage-specific wording reserves functional build evidence/test results for CDR. Do not manufacture evidence or assume a completed flight article is needed for PDR. Sections 5 and 6 are explicitly final-report-only in the supplied template.

Anonymise students as Student 1 etc; avoid names, nicknames, faces or identifying details in report/outreach evidence. Reference borrowed text/figures. If generative AI contributes text or code included in the report, acknowledge the tool and date; supplied rules say unreferenced AI material may be unmarkable. Submit by 23:59 on the **confirmed current-season** deadline.

## Project-specific status after 13 October alignment

1. **Documentation aligned:** the live proposal now uses Pi Zero 2 W, STM32F405, IMX296/Edmund optics, BMI088, MS5611 and GA10K3MCD1. `wiki/mission/design_baseline.md` separates current selections, interface reference code and historical studies. The September proposal is preserved under `wiki/history/`.
2. **Mission diagrams supplied:** live proposal section 8 now includes hardware/data, primary software and secondary software paths. A mechanical sketch and a real weekly Gantt with effort/owners remain to be made. The working proposal is not an anonymous 20-page PDR submission.
3. Identify actual student owners and their competencies, gaps and support routes. Workstream descriptions alone do not provide all the evidence.
4. Justify candidate materials and complete preliminary mechanics/cost budgets. Latest mass model expects about 335 g, with roughly 6-15% probability of exceeding 350 g under its assumed uncertainty model. None of this is measured. No complete enclosure or fully established landed flight cost exists.
5. Make ground station and outreach concrete: equipment selections and reasons; audience-specific activities, real schedule/owner and evidence to collect. Proposed activities are not booked or completed outreach.
6. Proposal section 17 now expands compliance planning across the available requirements; complete precise methods, thresholds, owners, test dates and resulting evidence in the PDR matrix. Set gates/failure responses before tests.
7. Proposal now incorporates newer feasibility limits: first fix depends on terrain; canopy glide can bias both wind methods; agreement with GNSS alone does not establish true wind accuracy; roughness inference needs near-surface support. Pi performance, real imagery, installed temperature response, physical mass/power/drop qualification and STM32 firmware remain unverified. The <=6% thermistor duty goal conflicts with the unadopted 128 SPS/10 Hz bench schedule and needs a compliant firmware setting.

## Suggested 20-page allocation (editorial recommendation)

Cover/contents 1; introduction/roles/objectives/measurements 3; project plan/support/risks 4; mechanics and recovery 3; electrical and budgets 3; software 2; ground support 1; testing/overall rehearsal/build evidence 2; outreach/references 1. Total 20, counting cover and contents conservatively. Adjust for legibility; detailed mathematics, full BOM, schematics, code and raw simulation outputs belong in appendices, with relevant conclusions in the main text.

## Submission gate

- [ ] Current-season issued rules, rubric, template and deadline checked by team leader.
- [ ] All 14 rubric rows supported in the main report.
- [ ] All applicable template sections retained and filled honestly.
- [ ] Every key requirement mapped to verification and consequences.
- [x] Working documents aligned to one selected hardware/interface baseline; check final PDR figures and text against it.
- [ ] Planned, assumed, calculated, simulated and measured evidence clearly distinguished.
- [ ] Main report within 20 pages; appendices clearly separated.
- [ ] Anonymous presentation and complete references/AI acknowledgement checked.

