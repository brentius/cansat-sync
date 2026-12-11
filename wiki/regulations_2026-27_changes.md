# UK CanSat guidelines: 2026-27 against 2025-26

Written 2 November 2026. Compares the two PDFs in the Drive folder **CANSAT 2027**:

- New: [UK CanSat Competition Guidelines 2026-27](https://drive.google.com/file/d/1CqrLnBajyVfQ7YMIJLVT1tdNgBAfVKk6/view) ("2026 CANSAT regs.pdf", 22 pages).
- Old: [UK CanSat Competition Guidelines 2025-2026](https://drive.google.com/file/d/1LubKeC729i9NbmgHwG-wzu4gwhDO1PfJ/view) ("2025 CANSAT regs.pdf", 26 pages).

**How this was checked.** Both documents were read in full. The requirements, regional launch, eligibility, scoring and presentation sections were also compared word by word by script. Text from the Drive connector was cross-checked against `pdftotext`, and the two agree apart from hyphenation, the £ glyph and link URLs. The embedded images were listed by size, not viewed; the ones listed are mostly a few pixels across, which suggests table borders, so they are unlikely to carry rule text.

Project impacts below are from reading the current documents and code. Nothing was built, measured or rerun.

## What matters most

1. **The PDR limit is now 8 pages plus 10 pages of appendices, due 26 November 2026, 24 days from this note.** It was 20 pages plus unlimited appendices. The checklist's 20-page allocation no longer works, and the 52-page maths PDF cannot be attached.
2. **The PDR now counts towards reaching the National Final.** Teams are ranked on PDR and CDR scores; last year it was the CDR alone. The relative weighting is not stated.
3. **The CDR now needs a video of the physical CanSat as well as a report.** The video is at most 2 minutes, with both due on 4 February 2027. The text expects a CanSat that has been built, integrated and tested. Target bring-up was still open in the 2 November software review, and no physical enclosure is recorded.
4. **The report templates are no longer in the guidelines.** Annex 1 has been removed; the templates and detailed guidance go to Team Leaders. Off-template reports may be rejected. `PDR guidance.pdf` was added to Drive later on 2 November; see [the PDR plan](../BOTS/PLANS/PDR_2026-27_PLAN.md). The mark schemes in Drive were uploaded on 4 May 2026, before this edition, and the PDR one still says 20 pages, so they may not match it.
5. **External antennas are limited to 30 mm.** The current design is not affected, because both antennas are planned inside the can, but it removes the external-whip fallback.
6. **The Rocket Launches section has gone.** Only the 20 g limit and the 300-400 m altitude survive. The 5-10 minute pad wait, 0.5-1.5 s burn and 5-7 s coast are no longer rule text, and our code and documents still cite them.

**The team's registration should be confirmed.** The deadline was 2 October 2026 and the Team Leader workshop was on 27-28 October. Project records do not show whether the team registered.

## Dates

| Item | 2025-26 | 2026-27 |
|---|---|---|
| Registration opens | July 2025 | 1 Sep 2026 |
| Registration deadline | 3 Oct 2025 | **2 Oct 2026 (passed)** |
| Team Leader workshop | October 2025 | **27-28 Oct 2026 (passed)**, York |
| PDR deadline | 21 Nov 2025 | **26 Nov 2026** |
| PDR feedback | w/c 8 Dec 2025 | w/c 14 Dec 2026 |
| CDR deadline | 30 Jan 2026 | **4 Feb 2027** |
| CDR feedback | w/c 23 Feb 2026 | w/c 22 Feb 2027 |
| Finalists notified | w/c 2 Mar 2026 | w/c 1 Mar 2027 |
| Regional launches | March 2026 | March 2027 |
| FDR deadline (finalists) | 1 May 2026 | **19 Apr 2027** (8 days before the final; was 4) |
| National Final | 5-7 May 2026 | **27-29 Apr 2027** |
| European event | To be confirmed | 30 Jun - 2 Jul 2027, ESTEC |

Reports are due by 23:59 on the deadline date.

## Reports

| Item | 2025-26 | 2026-27 |
|---|---|---|
| PDR length | 20 pages + unlimited appendices | **8 pages excluding cover + 10 pages of appendices** |
| CDR length | 25 pages + unlimited appendices | **20 pages excluding cover + 15 pages of appendices** |
| CDR video | None | **Required, at most 2 minutes**, covering physical build, testing and evidence that it works |
| FDR length | 30 pages + unlimited appendices | 30 pages excluding cover + **15 pages of appendices** |
| Template | Annex 1 of the guidelines | Issued separately to Team Leaders, with detailed guidance |
| Late FDR | Marks may be deducted | May not be accepted |
| Over-length pages | "Will not be read" | Consequence not stated; off-template reports may be rejected |

The PDR and CDR each have six areas: team roles and missions; software design; project planning; design (mechanical, electrical, landing and recovery, ground support); testing; outreach. The CDR's design and testing areas are covered by both report and video. The FDR adds launch-day preparation and lessons learned, and must make clear what changed between PDR, CDR and FDR.

Annex 1 also carried guidance that is no longer in the guidelines. Keep following it until the new templates say otherwise:

- no student names, photographs or identifying details
- a photograph of the CanSat in the CDR and FDR
- verification against the CanSat requirements in the FDR

## CanSat requirements

The word-by-word comparison found rules 1, 5 and 14 changed in substance. Rules 2-4, 6-9 and 11-13 differ by punctuation only. Rule 10 is unchanged. So 66 x 115 mm, 300-350 g, 50 N, 10-15 m/s (minimum 10 m/s), 20 g, 3 h and £400 all stand.

| Rule | Change | Effect on this project |
|---|---|---|
| 1 Size | **New: externally mounted antennas must not exceed 30 mm.** New: CanSats outside these dimensions will not fit the rocket and are not suitable for launch. | No conflict in the current design: the 69.3 mm FXP895 radio antenna sits against the wall inside a non-metallic body, and the 25 mm GNSS patch sits under the lid. An external quarter-wave whip at 869.5 MHz (about 86 mm, calculated) is no longer an option. The temperature probe and its shield get no exemption and must stay inside the envelope. |
| 5 Power | **Now must be a battery; solar is optional and cannot replace it.** Was "battery and/or solar panels". New reminder to consider total power. | None. The design is battery-powered with no solar. |
| 14 Frequency | Requirement unchanged. **New reason given: to avoid signal cross-contamination, because many CanSats transmit at once on launch day.** | Worth checking; see below. |

**Rule 14 in our design.** The frequency is the compile-time constant `APP_RADIO_FREQUENCY_HZ` (869.525 MHz, `code/firmware/stm32/app/config.h:39`), applied once at start-up (`app.c:480`). Changing it means rebuilding and reflashing, and the code searches found no field command to change it. Two points follow:

- The rule does not say how quickly the frequency must change, so whether reflashing is enough is a judgement call. It is worth asking the launch provider, because on the day the team must declare a frequency and may have to move.
- The proposal's reading of Ofcom IR2030 allows airborne use at 869.40-869.65 MHz. That 250 kHz fits only two non-overlapping 125 kHz channels (calculated). The legal reading has not been rechecked here.

## Removed: Rocket Launches section

The whole section has gone from the 2026-27 guidelines. It gave:

- CanSats launched individually on solid-fuel rocket motors
- 5-10 minutes of prep with the CanSat loaded, during which it must stay operable
- 10-20 g for 0.5-1.5 s of thrust
- a 5-7 s coast to 300-400 m, then pushed out at peak altitude

Still in the new text: rule 11 (up to 20 g), the 300-400 m altitude, and the three-hour rule 5.

Treat the other figures as **last season's values, kept as assumptions** rather than rule text, and ask the launch provider whether they still hold. The launch-detection thresholds and simulated flight profile are not invalidated, but they no longer have a current rule behind them. The prebooted-Linux decision still stands on rule 5 and the user's stated policy.

## Selection and judging

| Item | 2025-26 | 2026-27 |
|---|---|---|
| Finalist selection | CDR only | **PDR and CDR scores**, ranked within regional groups |
| Regional split | "Equal representation", weighted percentage | "Fair representation", a proportion of places per region |
| Marking weights | Technical 35, Science 35, Professional 20, Outreach 10 | **Published percentages removed**; the four categories remain |
| Basis of final judging | Ongoing, via reports and presentations; performance throughout the project | FDR and National Final presentation "form part of" the final judging |
| Top award | "Best CanSat Project" | "National Winner" |
| Award tie rule | Highest weighting; worked examples given | Science and Technical take priority; examples removed |
| Presentation | "Ideally everybody should contribute" | **All team members expected to take part**; delivery and answering questions are assessed; 7-8 min + 3 min of questions |
| Regional launches | Not used to choose finalists | Unchanged |

## Referencing

The AI rule is unchanged: AI-written text or code must be referenced with tool and date, or the judges may be unable to mark that section. This project uses AI heavily, so it applies broadly. New in 2026-27:

- Example code from manufacturers and retailers may be used or adapted but must be referenced.
- STL and print files adapted from the internet may be used but must be referenced.
- Failure to reference "may result in that piece of evidence not being assessed".
- Do not assume code from AI or the internet works: test it before including it. Check compatibility of generic and aftermarket parts.

## Mission wording

- **Primary mission:** the requirement is unchanged. New prompts ask what practical or scientific purpose the data serves, who benefits, and how it helps future projects, particularly at CDR and FDR.
- **Secondary mission:** the mission must demonstrate scientific, technological or innovative value, and teams "must" (was "should") consider feasibility. The PDR must show the concept is feasible and that there is a clear plan.
- **Landing system example:** airbags removed; struts and legs added. **New: anything that may inflate inside the airframe is not acceptable.** Our design has no airbag or inflatable.
- **Targeted landing example:** "Please do not use" a motorised descent is now "DO NOT", and the provider "will refuse" (was "may refuse") to clear such CanSats. The design uses a passive canopy.

## Smaller changes

- The phases are renumbered and reorganised into seven; the Annex, Contact Us and Further Support sections are gone.
- The launch go/no-go call comes around 3-4 days out (was around 4), and the percentage likelihood is dropped.
- New at regional launches: "Ensure you have a back-up plan for essential components." The provider still carries no electronics spares.
- The National Final venue (York) is no longer stated. The typical Day 1 no longer mentions final integration, and CanSats are expected to be ready on arrival.
- Team Leaders may be educators, not only teachers, and multiple mentors are suggested.
- The workshop kit list drops the resistors, LED and AAA battery holder. It now says that other platforms, such as Arduino, are acceptable. Kits are still not provided to teams.
- The European event is now called the "CanSat Space Engineering Summit" and "Engineering" is added to the subject list.

**Not changed or still unanswered:** eligibility; whether parachute mass counts towards 350 g (still not stated, so keep including it); the 300-400 m launch height; regional limits of 3 teams per organisation; the finance split, with subsidy values still to be confirmed.

## Project documents now out of date

None of these have been rewritten; only the PDR checklist has a warning added.

| Location | Out-of-date content |
|---|---|
| `BOTS/PLANS/PDR_FULL_MARKS_CHECKLIST.md:12,19,37-55,72,79-81,91` | Rules "absent", 20-page limit, Annex 1 template, 2025-26 rule table, page allocation |
| `README.md:57`; `wiki/design_baseline.md:67` | "Rules remain 2025-26" |
| `wiki/trn_secondary_mission_proposal.md:115,385` | "Provisional" limits; no 30 mm limit; rulebook still to confirm |
| `wiki/mass_power_budget.md:14,18,33,37,40` | Old rule text and the statement that the 2026-27 rules are absent |
| `wiki/flight_software.md:33,108-112`; `code/deploy/pi/README.md:48` | Cite the removed Rocket Launches section |
| `code/cansat/flight_state.py:6`; `code/tests/sim_flight.py:4` | Docstrings call the launch profile "the competition's stated" numbers |
| `wiki/example_review_assessment.md:16,203` | Example scoring uses the old 20/25-page limits |
