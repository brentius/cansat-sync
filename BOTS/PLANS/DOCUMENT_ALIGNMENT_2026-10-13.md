# Mission documentation alignment — 13 October 2026

## Scope and completed work

User request: rewrite the mission proposal and related documents to align with the latest BOM. All work was local; Google Drive was not edited. The BOM's exact selected components and dated purchasing evidence were preserved, with stale cross-document statements corrected. The live proposal now describes current primary and secondary missions, architecture, hardware, software maturity, budgets, science limitations, test gates, analysis and open decisions. Its 23 numbered sections and A-L mathematical appendices remain.

New `wiki/mission/design_baseline.md` gives a shared configuration summary and identifies authority by subject. The original proposal was copied before rewriting to `wiki/history/trn_secondary_mission_proposal_2026-09-27.md`; its SHA-256 is `a03ad965384e4491e3d838b65a409e20e88656c654aac5d3c76437234ca2f0b9`. The original was read-only; the live copy's read-only attribute was cleared for the user-authorised rewrite. The archived copy retains the original bytes/attribute and original relative-link context is explained in its directory README.

## File inventory

Rewritten or aligned:

- `wiki/mission/trn_secondary_mission_proposal.md`, `README.md`.
- `wiki/hardware/flight_computer_bom.md`, `flight_computer_connections.md`, `sensor_bom.md`.
- `wiki/history/hardware/mainboard_placement.md`, `mainboard_completion.md`, `schematic_bom_review.md`, `passive_package_review.md`: dated implementation/review scope retained rather than historical checks relabelled as current.
- `wiki/hardware/temperature_options.md`, `temperature_probe_characterisation.md`.
- `wiki/studies/acquisition_first_fix.md`, `navigation_closed_loop_simulation.md`, `navigation_parameter_sources.md`.
- `wiki/studies/wind_retrieval_end_to_end.md`, `wind_science_parameter_sources.md`.
- `wiki/hardware/mass_power_budget.md`, `stm32_pi_link_protocol.md`.
- `wiki/mathematics/cansat_mathematics.tex`, `mathematics_simulation_audit.md`.
- `BOTS/PLANS/PDR_FULL_MARKS_CHECKLIST.md`, `STATUS.md`, `DECISIONS.md`.

Added: `wiki/mission/design_baseline.md`, the archived proposal and `wiki/history/README.md`, this record. The historical comparison of other teams' reviews remains unchanged; it is not a current mission specification. BOTS/PLANS/TEMPERATURE_STATUS.md remains a dated workstream record, with the newer global status/baseline superseding current-status interpretation. Generated mathematics fragments and result-readme files retain their run-specific inputs. No source code, schematics, PCB layouts, CAD or retained simulation/measurement results were changed.

## Main corrections

1. Pi Zero 2 W / STM32F405, BMI088, MS5611, GA10K3MCD1/ADS1115/OPA333/150 kOhm, IMX296/Edmund optics, 2S pack, E22/MAX-M10S replace stale current Orange Pi/OV9281/BME280 claims.
2. Documented selected MAIN J4 and actual MAIN/RF designator scopes; RF mate/harness still unselected/unverified.
3. Separated native 1456 x 1088 capture, calibrated real-lens rays and ideal pinhole simulation; removed guaranteed 5 Hz/H618 timing and old 20 g mission-addition/£50-70 optics claims.
4. Aligned current 230400 UART/40-byte radio vs separate 32-byte serial Nav; checked candidate airtime against current official Ofcom interface conditions.
5. Described current acquisition and hardened 17-state filter, preserved plain 15-state derivation and explicitly incomplete fine matcher/handoff/low-altitude odometry.
6. Updated wind-method/absolute-accuracy distinction, conditional roughness inference and calibrated-air-speed limitations; corrected misleading mathematical-appendix prose about crossover inference, local vertical sampling, pendulum tilt and future anemometer observations.
7. Latest 335 g calculated budget and energy scenario replace old sizing claims; retained historical 10.5 m/s trials and near 11 m/s drop-calibration recommendation as separate evidence.
8. Added primary/secondary software and hardware/data diagrams; updated PDR checklist progress without inventing student ownership, dates, outreach or physical evidence.

## Verification actually performed

- Read-only independent Luna reviews of study consistency and selected hardware/interfaces; their actionable issues were integrated.
- Main Markdown local-file links checked across 25 documents at integration: zero missing targets. This checks target existence, not external URL availability or every Markdown anchor.
- Proposal structure: all numbered sections 1-23, appendices A-L and three balanced Mermaid fences retained.
- Radio airtime independently recalculated: 32-byte historical 71.936 ms/7.1936%;40-byte current 82.176 ms/8.2176%, for SF7/BW125/CR4/5, explicit header, radio CRC, preamble 8.
- Read code definitions confirming 40-byte telemetry and 17 ESKF error states; serial reference definitions reviewed.
- Standalone LaTeX source compiled successfully with the built-in editor compiler after the platform notes were updated. A new exportedPDF or full page-by-page layout verification was not produced.
- No execution-code changes; no simulation rerun or regression-test claim. Existing results remain their dated evidence. No physical checks, procurement, external publication or Drive update occurred.

## Remaining gates

Firmware/application integration; target Pi performance/storage and real imagery; RF endpoints and antenna/radio qualification; optical focus/fit/calibration; probe air response/self-heating and duty-compliant schedule; recovery dynamics/side-force calibration; actual flight mass/endurance/landed cost; ground anemometer/support; current-season rules/deadlines; actual team assignments/weekly Gantt/mechanical sketch/outreach plan for submission. Those are engineering/PDR tasks, not unresolved document baseline contradictions.
