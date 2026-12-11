# Temperature workstream status — 9 October 2026

## Scope / ownership

Separate from Claude's navigation, first-fix, image matching and descent work. New files under `sim/temperature/` and `wiki/hardware/temperature_probe_characterisation.md` only, plus scoped project-record additions. No final change to existing navigation/source/simulation files. An early helper's adaptation to `sim/nav/test_independent_checks.py` was reversed after the user directed a different workstream; no navigation changes are claimed or retained as this work.

## Completed

- Read project README, root/role instructions, status/decisions, BOM/connection guide, mission temperature requirement and available Drive folder/CDR reference. There are no Git commits. Relevant manufacturer TE/TI references checked online; Drive remains read-only.
- Implemented nominal TE-table/Steinhart–Hart conversion, signed ADC/PGA scaling, ratiometric sensitivities, paired acquisition schedule and nonlinear one-node electrothermal reference model in `sim/temperature/models.py`.
- Implemented offline CSV first-order air-step identification, with known event time, irregular timestamps, offset/gain/initial-state profiling and descriptive residual/identifiability checks in `step_fit.py`.
- Ran 180,000 Gaussian noise-equivalent readout draws, 512 independently generated noisy step fits, pulse/conductance/tau sensitivities and synthetic descent temperature profiles. Retained raw trials and hashes under `sim/temperature/results/2026-10-09-verified/`.
- Added 23 passing tests. Independent closed-form step, finite-difference Jacobian, power maximum, heat balance, resolved pulse, timestep refinement, invalid input, two-pole mismatch and sampling-limit checks pass. Output integrity checker passes for 14 hashed artifacts and three numerical source files. Both PNG charts visually inspected. CSV CLI end-to-end example recovers 0.99859 s from synthetic 1 s truth.
- Documented conclusions, limits, provenance and a discriminating mounted-air experiment in `wiki/hardware/temperature_probe_characterisation.md`.

## Strongest evidence (calculated / synthetic only)

- Constant beta 3976 K conversion differs from the TE nominal table by +1.595 K at −20°C and about +0.700 K at 0°C. Nominal three-point SH fit agrees within 0.00014 K at six separate table points; this is curve consistency, not purchased-probe accuracy.
- ADS1115 noise-equivalent input scenario predicts 0.00817 K RMS at 25°C, compared with 0.00815 K from 20,000 draws. No second quantisation variance is added. Offset/range/calibration effects are separate.
- Assumed 128 SPS paired / 10 Hz schedule: 19.41 ms ON, 19.41% duty, subject to real settling/readiness checks. 8 SPS cannot provide 10 Hz pairs.
- Assumed 1 s thermal tau at 10.5 m/s: 10.5 m smoothing length and 0.105 K ramp lag. Assumed sharp inversion gives 0.579 K peak lag. A 20 K warm body with lead/air conductance ratio 1% gives 0.198 K equilibrium bias.
- 128 synthetic 10 Hz step trials with true tau 0.3 s give a central 95% estimator spread 0.29713–0.30265 s. These are conditional synthetic distributions, not measured confidence intervals.

## Open issues / next

No measured installed airflow tau, lead coupling, self-heating, radiation bias, channel settling, reference response or individual R(T) calibration. The meaning of ≤1 s response (t63 or t90) needs mission-owner resolution before qualification. No sensor/hardware/firmware baseline changed.

Highest value next action: record repeated mounted air-to-air steps with a calibrated fast independent reference at ≥10 Hz, then warm/cool electronics, vary excitation duty and airflow while preserving raw records. Fit and inspect residuals; quantify measured t63/t90 and relative calibration errors separately. Details and support/rejection criteria are in the report.

## Files

New: `sim/temperature/{models.py,test_models.py,step_fit.py,test_step_fit.py,run_study.py,check_results.py}`, the report, this record and retained results. `BOTS/PLANS/STATUS.md` and `DECISIONS.md` receive scoped entries only. Exploratory results in `sim/temperature/results/2026-10-09/` are preserved but superseded for conclusions by the verified run. NumPy/Pillow already existed; no dependency/service was installed. Raw measurements, proposal, BOM, CAD/PCB and Claude's work are preserved.
