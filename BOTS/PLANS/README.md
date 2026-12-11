# CanSat context index

Read this index first, then only the records relevant to the task. This is a map, not another status report. Follow current source and dated evidence when a plan disagrees.

- **Resume or choose the next step:** relevant dated sections in [STATUS.md](STATUS.md), then applicable entries in [DECISIONS.md](DECISIONS.md). For firmware work, also check [flight-software open items](2026-11-02-flight-software-open-items.md).
- **PDR and rules:** [preliminary PDF](../../output/pdf/cansat_pdr_preliminary.pdf), [editable LaTeX](../../output/pdf/pdr/cansat_pdr_preliminary.tex), [PDR_2026-27_PLAN.md](PDR_2026-27_PLAN.md), [PDR_FULL_MARKS_CHECKLIST.md](PDR_FULL_MARKS_CHECKLIST.md), and [season changes](../../wiki/regulations_2026-27_changes.md). Draft evidence and verification are in [pdr_draft_2026-11-14/](pdr_draft_2026-11-14/). The root instructions link the Drive source folder; consult the actual applicable source when a requirement needs verification. Do not treat an older rubric as current without checking.
- **Flight software:** [implementation/evidence report](../../wiki/software/flight_software.md), then relevant firmware, Pi or host sources under `code/`. The combined verification entry point is `code/tools/verify_flight.py`; use the project's documented Python environment and check its options before running.
- **Navigation, wind and numerical studies:** the task-specific report/source in the [study index](../../wiki/studies/README.md) or [mathematics index](../../wiki/mathematics/README.md), its inputs and retained results. Avoid reading every simulation study for a single subsystem change.
- **Temperature:** [TEMPERATURE_STATUS.md](TEMPERATURE_STATUS.md) and the relevant `sim/temperature/` source/results.

For a handoff, state objective, owned paths and revision, what changed, evidence paths and limitations, open issue, and next action. Update existing status/decisions or the affected maintained plan; keep detailed logs and raw data at their original paths. Distinguish host/cross-build and synthetic verification from target execution and flight evidence.

Verify selected local records exist in the receiving checkout or machine; Git tracking and ignore state must be checked rather than assumed. Drive is a source reference, not an automatic local sync. Recover missing context where possible and continue work that does not depend on the gap.
