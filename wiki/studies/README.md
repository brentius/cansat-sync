# Navigation and wind studies

These are candidate algorithms and retained synthetic experiments, not measured flight performance. Each report states its inputs, run scope and limits; results from different configurations are not a combined system qualification.

Follow the processing chain in this order:

| Stage | Report | Inputs and supporting evidence |
| --- | --- | --- |
| Acquire a first fix | [Acquisition with unknown heading](acquisition_first_fix.md) | Procedural terrain and simulated images; launch-site imagery still needed |
| Track landmarks | [Fine landmark tracking](fine_landmark_tracking.md) | Rendered-image corrections, ambiguity rejection and capture limits |
| Estimate navigation | [Closed-loop navigation](navigation_closed_loop_simulation.md) | [Navigation parameter sources](navigation_parameter_sources.md); Monte Carlo, image-loop and canopy studies |
| Retrieve winds and predict landing | [End-to-end wind study](wind_retrieval_end_to_end.md) | [Wind parameter sources](wind_science_parameter_sources.md); canopy behaviour and identifiability limits |

Code, runners and retained outputs stay under [`sim/`](../../sim/README.md) and `code/cansat/`. Nothing was rerun for the documentation reorganisation. Use the [software report](../software/flight_software.md) for integrated application evidence and [mathematics](../mathematics/README.md) for derivations and audits.

[All documentation](../README.md)
