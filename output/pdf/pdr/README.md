# Preliminary PDR - 14 November 2026

`cansat_pdr_preliminary.tex` is the editable source; the compiled PDF is delivered one directory above as `cansat_pdr_preliminary.pdf`.

The report follows the six headings in the 2 November Drive PDR guidance. It is an internal preliminary draft, not a declaration of physical compliance or a submission-ready student report. Proposed role allocations, dates, support and outreach must be confirmed. The Team Leader must check whether a separate mandatory template or updated rubric has been issued.

Build with Tectonic 0.17.0:

```powershell
tectonic --keep-logs --keep-intermediates --outdir output/pdf output/pdf/pdr/cansat_pdr_preliminary.tex
```

Source files and build/visual verification are recorded in `BOTS/PLANS/pdr_draft_2026-11-14/`. The report cites local project paths rather than implying that uncommitted files are contained in HEAD. Source baseline: `702439e456775dc6e8673f02be7a0e1375dcf61a` plus the existing local working tree.

No engineering software, source measurements or retained simulation outputs were changed or regenerated. The LaTeX diagrams are new conceptual illustrations, explicitly not as-built drawings. Earlier AI assistance still requires a complete historical attribution audit by the team.
