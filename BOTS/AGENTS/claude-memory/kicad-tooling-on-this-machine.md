---
name: kicad-tooling-on-this-machine
description: Where KiCad 10 lives on this PC and how to script/verify the CANSAT boards headlessly
metadata:
  node_type: memory
  type: reference
  originSessionId: 5686d72d-de3d-405e-b668-dc35733f9209
  modified: 2026-10-05T22:42:05.914Z
---

KiCad 10.0.6 is installed per-user at `C:\Users\b_yee23\AppData\Local\Programs\KiCad\10.0\bin\` (not in Program Files, not on PATH).

- `python.exe` there has `pcbnew`, PIL and numpy. There is no system Python (the `python` alias is the Microsoft Store stub).
- `kicad-cli.exe pcb drc --schematic-parity --severity-all --format json` and `kicad-cli.exe pcb render --side top` both work headlessly.
- No KiCad 3D model library is installed, so renders show pads and silkscreen only.
- The project's board setup enforces a 0.8 mm minimum silkscreen text height.

Calling `pcbnew.SaveBoard` also rewrites the `.kicad_pro` next to the output, so edit a scratch copy of the project and copy only the `.kicad_pcb` back. Check KiCad is closed and back the board up under `pcb/cansat_control/review_backups/<task>/before.kicad_pcb` first.
