# Setting up a new development machine

The repo carries everything needed to resume work: source, KiCad projects, wiki, the PDR sources, and the planning records in `BOTS/PLANS/`. Generated simulation output, firmware builds and caches are not tracked. You regenerate them.

## 1. Install the external tools

| Tool | Needed for | Notes |
| --- | --- | --- |
| Git | everything | On Windows, Git for Windows also provides `pdftotext` and Git Bash |
| Python 3.12 | code, sims, tests | `py -3.12` on Windows; the setup script makes a `.venv` |
| KiCad 10 | `pcb/` | Not on PATH by default. A per-user install puts it at `%LOCALAPPDATA%\Programs\KiCad\10.0\bin\` |
| Tectonic | building the PDR PDF from `output/pdf/pdr/*.tex` | Optional |
| Claude Code | agent workflow | The project plugin (superpowers) is enabled from `.claude/settings.json` on first run |

## 2. Clone and bootstrap

```powershell
git clone https://github.com/brentius/cansat-sync.git cansat
cd cansat
powershell -ExecutionPolicy Bypass -File setup.ps1     # Windows
# bash setup.sh                                        # macOS / Linux
```

The setup script:

1. creates `.venv` and installs `requirements.txt`, which pins **ziglang 0.16.0** because the firmware link requires exactly that version;
2. installs the `sol-loop` and `full-stop` workflow skills from `BOTS/AGENTS/skills/` into `~/.agents/skills` and `~/.claude/skills`;
3. seeds Claude Code's project memory from `BOTS/AGENTS/claude-memory/`;
4. reports whether KiCad, Tectonic and pdftotext are installed.

It never overwrites existing skills or memory files.

## 3. Verify

```powershell
.venv\Scripts\python.exe code\tools\verify_flight.py          # full gate: C tests, target link, SITL, Python suite
.venv\Scripts\python.exe code\tools\verify_flight.py --python-only
```

## 4. Pick up where you left off

Read [`BOTS/PLANS/README.md`](BOTS/PLANS/README.md), then the newest section of [`BOTS/PLANS/STATUS.md`](BOTS/PLANS/STATUS.md).

## What is not in the repo

- `sim/nav/generated/` (about 1.8 GB of Monte Carlo output). Re-run the `sim/nav/run_*.py` scripts to regenerate it.
- `code/firmware/stm32/build/` (build outputs and verification logs). `verify_flight.py` recreates it.
- KiCad local history (`.history/`, `*.kicad_prl`) and the `tmp/` scratch folder.
- The canopy CFD and MATLAB swing simulations cited in the PDR. These were always on another machine.
- Claude memories under `BOTS/AGENTS/claude-memory/` that describe the old laptop: KiCad path, shell quirks and the mission-control mod. Check them against the new machine and edit them as needed.
