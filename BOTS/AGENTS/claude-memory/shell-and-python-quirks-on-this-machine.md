---
name: shell-and-python-quirks-on-this-machine
description: "Bash-tool heredoc and blocked-utility quirks on this PC, and the only usable Python for CANSAT simulations"
metadata:
  node_type: memory
  type: reference
  originSessionId: 42eada0c-e445-4d8b-9bb9-8f248c27c574
  modified: 2026-10-13T21:51:28.530Z
---

Quirks hit on this Windows PC (2026-10-08/09) that cost time to rediscover:

- The Bash tool cannot run `find` or `sort` (permission denied). Use Glob/Grep, or PowerShell `Get-ChildItem`.
- A Bash heredoc (`<<'EOF'`) whose body contains an odd number of single quotes fails with "unexpected EOF while looking for matching `'`". For any multi-line Python patch, write the script to the scratchpad with the Write tool and run the file.
- A `cd` inside a Bash command persists and changes the session's working directory; use absolute paths or `cd` back.
- The only Python is KiCad's (see [[kicad-tooling-on-this-machine]]): NumPy and Pillow, no SciPy, matplotlib or pytest. Tests are `unittest`. Charts for CANSAT come from `sim/nav/plotting.py` (Pillow).
- PowerShell 5.1 wraps native stderr lines as errors, so `python file.py 2>&1 | ForEach-Object { "$_" }` is the readable way to capture unittest output.
- Do not edit a script while its `multiprocessing` run is still going: Windows spawns fresh workers that re-import the file from disk, so a later `Pool` in the same run picks up the edit. Queue the patch and apply it when the run ends.
- To watch a long run without polling, use the Monitor tool on its log (`tail -f log | grep -E --line-buffered "<result marker>|Traceback|Error"`); foreground `sleep` is blocked.
- `python -m unittest discover -s code/tests` prints long sensitivity tables from `test_firstfix.py`; pipe through `grep -E "^(Ran|OK|FAILED)"` to see the verdict.
- The laptop throttles under load: the same simulation batch took 52 s alone and 538 s with five other jobs running. Budget CPU when running helpers in parallel.
- Before launching a long Monte Carlo, check the power state (`Get-CimInstance Win32_Battery`; BatteryStatus 1 is discharging, 2 is on mains). On 2026-10-11 the user unplugged mid-session: everything ran about twice as slow, and an hour-long 6-worker run would have used most of the remaining charge, so I ran a short confirmation set instead and left the full rerun for mains power.
- PDFs (found 2026-10-13): the Read tool cannot render PDF pages here (no `pdftoppm`), and KiCad's Python has no PDF library. `pdftotext` is on PATH from Git (`...\Git\mingw64\bin`, xpdf 4.06: `-layout` and `-raw` work, there is no `-bbox`). On LaTeX PDFs it drops Greek letters and maths symbols, so read equations from the `.tex` source and use the extracted text only for words and numbers. The built-in browser opens a local PDF as a static snapshot that page tools cannot screenshot.
- To stop my own background job use TaskStop with its task id (load it with ToolSearch). `taskkill /IM python.exe` is refused by the permission classifier as too broad.
