# One-time setup for a fresh CANSAT clone on Windows (PowerShell 5.1+).
# Usage, from the repo root:  powershell -ExecutionPolicy Bypass -File setup.ps1
# Safe to re-run: it never overwrites existing skills or memory files.
$ErrorActionPreference = 'Stop'
$Root = $PSScriptRoot

# 1. Python 3.15 virtual environment with the pinned toolchain.
if (-not (Test-Path "$Root\.venv\Scripts\python.exe")) {
    $py = Get-Command py -ErrorAction SilentlyContinue
    if ($py) { & py -3.15 -m venv "$Root\.venv" } else { & python -m venv "$Root\.venv" }
}
& "$Root\.venv\Scripts\python.exe" -m pip install --upgrade pip
& "$Root\.venv\Scripts\python.exe" -m pip install -r "$Root\requirements.txt"

# 2. Personal workflow skills referenced by AGENTS.md (sol-loop, full-stop).
foreach ($dest in "$HOME\.agents\skills", "$HOME\.claude\skills") {
    New-Item -ItemType Directory -Force $dest | Out-Null
    Get-ChildItem "$Root\BOTS\AGENTS\skills" -Directory | ForEach-Object {
        if (-not (Test-Path "$dest\$($_.Name)")) { Copy-Item $_.FullName "$dest\$($_.Name)" -Recurse }
    }
}

# 3. Claude Code project memory (keyed by the clone's absolute path).
$slug = ($Root -replace '[^A-Za-z0-9]', '-')
$mem = "$HOME\.claude\projects\$slug\memory"
New-Item -ItemType Directory -Force $mem | Out-Null
Get-ChildItem "$Root\BOTS\AGENTS\claude-memory\*.md" | ForEach-Object {
    if (-not (Test-Path "$mem\$($_.Name)")) { Copy-Item $_.FullName $mem }
}

# 4. Report external tools that pip cannot install.
Write-Host "`nExternal tools:"
$kicad = @("$env:LOCALAPPDATA\Programs\KiCad\10.0\bin\kicad-cli.exe",
           "$env:ProgramFiles\KiCad\10.0\bin\kicad-cli.exe") | Where-Object { Test-Path $_ } | Select-Object -First 1
foreach ($t in @(@('KiCad 10 (kicad-cli)', $kicad), @('Tectonic (PDR LaTeX)', (Get-Command tectonic -ErrorAction SilentlyContinue)),
                 @('git', (Get-Command git -ErrorAction SilentlyContinue)), @('pdftotext', (Get-Command pdftotext -ErrorAction SilentlyContinue)))) {
    if ($t[1]) { Write-Host "  [ok]      $($t[0])" } else { Write-Host "  [missing] $($t[0])" }
}
Write-Host "`nDone. Check the environment with:"
Write-Host "  .venv\Scripts\python.exe code\tools\verify_flight.py"
