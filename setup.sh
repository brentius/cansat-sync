#!/usr/bin/env bash
# One-time setup for a fresh CANSAT clone on macOS/Linux.
# Usage, from the repo root:  bash setup.sh
# Safe to re-run: it never overwrites existing skills or memory files.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"

# 1. Python 3.15 virtual environment with the pinned toolchain.
PY="$(command -v python3.15 || command -v python3)"
[ -x "$ROOT/.venv/bin/python" ] || "$PY" -m venv "$ROOT/.venv"
"$ROOT/.venv/bin/python" -m pip install --upgrade pip
"$ROOT/.venv/bin/python" -m pip install -r "$ROOT/requirements.txt"

# 2. Personal workflow skills referenced by AGENTS.md (sol-loop, full-stop).
for dest in "$HOME/.agents/skills" "$HOME/.claude/skills"; do
  mkdir -p "$dest"
  for s in "$ROOT"/BOTS/AGENTS/skills/*/; do
    name="$(basename "$s")"
    [ -e "$dest/$name" ] || cp -R "$s" "$dest/$name"
  done
done

# 3. Claude Code project memory (keyed by the clone's absolute path).
slug="$(printf '%s' "$ROOT" | sed 's/[^A-Za-z0-9]/-/g')"
mem="$HOME/.claude/projects/$slug/memory"
mkdir -p "$mem"
for f in "$ROOT"/BOTS/AGENTS/claude-memory/*.md; do
  [ -e "$mem/$(basename "$f")" ] || cp "$f" "$mem/"
done

# 4. Report external tools that pip cannot install.
echo; echo "External tools:"
for t in kicad-cli tectonic git pdftotext; do
  if command -v "$t" >/dev/null 2>&1; then echo "  [ok]      $t"; else echo "  [missing] $t"; fi
done
echo; echo "Done. Check the environment with:"
echo "  .venv/bin/python code/tools/verify_flight.py"
