#!/usr/bin/env python3
"""Enforce the engine-import boundary.

vespa_sim/runtime.py is the only module allowed to import from the simulation engine's
Python package. Everything else imports from it. This check keeps that true as the codebase
grows, so a future contributor adding `from gz.msgs10...` to a new file gets a failure here
rather than quietly re-smearing the dependency across the project.

    python3 sim_core/scripts/check_no_engine_imports.py

Exit 0 = boundary intact. Exit 1 = violations, listed with file:line.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
ADAPTER = REPO_ROOT / "sim_core" / "vespa_sim" / "runtime.py"
ENGINE_IMPORT = re.compile(r"^\s*(?:from|import)\s+gz[\w.]*", re.MULTILINE)

# The vendored upstream reference tree is not our source; it is excluded from the repo.
SKIP_PARTS = {"gz-sim-main", "__pycache__", ".venv", "venv", "build"}


def main() -> int:
    violations: list[str] = []
    checked = 0
    for path in sorted(REPO_ROOT.rglob("*.py")):
        if SKIP_PARTS & set(path.parts) or path.resolve() == ADAPTER.resolve():
            continue
        checked += 1
        text = path.read_text(encoding="utf-8", errors="replace")
        for m in ENGINE_IMPORT.finditer(text):
            line_no = text[: m.start()].count("\n") + 1
            rel = path.relative_to(REPO_ROOT)
            violations.append(f"{rel}:{line_no}: {m.group(0).strip()}")

    print(f"checked {checked} file(s); adapter is {ADAPTER.relative_to(REPO_ROOT)}")
    if violations:
        print(f"\nFAIL: {len(violations)} direct engine import(s) outside the adapter:")
        for v in violations:
            print(f"  {v}")
        print("\nImport from vespa_sim.runtime instead, adding the symbol to its __all__ if new.")
        return 1
    print("PASS: no direct engine imports outside the adapter.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
