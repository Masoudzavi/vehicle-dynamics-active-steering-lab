"""Compare replayed numbers with the printed historical values."""
from __future__ import annotations

from pathlib import Path

import yaml

from .params import CONFIG


def load(path: Path = CONFIG / "replay_gates.yaml") -> list[dict]:
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))["gates"]


def evaluate(printed: dict, gates: list[dict]) -> list[dict]:
    rows = []
    for gate in gates:
        value = printed.get(gate["id"])
        if value is None:
            verdict = "missing"
        elif abs(value - gate["saved"]) <= 0.5 * 10 ** -gate["places"] + 1e-12:
            verdict = "match"
        elif abs(value - gate["saved"]) <= gate.get("grid_tolerance", 0.0):
            verdict = "grid_difference"
        else:
            verdict = "mismatch"
        rows.append({**gate, "replay": None if value is None else float(value), "verdict": verdict})
    return rows


def counts(rows: list[dict]) -> dict:
    out = {key: 0 for key in ("match", "grid_difference", "mismatch", "missing")}
    for row in rows:
        out[row["verdict"]] += 1
    return out
