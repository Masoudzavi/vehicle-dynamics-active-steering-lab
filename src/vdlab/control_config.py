"""P2 settings from configs/control.yaml."""
from __future__ import annotations

from pathlib import Path

import yaml

from .params import CONFIG, SOURCES


def load(path: Path = CONFIG / "control.yaml") -> dict:
    raw = yaml.safe_load(Path(path).read_text(encoding="utf-8"))

    def value(name, entry):
        if "value" not in entry:
            return {key: value(f"{name}.{key}", item) for key, item in entry.items()}
        if "unit" not in entry or entry.get("source") not in SOURCES:
            raise ValueError(f"setting {name!r} needs a unit and a known source")
        return entry["value"]

    return {name: value(name, entry) for name, entry in raw.items()}
