"""Configuration loading. No physical number is typed in the code."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "configs"
SOURCES = {"course", "derived", "assumption"}


@dataclass(frozen=True)
class Vehicle:
    m: float
    J: float
    cf: float
    cr: float
    lf: float
    lr: float

    @property
    def L(self) -> float:
        return self.lf + self.lr


@dataclass(frozen=True)
class Config:
    vehicle: Vehicle
    v: float
    mu: float
    k_yaw: float
    envelope: dict
    gramian: dict


def _values(section: dict) -> dict:
    for name, entry in section.items():
        if not {"value", "unit", "source"} <= set(entry) or entry["source"] not in SOURCES:
            raise ValueError(f"parameter {name!r} needs value, unit and a known source")
    return {name: float(entry["value"]) for name, entry in section.items()}


def load(path: Path = CONFIG / "vehicle.yaml") -> Config:
    raw = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    nominal = _values(raw["nominal"])
    return Config(Vehicle(**_values(raw["vehicle"])), nominal["v"], nominal["mu"],
                  _values(raw["yaw_damping"])["k"], _values(raw["envelope"]), _values(raw["gramian_scaling"]))
