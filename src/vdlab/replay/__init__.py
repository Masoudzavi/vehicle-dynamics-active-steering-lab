"""Replay of the four original MATLAB scripts, defects included and labelled.

Each module has run(cfg) -> {"datasets": {name: {column: array}}, "printed": {gate_id: value},
"notes": [...]}. This is a Python replay, not evidence of MATLAB parity.
"""
from . import s1_dynamics, s2_integral, s3_estimation, s4_observer

SCRIPTS = {"s1": s1_dynamics, "s2": s2_integral, "s3": s3_estimation, "s4": s4_observer}
