import json
import math
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
TEXT = {".py", ".yaml", ".yml", ".md", ".toml", ".json", ".csv", ".svg", ".lock", ".txt", ".js", ".html", ".css", ""}
LOCAL_PATH = re.compile(r"[A-Za-z]:[\\/]+(?:Users|dev)[\\/]|/(?:home|Users)/\w+/")
FORBIDDEN_SUFFIXES = {".mlx", ".m", ".docx", ".pdf", ".emf"}


def tree():
    skip = {".git", ".venv", "__pycache__", ".pytest_cache"}
    return [p for p in ROOT.rglob("*") if p.is_file() and not skip & set(p.relative_to(ROOT).parts)
            and not any(part.endswith(".egg-info") for part in p.parts)]


def offenders(files, pattern):
    return [str(p.relative_to(ROOT)) for p in files
            if p.suffix in TEXT and pattern.search(p.read_text(encoding="utf-8", errors="ignore"))]


def test_no_private_source_files():
    assert [p.name for p in tree() if p.suffix.lower() in FORBIDDEN_SUFFIXES] == []


def test_no_local_paths():
    assert offenders(tree(), LOCAL_PATH) == []
    assert LOCAL_PATH.search("C:" + "\\Users\\someone\\file")  # the scanner can find one


def test_no_student_id():
    pattern = os.environ.get("STUDENT_ID_PATTERN")
    if not pattern:
        pytest.skip("UNAVAILABLE: STUDENT_ID_PATTERN is not set; this is not a pass")
    # decide first and mask, so a failing report cannot print the identifier
    found = [name.replace(pattern, "<identifier>") for name in offenders(tree(), re.compile(re.escape(pattern)))]
    found += ["<a filename>" for path in tree() if pattern in str(path.relative_to(ROOT))]
    del pattern
    assert not found, found


def environment(folder):
    info = json.loads((folder / "environment.json").read_text(encoding="utf-8"))
    return {k: v for k, v in info.items() if "sha" not in k}


def numbers(path):
    """Cells of a CSV, or leaves of a JSON document, in order."""
    if path.suffix == ".csv":
        return [cell for line in path.read_text(encoding="utf-8").splitlines() for cell in line.split(",")]

    def leaves(node):
        if isinstance(node, dict):
            return [x for key in sorted(node) for x in [key, *leaves(node[key])]]
        if isinstance(node, list):
            return [x for item in node for x in leaves(item)]
        return [node]

    return leaves(json.loads(path.read_text(encoding="utf-8")))


def close(a, b):
    try:
        x, y = float(a), float(b)
    except (TypeError, ValueError):
        return a == b
    return math.isclose(x, y, rel_tol=1e-6, abs_tol=1e-7) or (math.isnan(x) and math.isnan(y))


def test_committed_results_are_reproducible(tmp_path):
    """Byte for byte in the environment that produced them; numerically (no figures) elsewhere."""
    subprocess.run([sys.executable, str(ROOT / "scripts" / "run.py"), "--out", str(tmp_path)], check=True)
    fresh = {p.relative_to(tmp_path): p for p in tmp_path.rglob("*") if p.is_file()}
    stored_root = ROOT / "results"
    stored = {p.relative_to(stored_root): p for p in stored_root.rglob("*") if p.is_file()}
    assert set(fresh) == set(stored)
    if environment(tmp_path) == environment(stored_root):
        assert [str(k) for k in fresh if fresh[k].read_bytes() != stored[k].read_bytes()] == []
        return
    different = []
    for key in fresh:
        if key.suffix not in (".csv", ".json") or key.name == "environment.json":
            continue
        a, b = numbers(fresh[key]), numbers(stored[key])
        if len(a) != len(b) or not all(close(x, y) for x, y in zip(a, b)):
            different.append(str(key))
    assert different == []


def test_numeric_comparison_can_fail():
    assert close("1.0", 1.0000000001) and not close(1.0, 1.001) and not close("valid", "unstable")
