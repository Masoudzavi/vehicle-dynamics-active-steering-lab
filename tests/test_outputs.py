import os
import re
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
TEXT = {".py", ".yaml", ".yml", ".md", ".toml", ".json", ".csv", ".svg", ".lock", ".txt", ""}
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
    assert offenders(tree(), re.compile(re.escape(pattern))) == []


def test_committed_results_are_reproducible(tmp_path):
    subprocess.run([sys.executable, str(ROOT / "scripts" / "run_p1.py"), "--out", str(tmp_path)], check=True)
    fresh = {p.relative_to(tmp_path): p for p in tmp_path.rglob("*") if p.is_file()}
    stored_root = ROOT / "results"
    stored = {p.relative_to(stored_root): p for p in stored_root.rglob("*") if p.is_file()}
    assert set(fresh) == set(stored)
    different = [str(k) for k in fresh if fresh[k].read_bytes() != stored[k].read_bytes()]
    assert different == []
