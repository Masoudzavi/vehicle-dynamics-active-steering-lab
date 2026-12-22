import json
import re
import shutil
import subprocess
import sys

import matplotlib
import pytest

from vdlab.params import ROOT

sys.path.insert(0, str(ROOT / "scripts"))


def close(a, b):
    if isinstance(a, dict):
        return a.keys() == b.keys() and all(close(a[k], b[k]) for k in a)
    if isinstance(a, list):
        return len(a) == len(b) and all(close(x, y) for x, y in zip(a, b))
    if isinstance(a, float) or isinstance(b, float):
        return abs(a - b) <= 1e-9 * max(abs(a), abs(b)) + 1e-10
    return a == b


def test_committed_site_data_is_what_python_produces(tmp_path):
    import export_site

    export_site.export(tmp_path)
    for name in ("site/data/model.json", "tests/fixtures/parity.json"):
        fresh, stored = (json.loads((root / name).read_text(encoding="utf-8")) for root in (tmp_path, ROOT))
        assert close(fresh, stored), name
    assert not close({"a": [1.0]}, {"a": [1.001]})


def test_browser_core_matches_python():
    node = shutil.which("node")
    if not node:
        pytest.skip("UNAVAILABLE: node is not installed; this is not a pass")
    result = subprocess.run([node, "--test", "tests/js/parity.test.js"], cwd=ROOT, capture_output=True, text=True,
                            encoding="utf-8")
    assert result.returncode == 0, result.stdout + result.stderr


def test_hero_is_current(tmp_path):
    stored = ROOT / "docs" / "assets" / "hero.svg"
    recorded = json.loads((ROOT / "results" / "environment.json").read_text(encoding="utf-8"))
    if recorded["matplotlib"] != matplotlib.__version__:
        pytest.skip("UNAVAILABLE: a different matplotlib draws different paths; this is not a pass")
    import hero

    hero.build(tmp_path / "hero.svg")
    assert (tmp_path / "hero.svg").read_bytes() == stored.read_bytes()


def test_pages_type_no_model_numbers():
    quantity = re.compile(r"\d\s*(?:°|g\b|m/s|km/h|kN|kg|rad)")
    for page in (ROOT / "site").glob("*.html"):
        assert quantity.findall(page.read_text(encoding="utf-8")) == [], page.name
    assert quantity.search("limits of 4° slip")
