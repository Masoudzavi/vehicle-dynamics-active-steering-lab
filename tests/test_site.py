import json
import os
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
    if a is None or b is None:
        return a is b
    if isinstance(a, float) or isinstance(b, float):
        return abs(a - b) <= 1e-9 * max(abs(a), abs(b)) + 1e-10
    return a == b


def test_committed_site_data_is_what_python_produces(tmp_path):
    import export_site

    export_site.export(tmp_path)
    for name in ("site/data/model.json", "site/data/studies.json", "tests/fixtures/parity.json",
                 "site/data/research.json"):
        fresh, stored = (json.loads((root / name).read_text(encoding="utf-8")) for root in (tmp_path, ROOT))
        assert close(fresh, stored), name
    assert not close({"a": [1.0]}, {"a": [1.001]})
    copies = sorted(p.relative_to(tmp_path) for p in (tmp_path / "site" / "research").rglob("*") if p.is_file())
    assert copies == sorted(p.relative_to(ROOT) for p in (ROOT / "site" / "research").rglob("*") if p.is_file())
    for part in copies:
        assert (tmp_path / part).read_bytes() == (ROOT / part).read_bytes().replace(b"\r\n", b"\n"), part


def test_browser_core_matches_python():
    node = shutil.which("node")
    if not node:
        pytest.skip("UNAVAILABLE: node is not installed; this is not a pass")
    result = subprocess.run([node, "--test", "tests/js/parity.test.js"], cwd=ROOT, capture_output=True, text=True,
                            encoding="utf-8")
    assert result.returncode == 0, result.stdout + result.stderr


def test_pages_in_a_real_browser():
    node = shutil.which("node")
    if not node:
        pytest.skip("UNAVAILABLE: node is not installed; this is not a pass")
    result = subprocess.run([node, "--test", "tests/js/browser.test.js"], cwd=ROOT, capture_output=True, text=True,
                            encoding="utf-8")
    assert result.returncode == 0, result.stdout + result.stderr
    if "UNAVAILABLE" in result.stdout:
        assert not os.environ.get("CI"), "the hosted runners have a browser; a skip there is a failure"
        pytest.skip("UNAVAILABLE: no Chrome, Chromium or Edge found; this is not a pass")


def test_hero_is_current(tmp_path):
    sys.path.insert(0, str(ROOT / "scripts"))
    import hero

    hero.build(tmp_path, bitmaps=False)
    for stored in ("docs/assets/hero.svg", "site/assets/schematic.svg"):
        assert (tmp_path / stored).read_bytes() == (ROOT / stored).read_bytes(), stored


def test_pages_type_no_model_numbers():
    quantity = re.compile(r"\d\s*(?:°|g\b|m/s|km/h|kN|kg|rad)")
    for page in (ROOT / "site").glob("*.html"):
        assert quantity.findall(page.read_text(encoding="utf-8")) == [], page.name
    assert quantity.search("limits of 4° slip")


def test_every_navigation_target_and_script_exists():
    site = ROOT / "site"
    linked = re.findall(r'\["([a-z]+\.html)"', (site / "js" / "views" / "shell.js").read_text(encoding="utf-8"))
    assert sorted(linked) == sorted(page.name for page in site.glob("*.html"))
    for page in site.glob("*.html"):
        for source in re.findall(r'(?:src|href)="((?:js|css)/[^"]+)"', page.read_text(encoding="utf-8")):
            assert (site / source).is_file(), f"{page.name}: {source}"
    for module in (site / "js").rglob("*.js"):
        for source in re.findall(r'from "(\.[^"]+)"', module.read_text(encoding="utf-8")):
            assert (module.parent / source).is_file(), f"{module.name}: {source}"


def test_overview_is_the_front_page():
    assert "pages/overview.js" in (ROOT / "site" / "index.html").read_text(encoding="utf-8")


def test_lesson_examples_run():
    examples = sorted((ROOT / "site" / "examples").glob("*.py"))
    assert len(examples) == 12
    for example in examples:
        result = subprocess.run([sys.executable, str(example)], cwd=ROOT, capture_output=True, text=True)
        assert result.returncode == 0 and result.stdout.strip(), f"{example.name}: {result.stderr}"


def test_gallery_is_current(tmp_path):
    import gallery

    entries = gallery.build(tmp_path)
    stored = json.loads((ROOT / "site" / "data" / "gallery.json").read_text(encoding="utf-8"))
    assert entries == stored
    assert 12 <= len(entries) <= 16
    for entry in entries:
        for part in (f"site/gallery/{entry['key']}.svg", f"site/gallery/data/{entry['key']}.csv"):
            assert (ROOT / part).is_file(), part
        name = f"site/gallery/data/{entry['key']}.csv"
        fresh, kept = ([line.split(",") for line in (root / name).read_text(encoding="utf-8").splitlines()]
                       for root in (tmp_path, ROOT))
        assert len(fresh) == len(kept) and fresh[0] == kept[0], name
        for a, b in zip(fresh[1:], kept[1:]):
            for x, y in zip(a, b):
                try:
                    assert float(x or 0) == pytest.approx(float(y or 0), rel=1e-6, abs=1e-9), name
                except ValueError:
                    assert x == y, name


def test_site_needs_nothing_from_the_internet():
    remote = re.compile(r"""(?:\b(?:src|href)=["']|url\(["']?|\bfrom ["']|\bfetch\(["'`])(?:https?:)?//""")
    for path in (ROOT / "site").rglob("*"):
        if path.suffix in {".html", ".css", ".js", ".svg", ".json"}:
            # a canonical address is stated, never fetched
            text = re.sub(r'<link rel="canonical"[^>]*>', "", path.read_text(encoding="utf-8"))
            assert not remote.search(text), path.name
    assert remote.search('<script src="https://example.org/a.js">')
    for page in (ROOT / "site").glob("*.html"):
        assert 'src="js/file.js"' in page.read_text(encoding="utf-8"), page.name


def test_publication_metadata_agrees_with_the_sitemap():
    base = "https://masoudzavi.github.io/vehicle-dynamics-active-steering-lab/"
    listed = set(re.findall(r"<loc>(.*?)</loc>", (ROOT / "site" / "sitemap.xml").read_text(encoding="utf-8")))
    canonical, descriptions = set(), []
    for page in (ROOT / "site").glob("*.html"):
        text = page.read_text(encoding="utf-8")
        url = re.search(r'<link rel="canonical" href="([^"]+)">', text)[1]
        assert url == base + ("" if page.name == "index.html" else page.name)
        assert f'<meta property="og:url" content="{url}">' in text and f'content="{base}assets/social.png"' in text
        descriptions.append(re.search(r'<meta name="description" content="([^"]+)">', text)[1])
        canonical.add(url)
    assert canonical == listed and len(set(descriptions)) == len(descriptions)
    assert (ROOT / "site" / "assets" / "social.png").is_file()
    workflow = (ROOT / ".github" / "workflows" / "pages.yml").read_text(encoding="utf-8")
    assert "path: site" in workflow and "branches: [main]" in workflow
    assert base in (ROOT / "README.md").read_text(encoding="utf-8")
