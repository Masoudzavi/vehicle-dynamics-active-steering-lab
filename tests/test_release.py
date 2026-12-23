"""Release checks: links and anchors, the licence inventory, the git history and convergence with the step."""
import importlib.metadata
import json
import os
import re
import shutil
import subprocess

import numpy as np
import pytest

from vdlab import actuator, closed_loop, control_config, controllers, params
from vdlab.params import ROOT

LINK = re.compile(r"\]\(([^)\s]+)\)")


def slug(heading):
    return re.sub(r"[^\w\- ]", "", heading.strip().lower()).replace(" ", "-")


def broken_links(path):
    text = re.sub(r"```.*?```", "", path.read_text(encoding="utf-8"), flags=re.S)
    bad = []
    for target in LINK.findall(text):
        if re.match(r"[a-z]+:", target):
            continue
        file, _, anchor = target.partition("#")
        found = (path.parent / file).resolve() if file else path
        if not found.exists():
            bad.append(target)
        elif anchor and anchor not in {slug(h) for h in re.findall(r"^#+ (.+)$", found.read_text(encoding="utf-8"), re.M)}:
            bad.append(target)
    return bad


def test_markdown_links_and_anchors_resolve(tmp_path):
    documents = [p for p in ROOT.rglob("*.md") if not {".venv", ".git", ".pytest_cache"} & set(p.parts)]
    assert {str(p.relative_to(ROOT)): broken_links(p) for p in documents if broken_links(p)} == {}
    probe = tmp_path / "probe.md"
    probe.write_text("# One\n[a](missing.md) [b](#two) [c](#one)\n", encoding="utf-8")
    assert broken_links(probe) == ["missing.md", "#two"]


def test_site_links_and_anchors_resolve():
    site = ROOT / "site"
    research = (site / "js" / "pages" / "research.js").read_text(encoding="utf-8")
    keys = {e for e in re.findall(r'"key": ?"([a-z_]+)"', (site / "data" / "gallery.json").read_text(encoding="utf-8"))}
    # the hub's sections are listed in SECTIONS; each figure takes its gallery key as id
    sections = research.split("const SECTIONS = [")[1].split("];")[0]
    anchors = set(re.findall(r'\["([a-z]+)",', sections)) | keys
    assert "errata" in anchors and "no-such-section" not in anchors
    sources = [*site.glob("*.html"), *(site / "js").rglob("*.js")]
    checked = 0
    for path in sources:
        for page, anchor in re.findall(r'["\'`]([a-z]+\.html)(?:#([a-z0-9_\-]+))?["\'`]', path.read_text(encoding="utf-8")):
            assert (site / page).is_file(), f"{path.name}: {page}"
            if anchor and page == "research.html":
                assert anchor in anchors, f"{path.name}: {page}#{anchor}"
                checked += 1
    assert checked and keys


def pins():
    lines = (ROOT / "requirements.lock").read_text(encoding="utf-8").splitlines()
    return {(m[1].lower(), m[2]) for line in lines if (m := re.match(r"([A-Za-z0-9_.\-]+)==([^;\s]+)", line))}


def inventory():
    text = (ROOT / "THIRD_PARTY.md").read_text(encoding="utf-8")
    return {(name.lower(), version): licence.strip() for name, version, licence in
            re.findall(r"^\| ([A-Za-z0-9_.\-]+) \| ([0-9][^ |]*) \| ([^|]+) \|", text, re.M)}


def test_every_locked_package_has_a_licence():
    assert pins() == set(inventory()) and all(inventory().values())
    assert len(pins()) > 15


def test_inventory_lists_what_is_installed():
    for name, version in pins():
        try:
            installed = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            continue  # locked for another platform or Python
        other = {v for n, v in pins() if n == name}
        assert installed in other, f"{name}: installed {installed}, locked {sorted(other)}"


def test_no_student_id_in_history():
    pattern = os.environ.get("STUDENT_ID_PATTERN")
    if not pattern or not shutil.which("git") or not (ROOT / ".git").exists():
        pytest.skip("UNAVAILABLE: needs STUDENT_ID_PATTERN and the git history; this is not a pass")
    git = ["git", "-C", str(ROOT)]
    shallow = subprocess.run([*git, "rev-parse", "--is-shallow-repository"], capture_output=True, text=True, check=True)
    assert shallow.stdout.strip() == "false", "a shallow clone cannot be scanned"
    history = subprocess.run([*git, "log", "--all", "-p", "--format=%an %ae %B"], capture_output=True, check=True).stdout
    assert history and pattern.encode() not in history
    assert b"Initial" in history or len(history) > 10_000  # the log really was read


def test_sampled_loop_converges_to_the_continuous_one_as_the_step_shrinks():
    cfg, settings = params.load(), control_config.load()
    controller = controllers.suite(controllers.design(cfg, settings))["observer_integral"]
    errors = []
    for dt in (0.004, 0.002, 0.001):
        step = {**settings, "dt": dt}
        smooth = closed_loop.run_linear(cfg, controller, step)["r_radps"]
        sampled = actuator.run_sampled(cfg, controller, step)["r_radps"]
        errors.append(float(np.abs(sampled - smooth).max()))
    ratios = [a / b for a, b in zip(errors, errors[1:])]
    assert errors[-1] > 0 and all(1.7 < r < 2.3 for r in ratios), (errors, ratios)  # first order in the step


def test_readme_findings_are_the_computed_ones():
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    section = readme.split("## What the model shows")[1].split("\n## ")[0]
    quoted = re.findall(r"^- (.+)$", section, re.M)
    computed = {e["finding"] for e in json.loads((ROOT / "site" / "data" / "gallery.json").read_text(encoding="utf-8"))}
    assert len(quoted) >= 3 and set(quoted) <= computed, set(quoted) - computed


def test_results_name_the_source_that_made_them():
    import sys

    sys.path.insert(0, str(ROOT / "scripts"))
    import run

    stored = json.loads((ROOT / "results" / "environment.json").read_text(encoding="utf-8"))
    assert stored["source_sha256"] == run.source_sha256(), "results/ is older than the code: run scripts/run.py"


def test_one_version_everywhere():
    version = re.search(r'^version = "(.+)"', (ROOT / "pyproject.toml").read_text(encoding="utf-8"), re.M)[1]
    assert f"\nversion: {version}\n" in (ROOT / "CITATION.cff").read_text(encoding="utf-8")
