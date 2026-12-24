"""Privacy checks over everything a remote can reach: branches, tags, remote refs and HEAD, with their commit
metadata, filenames and file objects, plus the working tree about to be committed.

A failure names the kind of finding and where it is, never the matched text. Local backup refs
(refs/original) are not scanned because they are never pushed."""
import os
import re
import shutil
import subprocess

import pytest
from test_outputs import LOCAL_PATH, ROOT, tree

REFS = ["--branches", "--remotes", "--tags", "HEAD"]
FORBIDDEN = {".m", ".mlx", ".mat", ".slx", ".doc", ".docx", ".pdf", ".ppt", ".pptx", ".xlsx", ".emf", ".zip", ".7z",
             ".env", ".pem", ".key"}
# only noreply and reserved example addresses belong in this repository
EMAIL = re.compile(rb"[A-Za-z0-9._%+-]+@([A-Za-z0-9-]+(?:\.[A-Za-z0-9-]+)*\.[A-Za-z]{2,})")
ALLOWED_DOMAIN = re.compile(rb"(^|\.)(noreply\.github\.com|invalid|example|example\.com|test)$")
PATTERNS = {
    "access token": re.compile(rb"\b(gh[pousr]_[A-Za-z0-9]{36}|github_pat_[A-Za-z0-9_]{40,}|sk-[A-Za-z0-9_-]{32,}"
                               rb"|AKIA[0-9A-Z]{16}|AIza[0-9A-Za-z_-]{35}|xox[baprs]-[0-9A-Za-z-]{20,})"),
    "private key": re.compile(rb"-----BEGIN [A-Z ]*PRIVATE KEY-----"),
    "recovery code": re.compile(rb"(?m)^[0-9a-f]{5}-[0-9a-f]{5}\r?$"),
    "local path": re.compile(LOCAL_PATH.pattern.encode()),
}


def findings(data, extra=None):
    """Kinds of private material in a file or a commit record."""
    found = {kind for kind, pattern in PATTERNS.items() if pattern.search(data)}
    if any(not ALLOWED_DOMAIN.search(domain) for domain in EMAIL.findall(data)):
        found.add("email address")
    if extra and extra in data:
        found.add("student identifier")
    return found


def git(*arguments, stdin=None):
    return subprocess.run(["git", "-C", str(ROOT), *arguments], input=stdin, capture_output=True, check=True).stdout


def objects():
    """(label, bytes) of every commit, tag and blob reachable from the scanned refs."""
    names = {}
    for line in git("rev-list", "--objects", *REFS).decode("utf-8", "replace").splitlines():
        sha, _, path = line.partition(" ")
        names[sha] = path
    stream = git("cat-file", "--batch", stdin="".join(f"{sha}\n" for sha in names).encode())
    at = 0
    while at < len(stream):
        end = stream.index(b"\n", at)
        sha, kind, size = stream[at:end].decode().split()
        body = stream[end + 1:end + 1 + int(size)]
        at = end + 2 + int(size)
        if kind != "tree":
            yield f"{kind} {sha[:10]} {names.get(sha, '')}".strip(), body


@pytest.fixture(scope="module")
def history():
    if not shutil.which("git") or not (ROOT / ".git").exists():
        pytest.skip("UNAVAILABLE: needs the git history; this is not a pass")
    assert git("rev-parse", "--is-shallow-repository").strip() == b"false", "a shallow clone cannot be scanned"
    found = list(objects())
    assert any(label.startswith("commit") for label, _ in found) and len(found) > 100  # the history really was read
    return found


def test_the_scanner_can_find_each_kind():
    probes = {"access token": "ghp_" + "a" * 36, "private key": "-----BEGIN " + "PRIVATE KEY-----",
              "recovery code": "0a1b2" + "-3c4d5", "local path": "C:" + "\\Users\\someone\\file",
              "email address": "someone" + "@" + "mail.com"}
    for kind, text in probes.items():
        assert findings(text.encode()) == {kind}
    assert findings(b"id 12ab", extra=b"12ab") == {"student identifier"}
    assert findings(b"1234+name@users.noreply.github.com") == set()


def test_history_holds_no_private_material(history):
    found = [f"{kind}: {label}" for label, body in history for kind in findings(body)]
    assert not found, found


def test_history_never_held_a_forbidden_file(history):
    paths = git("log", *REFS, "-m", "--name-only", "--format=").decode("utf-8", "replace").split("\n")
    found = sorted({p for p in paths if p and ("." + p.rsplit(".", 1)[-1].lower()) in FORBIDDEN})
    assert paths and not found, found


def test_working_tree_holds_no_private_material():
    found = [f"{kind}: {path.relative_to(ROOT)}" for path in tree() for kind in findings(path.read_bytes())]
    assert not found, found


def test_no_student_id_in_history_or_filenames(history):
    pattern = os.environ.get("STUDENT_ID_PATTERN")
    if not pattern:
        pytest.skip("UNAVAILABLE: STUDENT_ID_PATTERN is not set; this is not a pass")
    # a padded or truncated secret would match nothing and pass for the wrong reason
    well_formed = pattern == pattern.strip() and len(pattern) >= 5
    needle = pattern.encode()
    names = git("log", *REFS, "-m", "--name-only", "--format=")
    names += git("for-each-ref", "--format=%(refname)", "refs/heads", "refs/remotes", "refs/tags")
    where = [label.split()[1] for label, body in history if needle in body]
    in_names = needle in names
    del needle, pattern  # nothing below may carry the value into a report
    assert well_formed, "STUDENT_ID_PATTERN is padded or too short"
    assert not where, f"the identifier is in the objects {where}"
    assert not in_names, "the identifier is in a file or branch name"
