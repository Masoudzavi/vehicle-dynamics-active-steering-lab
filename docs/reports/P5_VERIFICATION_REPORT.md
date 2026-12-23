# P5 verification report

Version 1.0.0, not tagged, not published. This report was written at the P5 revision, whose commit
identifiers changed when the author email was rewritten; the status lines below were updated afterwards.

## Test run

At the P5 revision, 122 tests passed with none skipped, both in the working copy (Windows, Python 3.12.10,
Node 26.15.0) and in a fresh clone following the quick start.

Hosted CI (GitHub Actions, private repository) at revision `630020b`:

| Where | Passed | Skipped | Failed |
| --- | ---: | ---: | ---: |
| Ubuntu, Python 3.11 | 122 | 2 | 0 |
| Ubuntu, Python 3.12 | 122 | 2 | 0 |
| Windows, Python 3.11 | 122 | 2 | 0 |
| Windows, Python 3.12 | 122 | 2 | 0 |

Both skips are the private-identifier scans, which ran without their pattern. Later revisions have not run in
CI; see the [release candidate report](FINAL_RELEASE_CANDIDATE_REPORT.md).

The student-identifier scans of the tree and of the git history ran with the pattern set. Running
`scripts/run.py` in the fresh clone changed no tracked file. `results/environment.json` records the
interpreter, library versions, configuration hashes and a hash of the producing source.

The browser sweep is one of the pytest tests and holds six checks of its own: a negative control showing that
the audit detects injected faults; overflow, contrast, names, 44 px targets, headings, images and errors on
21 views at 390, 768 and 1440 px in both themes; every slider and choice at its limits; keyboard focus and
slider keys; reduced motion. It is automated checking, not an accessibility certification.

## Requirements matrix

| P5 requirement | Status | Evidence or gap |
| --- | --- | --- |
| Identities and negative cases | Met | `tests/test_model.py`, `test_properties.py`, `test_control.py` |
| Plant forces, transfer zeros, singular speed | Met | `test_model.py`, `test_properties.py`, `test_findings.py` |
| Pole placement, Riccati residual | Met | `test_control.py`, `test_estimation.py` |
| No leakage of the unknown moment, sample alignment, fair noise | Met | `test_control.py`, `test_estimation.py`, `test_replay.py` |
| Integration and step-size convergence | Met | `test_model.py`, `test_release.py` |
| Actuator consistency | Met | `test_control.py`, `test_validation.py` |
| Generated artifacts current | Met | `test_outputs.py`, `test_site.py` |
| Private sources excluded, identifier absent | Met | `test_outputs.py`, `test_privacy.py`; not yet run in CI with the pattern |
| Licence inventory | Met | `THIRD_PARTY.md` against `requirements.lock`; licences as each package declares them |
| Links and anchors | Met | `test_release.py` (local links only; outside links are not fetched) |
| Python 3.11 and 3.12, Windows and Ubuntu | Met at `630020b` | Table above |
| Pinned locks, Node and browser | **Partly** | Python and Node pinned. The browser is whatever the machine or runner has |
| Numerical and interaction CI | Met at `630020b` | `.github/workflows/ci.yml` |
| Light and dark render sweep, keyboard, reduced motion, limits | Met | `tests/js/browser.test.js` |
| Clean-revision generation, quick start | Met | See the test run above |
| README opening, findings, provenance, limitations | Met | The owner supplied the first-person account |
| Version 1.0.0, `CITATION.cff` | Met | No release date or repository address yet |
| Canonical links, Open Graph, sitemap | Prepared, not active | `docs/publication/`, `site/sitemap.xml` |
| Independent review | Done for `630020b` | Numerical results reproduced; its findings are addressed in the release candidate |
| Owner approval before merge, public visibility, tag, Pages, profile | **Pending** | |

## Other remaining limitations

- Run export (JSON and CSV) covers five labs; Handling & Stability has none.
- The gallery has SVG figures and CSV data, dark theme only (owner's choice). There are no PNG copies.
- Not tried: screen readers, Firefox, Safari, physical phones.
- No MATLAB: the historical replay is compared with values saved in the original files (52 match, 5 differ
  because of the sampling grid).
- On another platform the committed results are compared numerically, not byte for byte.
- Lab items deferred to version 1.1: equations in the Drive Lab, commanded against applied angle in the Control
  Studio, covariance view, the historical wrong-sign case as its own view, noise and sensitivity curves, a
  diagram of the disturbance path.
- The pages were built without the report's section numbers being checked against the original documents.

## Comparison with Project 02 (read, not changed)

| | Project 02, adaptive cruise control | Project 03 |
| --- | --- | --- |
| Test functions in `tests/*.py` (not run here) | 186 | see the test run above |
| Lessons | 12 files | 12 |
| Python locks | separate files for 3.11 and 3.12 | one file with version markers |
| Publishing | has a Pages workflow | workflow prepared but inactive; private remote |
| Public address | site with gallery and reference pages | none |
