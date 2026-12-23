# P5 verification report

Version 1.0.0, not tagged, not published. Verified revision: `56585c8` (the commit that adds this report only
adds this file).

## Test run

| Where | Collected | Passed | Skipped | Failed |
| --- | ---: | ---: | ---: | ---: |
| Working copy, Windows, Python 3.12.10, Node 26.15.0 | 122 | 122 | 0 | 0 |
| Fresh clone, new virtual environment, quick start followed | 122 | 122 | 0 | 0 |
| Ubuntu, Python 3.11 | – | not run | – | – |
| CI | – | not run (there is no remote) | – | – |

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
| Private sources excluded, identifier absent | Met | `test_outputs.py`, `test_release.py` |
| Licence inventory | Met | `THIRD_PARTY.md` against `requirements.lock`; licences as each package declares them |
| Links and anchors | Met | `test_release.py` (local links only; outside links are not fetched) |
| Python 3.11 and 3.12, Windows and Ubuntu | **Partly** | Only 3.12 on Windows ran. Each locked package publishes a wheel for both versions on both systems (checked on PyPI); installing and testing there is left to CI |
| Pinned locks, Node and browser | **Partly** | Python and Node pinned. The browser is whatever the machine or runner has |
| Numerical and interaction CI | **Written, not run** | `.github/workflows/ci.yml` |
| Light and dark render sweep, keyboard, reduced motion, limits | Met | `tests/js/browser.test.js` |
| Clean-revision generation, quick start | Met | See the test run above |
| README opening, findings, provenance, limitations | Met, **needs owner review** | The first-person account was drafted for the owner and must be confirmed or rewritten |
| Version 1.0.0, `CITATION.cff` | Met | No release date or repository address yet |
| Canonical links, Open Graph, sitemap | **Not done** | Needs the public address and the owner's authorization |
| Independent review | **Not done** | |
| Owner approval before merge, public visibility, tag, Pages, profile | **Pending** | |

## Other remaining limitations

- The labs show each run's values as tables but offer no file export of a run with its status, which the site
  design section of the brief asks for. The study data can be downloaded from the Research page.
- The gallery has SVG figures and CSV data, dark theme only (owner's choice). There are no PNG copies.
- Not tried: screen readers, Firefox, Safari, physical phones.
- No MATLAB: the historical replay is compared with values saved in the original files (52 match, 5 differ
  because of the sampling grid).
- On another platform the committed results are compared numerically, not byte for byte. The hero drawing test
  compares bytes whenever the Matplotlib version matches, so it could fail on Ubuntu for font or rounding
  reasons; the first CI run will tell.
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
| Publishing | has a Pages workflow | no Pages workflow, no remote |
| Public address | site with gallery and reference pages | none |
