# Final release candidate report

Vehicle Dynamics & Active Steering Lab · Independent Engineering Project · 2026 · version 1.0.0

The repository is private. Nothing has been published, tagged or enabled. Projects 01 and 02 and the GitHub
profile were not changed, and history was not rewritten.

## 1. Revisions

| | Revision |
| --- | --- |
| Reviewed revision | `630020b` |
| Release candidate, pushed and verified with the secret set | `d4e6941` |
| Final revision | the commit that contains this report: `d4e6941` plus an equation-display fix, one reworded lesson paragraph, one example label, a secret format check and these documents |

A commit cannot name itself. The copy of this report delivered to the owner adds the final SHA and its CI result.

## 2. Engineering corrections

| Finding | Correction | Guard |
| --- | --- | --- |
| 6.1 The pole-speed slider redesigned `K` but not `K2` or `Kr` | All three are redesigned from the same poles; the label states that the observer is unchanged | `parity.test.js`, failed before the fix |
| 6.2 The speed sweep showed outside-range points as ordinary results | Within range: line. Stable but outside: hollow points. Unstable: shaded band. Reference outside: labelled | browser test, visual check |
| 6.3 Monte Carlo mixed valid and outside-range cars | Separate counts, median, 95th percentile and maximum; the mixed figures are kept and labelled | `test_random_car_statistics_are_split_by_validity` (state feedback: 204, 86, 10 of 300) |
| 6.4 Peak steering rate hid the jump at t = 0 | Jump and rate after t = 0 are separate metrics, described as ideal commands; the rate-limited response is in the actuator study | tables, benchmark report |
| 6.5 A stiffness multiplier was called grip | Renamed to tire cornering stiffness; stated to be no friction law | wording |
| 6.6 "Never" recovers | "Not recovered within the simulation horizon" | wording |
| 6.7 "Torque peak" | "Peak yaw-rate error", relative to the reference; full-state designs marked "vy measured"; fixed gains stated | benchmark report definitions |

The vehicle model and the nominal controller gains are unchanged.

## 3. Scientific verification

- Confirmed by the independent review of `630020b` and unchanged: understeer gradient 2.1944 °/g, reachability
  singularity 2.164 m/s, lateral-velocity zero crossing 16.845 m/s, state-feedback stability boundary
  45.868 m/s, yaw PI integral gain 8.294.
- Python and JavaScript parity: 24 of 24 tests pass.
- Historical replay: 57 gates, 52 matches, 5 grid-dependent differences, no mismatch or missing value. MATLAB
  was not run; the fitted sampling grid is supporting evidence only.
- Speed sweep for state feedback: the fixed design is within range at 127 speeds, outside it at 5 and unstable
  at 6; redesigned at each speed it is within range at 125 and outside at 13.
- `results/` and the site data were regenerated; `results/environment.json` records the producing source hash.

## 4. Terminology and positioning

- Public pages lead with "Independent Engineering Project · 2026" and the engineering questions.
- Lesson sources read "Original vehicle dynamics study" or "Original active steering study". No year is given
  for the original studies, because none was verified for this pass.
- Academic origin is stated in the README's "Behind the project" (the owner's text, verbatim), in one line on
  the Research page and in `docs/DEVELOPMENT.md`, which also keeps the record of AI assistance and the Gemini
  header of one original script.

## 5. Changed public-facing sentences

Before → after. "New" means there was no earlier sentence.

### Earlier commit `88b9e60`

| Before | After |
| --- | --- |
| What goes beyond the coursework | What goes beyond the original study |
| The two reports are the author's coursework… | …from the original study… |
| The four original MATLAB scripts of the coursework… | The four MATLAB scripts of the original study… |

### README

The README was rewritten to the recommended structure, so it is described by section rather than by sentence.

| Before | After |
| --- | --- |
| "What the model shows" | "Selected findings" (the computed sentences) |
| "Behind the project" (drafted account) | The owner's final text |
| "…has not run yet" for CI | 131 passed, none failed or skipped, on all four CI environments |
| Run export not available | Run export described |
| No benchmark table | Table checked against `results/p2_1/benchmark.json` by a test |

### Site

| Before | After |
| --- | --- |
| The front wheels turn, the tires slip and push sideways, and the car begins to rotate and drift. This site follows that chain in a single-track model, then asks how feedback and state estimation change it. (homepage) | A reproducible engineering laboratory for lateral vehicle dynamics, active steering, feedback control, robustness and state estimation, by Masoud Esmaeili, Mechatronics Engineer. |
| The forces at the end of the turn (panel) | The model schematic |
| How the study was done, what it found, what was wrong in the work it started from, and the numbers behind it. | Methods, findings, historical corrections and the numbers behind them. |
| New (Research) | This project builds on two studies from an MSc in Mechatronics Engineering at the University of Rome Tor Vergata; the 2026 development checks and extends them. |
| The course gain on yaw rate, reference scaled to the same steady gain | The original study's yaw-rate gain, reference scaled to the same steady gain |
| Problems found in the original scripts and reports, and what the corrected work does instead. | Historical corrections: where the verified work departs from the original scripts and reports. |
| Why that is a problem (column) | Why it matters |
| The two reports are from the original study and are not published | The original technical reports are not published |
| Vehicle dynamics report, §… (lessons 1–7) | Original vehicle dynamics study, §… |
| Active steering report, §… (lessons 8–12) | Original active steering study, §… |
| A wet road that scales both stiffnesses by the same factor μ divides K by μ: the sign does not change. Losing grip at one axle only can change it. | Scaling both stiffnesses by the same factor μ (not a friction law) divides K by μ: the sign does not change. Losing the stiffness of one axle relative to the other can change it. |
| State feedback without an integrator never returns. | State feedback without an integrator keeps a constant error. |
| Neither estimator knows about an outside yaw moment or about reduced tire grip. | …or about reduced tire stiffness. |
| True tire grip (slider) | True tire stiffness (both axles) |
| State-feedback pole speed (slider) | State-feedback pole speed (observer unchanged) |
| State feedback / Integral state feedback (names) | …(vy measured) |
| Does not recover | Not recovered within the simulation horizon |
| Push peak [% of reference] | Peak yaw-rate error after the push [% of reference] |
| not before the push | not settled before the push |
| Push peak against speed | Peak yaw-rate error against speed |
| A loop can be stable and still ask for more grip than the tires have. | A loop can be stable and still need more slip or lateral acceleration than the linear model allows. |
| New (Control Studio) | These are ideal continuous commands with no actuator. Where the reference steps at t = 0 the command jumps, which no actuator can do; the steering rate is measured on the 5 ms samples after that jump. |
| New (Control Studio rows) | Steering jump at t = 0; Peak steering rate after t = 0, sampled |
| New (Robustness caption) | gains fixed at the 30 m/s design … "range" is stable but outside the model's range; "ref." means the reference itself is outside it. |

All nine page descriptions were rewritten as page-specific search descriptions.

### Final verification

| Before | After |
| --- | --- |
| The study this project grew from had errors that running it again would not reveal: … The historical replay keeps them, labelled, and the corrected work avoids them. (lesson 12) | Running a calculation again does not reveal an error built into it. Independent checks look for these: … The historical replay keeps the original calculations, labelled; the verified model corrects them. |
| push peak (printed by the lesson 8 example) | peak error |

### Figures and generated reports

| Before | After |
| --- | --- |
| Yaw-rate PI keeps improving as it uses more steering, while the observer-based design turns back and reaches a … % push peak… | Yaw-rate PI keeps reducing the error as it uses more steering (its fastest settings leave the model range), while the observer-based design turns back and reaches a peak yaw-rate error of … % |
| …the lowest 95th-percentile push peak… (random cars) | Across 300 sampled cars, counting only those inside the model range, the yaw-rate PI design has the lowest 95th-percentile peak yaw-rate error, 10.9 % over 297 cars. |
| Error when the tires are not as modelled | Error when tire stiffness is not as modelled |
| …grows fastest as grip falls and exceeds the observer's at a grip of … | …grows fastest as tire stiffness falls and exceeds the observer's at a stiffness of … |
| true tire grip, share of nominal (axis) | tire cornering stiffness, share of nominal |
| torque peak [%] / never (benchmark definitions) | peak error [%] / not recovered within the simulation horizon |
| course Luenberger; The course observer poles | original-design Luenberger; The observer poles of the original study |
| Torque magnitude with the nominal actuator limits | Yaw-moment magnitude with the nominal actuator limits |
| Actuator limits (N: never settles in the 5 s horizon) | Actuator limits (N: not settled within the 5 s simulation horizon) |

## 6. README and website structure

README: title and hero; overview and engineering questions; selected findings; laboratories; benchmarks;
reproducibility and verification; architecture; limitations; Behind the project; citation and licensing.

Website: the same pages and routes. New: the model schematic on the homepage, run export (JSON and CSV) in the
Drive, Control Studio, Actuator, Estimation and Robustness labs (Handling & Stability deferred), validity
marking in the Robustness Lab, page metadata and a sitemap.

## 7. Visual inspection

The browser test loads 21 views (homepage, six laboratories, twelve lessons, research gallery and lesson list) at
390, 768 and 1440 px in both themes and checks overflow, contrast, names, 44 px targets, images, console errors
and remote requests, then every control at its limits, keyboard focus, run export and reduced motion.

Looked at by eye: the homepage, all six laboratories and all twelve lessons at desktop width, a selection at
phone and tablet width, the research gallery, the errata table on a phone, and the README as GitHub's HTML.

- Fixed: the dot of a time derivative merged with the stem of ψ, so that ψ̇ could be read as ψ, and sat between a
  letter and its subscript.
- Kept: figures and the homepage schematic are dark in both themes (owner's choice); the historical replay plots
  are light. On a phone the README hero's small labels need zooming and the errata table is narrow but readable.
- Not seen: the README on github.com itself (the repository is private and no signed-in browser was used). Its
  HTML came from GitHub and was styled locally.

## 8. Tests

Full suite on this revision, Windows, Python 3.12.10, Node 26.15.0, with the identifier pattern set:
**131 collected, 131 passed, 0 skipped, 0 failed**. Not run on Python 3.11, Linux or in CI.

| File | Tests | Covers |
| --- | ---: | --- |
| `test_model.py` | 18 | equations, poles, zeros, integration |
| `test_properties.py` | 18 | identities and negative cases |
| `test_control.py` | 15 | controller design, actuator |
| `test_estimation.py` | 10 | observer, Kalman filter |
| `test_validation.py` | 21 | protocols, robustness, validity split |
| `test_metrics.py` | 7 | metric definitions |
| `test_findings.py` | 3 | stated findings |
| `test_replay.py` | 9 | historical replay |
| `test_outputs.py` | 5 | reproducibility of results, private content |
| `test_site.py` | 11 | site data, JavaScript parity and browser sweep, metadata |
| `test_release.py` | 9 | links, licences, convergence, README numbers |
| `test_privacy.py` | 5 | history, filenames, objects, working tree |

After that run, one style rule was added (space above two homepage headings). The site, release, output and
privacy tests (30 of the 131, including the browser sweep) were run again and all passed.

Hosted CI then ran `d4e6941` twice: 129 passed and 2 skipped before the secret was set, and **131 passed, 0
failed, 0 skipped on all four environments** after it. The local sweep and CI results for the final revision are
in the delivered copy.

Inside `test_site.py`, the JavaScript suite holds 24 parity tests and the browser sweep six checks: the audit can
fail; layout, contrast, names, targets and errors; every control at its limits; keyboard; run export; reduced
motion.

## 9. Privacy

`tests/test_privacy.py` scans every commit, tag and file object reachable from local branches, remote refs,
tags and HEAD, every filename in that history, and the working tree, for email addresses that are not noreply,
access tokens, private keys, recovery codes, local machine paths, forbidden file types and, when the pattern is
set, the student identifier. It reports the kind and place of a finding, never its text. All pass locally and
in CI.

Final verification:

- The `STUDENT_ID_PATTERN` secret exists in the repository; its value was never displayed and cannot be read
  back. A test now rejects a padded or very short value. CI cannot prove the value is the right one.
- A separate local scan, reading the identifier from the private archive without printing it, found it in no
  object, filename, ref name or working file, and nowhere in the local history including backup refs.
- All 128 log files of the four CI runs were searched: not present.
- The remote has one branch, and no pull requests, issues, releases, forks or Pages site.
- PNG files carry only software and resolution fields; SVG metadata names the plotting library. One author
  identity with a noreply address; no co-author trailers.

- Original documents and MATLAB files stay in the private archive, outside the repository.
- Local backup refs (`refs/original`) from the earlier approved rewrite still exist on the owner's machine.
  They hold the old placeholder author address, are not scanned and must not be pushed. A plain
  `git push` of a branch does not send them; `git push --mirror` would.
- GitHub still serves commits replaced by the author-email rewrite when asked by SHA. They hold a placeholder
  address, not a personal one.
- Binary files in the tree are images generated by this project's scripts. No third-party asset was added.

## 10. Known limitations

- Linear tires, constant speed, no load transfer or roll; assumed sensor, actuator and validity limits.
- No physical validation, no lane or path following, not for production use, no safety certification.
- No native MATLAB verification.
- CI warns that the pinned GitHub actions target Node 20; they still run and should be updated in a later change.
- Automated accessibility checks only; no screen reader, Firefox, Safari or physical phone.
- Figures are dark in both themes (owner's choice) and supplied as SVG with CSV data.

## 11. Publication readiness and blockers

Prepared and inactive: [Pages workflow](../../.github/workflows/pages.yml), page titles, descriptions, canonical and Open
Graph tags, `site/sitemap.xml`, a 1280 × 640 social preview, repository description and topics (recommended, not
set), [release notes for 1.0.0](../RELEASE_NOTES.md), `LICENSE`, `LICENSE-content`, `THIRD_PARTY.md` and
`CITATION.cff` (no release date or repository address until publication).

Unresolved:

1. **Rights (owner).** The parameter set, its "BMW 730" label and the problem framing come from university course
   material. No course file is included. Confirm that publishing the derived values and describing the studies
   is acceptable.
2. **Branch (owner).** The remote has no `main`. Choose what to publish.
3. **Old commits (owner).** Accept that they stay reachable by SHA, or publish from a fresh repository.
4. Public visibility, Pages, the tag and the profile change await explicit approval.

## 12. Recommendation

Technically ready for publication. Publish once items 1 to 3 are decided and approval is given.
