# Publication configuration (inactive)

Nothing here has been activated. Publication needs the owner's explicit approval.

## Before publishing

1. Add the `STUDENT_ID_PATTERN` repository secret privately and confirm that CI runs with no skipped test.
2. Review the [release candidate report](../reports/FINAL_RELEASE_CANDIDATE_REPORT.md) and its blockers.
3. Merge the release branch into `main`.

## To publish

1. Change the repository to public and set Pages to deploy from GitHub Actions.
2. Copy [pages.yml](pages.yml) to `.github/workflows/pages.yml` and run it.
3. Check every page at `https://masoudzavi.github.io/vehicle-dynamics-active-steering-lab/`, then make the README
   hero image a link to it.
4. Submit `sitemap.xml` to search engines if wanted. A project site cannot set its own `robots.txt`, so none is
   included; pages are indexable by default.
5. Use `site/assets/social.png` as the repository's social preview.

## Repository settings to use

Description:

> Reproducible engineering laboratory for lateral vehicle dynamics, active steering, feedback control,
> robustness and state estimation, with interactive simulations.

Topics: `vehicle-dynamics`, `active-steering`, `control-systems`, `state-estimation`, `kalman-filter`,
`luenberger-observer`, `feedback-control`, `robustness`, `mechatronics`, `autonomous-systems`.

## GitHub profile

Only after publication is authorised: list this project first among the featured projects.
