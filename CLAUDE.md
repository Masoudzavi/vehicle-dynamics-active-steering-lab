# Working rules for this repository

These come from the project's opening contract. They apply to every change.

1. **Three labelled levels, never mixed.** Every result, figure and dataset is `historical_replay` (the
   original scripts as written, defects included), `corrected` (the checked model and analyses) or
   `practical_extension` (what goes beyond the coursework, such as actuator limits). Say which.
2. **No hand-typed numbers.** A number in a report, page or lesson is computed by code, or read from a
   generated file. Constants of the original scripts are read from the replay modules.
3. **A failing test for every success claim.** Each claim that something works has a test that would fail if
   it did not, and the test is shown to be able to fail.
4. **Criticism is quoted exactly.** When the original work is criticised, quote its words or values exactly.
   Without the exact text, describe what the code does and do not use quotation marks.
5. **Student ID.** It is never written in this repository or its history. Scans take it only from the
   `STUDENT_ID_PATTERN` environment variable.
6. **No originals or course material.** The original scripts, reports, lecture material and their figures are
   not committed.
7. **AI attribution is stated.** The header of the observer-control script (script 4) names Gemini AI as its
   author. Keep that stated, together with the note in `docs/DEVELOPMENT.md`.
8. **Nothing leaves this machine without approval.** No push, merge, publication or deployment unless the
   owner approves that action.
