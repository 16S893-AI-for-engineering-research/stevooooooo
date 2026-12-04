---
id: AA-63
title: Commit gate runs only the tests affected by the changes (plus safety tests)
status: Done
assignee:
  - '@codex'
created_date: '2026-12-04 00:13'
updated_date: '2026-12-04 01:16'
labels: []
dependencies: []
priority: medium
ordinal: 63000
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
The two default suites (~2,090 tests, ~2 + ~9 min) run before every commit even when the change touches nothing they cover. Owner 2026-12-02: run only tests needed for the most recent changes; keep the safety tests always on; full suites never unless the owner asks; serial runs of the affected set are fine if parallel tracking does not work.
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [x] #1 A single command selects and runs only the tests affected by the working-tree/staged changes in robot/ and robot/lerobot_env/
- [x] #2 The safety-rule tests run on every gate invocation regardless of what changed
- [x] #3 Tests that run scripts in subprocesses (not traceable by coverage) are selected when robot/scripts or the code they call changes
- [x] #4 Changes to pyproject.toml, uv.lock or conftest.py select the full suite of that project
- [x] #5 A change confined to website/docs files runs only the safety tests
- [x] #6 AGENTS.md rule 7 describes the new gate; full suites only on owner request
<!-- AC:END -->

## Definition of Done
<!-- DOD:BEGIN -->
- [x] #1 Acceptance criteria are each verified by concrete evidence (test output, measurement, or a logged hardware run) and not by code inspection or intent
- [x] #2 Acceptance criteria and task description were NOT altered to match the implementation; any scope or criterion change was approved by the owner first and is recorded in the task
- [x] #3 Hardware facts used came from doc-1; any corrected measurement was written back to doc-1 via `backlog doc update doc-1` in the same task
- [x] #4 Tests pass via `uv run pytest` from robot/, including mock-backend tests that run with no hardware attached
- [x] #5 Safety invariants still hold and are covered by a test: single-camera USB exclusivity, always-one-arm-holding, gripper servo commanded only by the AA-17 state machine, laser off on every exit path
- [x] #6 Implementation notes record measured values, deviations from plan, and anything deferred
<!-- DOD:END -->

## Implementation Plan

<!-- SECTION:PLAN:BEGIN -->
1. tools/affected_tests.py: static file-level dependency graph over robot/ and CAD/ (AST imports incl. relative/function-level/__import__, string file references incl. f-string patterns, script stems, directory-scanning tests), reverse closure from changed files to test files; safety group from tools/update-site-stats.py always added; full-suite triggers (pyproject, uv.lock, conftest, the selector). Changes = content hashes vs the last passing run (.git/affected-tests-state.json), else vs HEAD. 2. robot/tests/test_affected_tests.py on the real graph. 3. AGENTS.md rule 7 + /handoff prompt. testmon not used: it cannot follow subprocess script tests and needs a full serial seed run.
<!-- SECTION:PLAN:END -->

## Implementation Notes

<!-- SECTION:NOTES:BEGIN -->
Selection examples (--list on the real graph): lerobot_env/vision_probe.py -> test_vision_probe only (+safety); tests/data/simple_segment.gcode -> test_gcode_intake; scripts/replay_sim.py -> 7 robot + 6 lerobot files; config/training_poses.json -> 8 robot + 3 lerobot; config.py / hardware.yaml / cell URDF -> nearly everything (correct: shared by all). Help-text mentions of other scripts in scripts/*.py are kept as edges (over-selects slightly, never under). Unreferenced calibration_data records select nothing extra; any other unreferenced data file forces the full suite. Measured 2026-12-03: selection ~2 s; first gate run (selector changed -> full): robot 1983 passed 156 s, lerobot 126 passed 1 skipped 608 s (first try one known load flake test_autonomous_regrip_first_... failed, passed alone in 143 s, then passed in the full rerun); immediately after, a no-change run = 13 safety files, 334 passed in 55 s (68 s wall), lerobot skipped.
<!-- SECTION:NOTES:END -->

## Final Summary

<!-- SECTION:FINAL_SUMMARY:BEGIN -->
Added tools/affected_tests.py: the commit gate now runs only robot/lerobot_env tests that reach a changed file (imports, subprocess-launched scripts, named data files), plus the 13 safety-rule test files every time; env/lock/conftest/selector changes run the full suite of that project; --all for owner-requested full runs. AGENTS.md rule 7 and /handoff updated. Verified by robot/tests/test_affected_tests.py (13 pass, covering AC 1-5 cases), a full gate run (1983 + 126 pass) and a no-change run selecting only the safety tests (334 pass, 55 s).
<!-- SECTION:FINAL_SUMMARY:END -->
