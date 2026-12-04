---
id: AA-62
title: >-
  Offline test: can a vision model judge key-to-slot alignment from recorded
  wrist-camera frames
status: Done
assignee:
  - '@agent'
created_date: '2026-12-02 16:55'
updated_date: '2026-12-03 00:11'
labels:
  - insertion
  - vision
  - offline
dependencies: []
priority: medium
type: spike
ordinal: 62000
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
Owner question 2026-12-02: instead of training an insertion policy, could an agent manage the final insertion by looking at the wrist camera and joint positions and commanding small moves (stop-look-move)? The first, no-motion check is whether a vision-language model can see the alignment at all in our mono 640x480 wrist frames. The AA-54 v2 recordings (robot/datasets/insert_left_v2_20261121T050907Z and insert_right_v2_20261121T055710Z, 50 episodes each, perturbations.json with the achieved tube offset per episode) give ground truth: the demonstrator joint motion after every frame and the known start offset. Offline only: no hardware, no robot motion, no change to the architecture in doc-1 (learned insertion stays the plan unless the owner decides otherwise). Images go to the MIT Parley API, as the owner asked for this test.
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [x] #1 A script under robot/lerobot_env/ samples frames from both v2 datasets (start, middle and end of episodes, nominal and perturbed), sends each frame with its joint state to a vision model via Parley, and saves every prompt, response and parsed answer to robot/out/vision_probe/ (gitignored)
- [x] #2 Next-move test: for each frame the model gives the direction (+, -, 0) of each of the 5 joints; agreement with the sign of the demonstrator joint motion over the following ~1 s is reported per joint and compared with a majority-sign baseline from the same episodes
- [x] #3 Seated test: the model classifies frames as seated / not seated; accuracy is reported against episode end frames (seated) and start frames (not seated)
- [x] #4 Offset test: the model estimated offset magnitude at episode start is compared with the achieved tube offset from perturbations.json (correlation over the perturbed episodes)
- [x] #5 Results, total API cost and a go / no-go recommendation for a stop-look-move agent are written to the task notes; the run stays within a 10 USD API budget
- [x] #6 A unit test for the frame sampling and ground-truth extraction runs in the lerobot_env test suite without network access
<!-- AC:END -->

## Definition of Done
<!-- DOD:BEGIN -->
- [ ] #1 Acceptance criteria are each verified by concrete evidence (test output, measurement, or a logged hardware run) and not by code inspection or intent
- [ ] #2 Acceptance criteria and task description were NOT altered to match the implementation; any scope or criterion change was approved by the owner first and is recorded in the task
- [ ] #3 Hardware facts used came from doc-1; any corrected measurement was written back to doc-1 via `backlog doc update doc-1` in the same task
- [ ] #4 Tests pass via `uv run pytest` from robot/, including mock-backend tests that run with no hardware attached
- [ ] #5 Safety invariants still hold and are covered by a test: single-camera USB exclusivity, always-one-arm-holding, gripper servo commanded only by the AA-17 state machine, laser off on every exit path
- [ ] #6 Implementation notes record measured values, deviations from plan, and anything deferred
<!-- DOD:END -->

## Implementation Plan

<!-- SECTION:PLAN:BEGIN -->
1. Sub-agent (owner rule 2026-11-24) builds robot/lerobot_env/vision_probe.py: decode frames with pyav from the v2 datasets, ground truth = sign of state[t+30]-state[t] per joint (deadband 0.5 deg), episode start/end frames, perturbations.json achieved offset.
2. Pure sampling/ground-truth functions unit-tested in lerobot_env/tests/test_vision_probe.py (no network).
3. Parley call via OpenAI-compatible chat/completions, key from PARLEY_API_KEY env (never written to disk), model claude-sonnet-5-5 default; --max-usd cap with running cost estimate; --dry-run prints prompts with no calls.
4. Pilot 10 frames, review, then full run (~120 frames x 2 arms). Save all to robot/out/vision_probe/.
5. Report metrics + cost + go/no-go in notes; update doc-3; tests; commit.
<!-- SECTION:PLAN:END -->

## Implementation Notes

<!-- SECTION:NOTES:BEGIN -->
Run 2026-12-02 (claude-sonnet-5-5 via Parley, prompt fixed to the real geometry: the tube carries the key, the gripper socket goes over it). Pilot 10 frames (robot/out/vision_probe/pilot/), then full: 500 frames (both v2 datasets, 50 ep x 5 positions per arm), 0 parse failures, 0 errors, cost 2.69 USD (450.5k in / 89.0k out tokens at 3/15 USD per Mtok). Results in robot/out/vision_probe/full/20261202T170200Z/summary.json, calls.jsonl.
- Next move (sign over the next 30 frames, 0.5 deg deadband): model 0.443 mean agreement vs majority-sign baseline 0.651 (left 0.418 vs 0.615, right 0.467 vs 0.686). Per joint model/baseline: pan 0.08/0.76, lift 0.46/0.48, elbow 0.37/0.59, wrist_flex 0.53/0.56, roll 0.77/0.87. The model almost never says 0 for pan (1/500) although pan stays still in 76%. Where both the model and the demo move, sign agreement: lift 0.78, elbow 0.69, wrist_flex 0.92, roll 0.71 (n=14), pan 0.33 = mostly the generic approach direction, not alignment.
- Seated: 0.50 = baseline; it answered not seated for all 500 frames (100 of the 200 labeled are end frames = seated). Mean confidence 0.24.
- Offset: Spearman of the estimate vs the achieved tube translation norm over the 80 perturbed start frames = 0.05 (left 0.29, right 0.06); the estimates are near-constant (25-45 mm).
- Fix during the run: Parley reports the image tokens as cache_write tokens outside prompt_tokens; cost now uses total - completion (test added).
Recommendation: NO-GO for a stop-look-move agent driven by a general vision model judging the raw wrist frame. It does not see the key/socket alignment or the seated state at this camera view. If revisited, use measured geometry (fiducial / visual servoing) and keep the agent for slow supervisory decisions only; not started (owner approval needed).
Gates: robot 1970 passed; lerobot_env 126 passed, 1 skipped (includes tests/test_vision_probe.py, 10 tests, no network).

2026-12-02 follow-up (owner: the key cannot be seen once inside the socket). Orchestrator blind self-test: 24 shuffled frames (8 start, 8 ~1.5 s before end, 8 end; both arms) judged by eye against a labelled reference sheet, calls hashed before scoring (robot/out/vision_probe/blind/). Result: 8/24 exact = chance; seated vs not 12/24, below the always-not baseline 16/24. Joint state alone: distance to the median seated pose separates start (8-54 deg) from end (3-17 deg) but overlaps near-end (3-22 deg). Conclusion: seating cannot be judged from the wrist image at this view; it needs another signal (servo load/position error on contact, the AA-17 lock settle, or the holding arm's FK for the target).

Owner 2026-12-02: the grid frames left ep0 f531, left ep20 f399 and right ep10 f365 (all episode END frames) were seated. That confirms the end = seated label; both Sonnet and the orchestrator judged them not seated. The ~1.5 s-before-end frames are probably seated already too: joint motion over the last 1.5 s is ~1 deg (median) vs 4-6 deg mid-episode, and those frames match seated references as well as the end frames do (downsampled image correlation: start -0.025..0.001, near-end 0.006..0.044, end 0.008..0.028). The 'near_end = not seated' label in the blind self-test was therefore likely wrong; its seated-vs-not score is unreliable, but start vs seated was still not separated by eye. Command-minus-measured joint error does not mark contact (~1.1-1.6 deg at start, near end and end alike).
<!-- SECTION:NOTES:END -->

## Final Summary

<!-- SECTION:FINAL_SUMMARY:BEGIN -->
Built robot/lerobot_env/vision_probe.py (offline, no hardware) and tests. Ran 500 recorded wrist frames from both v2 insertion datasets through claude-sonnet-5-5 via Parley for 2.69 USD. The model is below the majority baseline on next-move signs (0.44 vs 0.65), at chance on seated (it says never seated) and uncorrelated on offset (Spearman 0.05). Recommendation: no-go for a vision-model insertion agent on raw frames. Verified with summary.json and the full test gates.
<!-- SECTION:FINAL_SUMMARY:END -->
