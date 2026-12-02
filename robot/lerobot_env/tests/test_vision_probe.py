"""AA-62 vision probe: frame sampling, ground truth, metrics and cost cap (no network)."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pytest

pytestmark = pytest.mark.skipif(sys.version_info < (3, 12), reason="lerobot_env only")

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import vision_probe as vp  # noqa: E402


def test_sample_frame_positions_covers_start_middle_end():
    pos = vp.sample_frame_positions(101)
    assert pos == [(0, "start"), (25, "mid25"), (50, "middle"), (75, "mid75"), (100, "end")]
    assert vp.sample_frame_positions(1) == [(0, "start")]
    assert vp.sample_frame_positions(0) == []


def test_next_move_signs_deadband_and_episode_end_clip():
    states = np.zeros((40, 5))
    states[:, 0] = np.arange(40) * 0.1  # +3.0 deg over 30 frames
    states[:, 1] = -np.arange(40) * 0.1
    states[:, 2] = np.arange(40) * 0.01  # +0.3 deg over 30 frames: inside deadband
    assert vp.next_move_signs(states, 0) == ["+", "-", "0", "0", "0"]
    # t = 30: horizon clips to the last frame (39), delta 0.9 deg.
    assert vp.next_move_signs(states, 30) == ["+", "-", "0", "0", "0"]
    assert vp.next_move_signs(states, 39) == ["0"] * 5


def test_seated_label():
    assert vp.seated_label("end") is True
    assert vp.seated_label("start") is False
    assert vp.seated_label("middle") is None


def test_episode_offsets_uses_takes_mapping():
    pert = {
        "episodes": [
            {"index": 0, "nominal": True, "achieved": {"rot_deg": 0.0, "trans_mm": [0, 0, 0]}},
            {"index": 1, "nominal": False, "achieved": {"rot_deg": 1.0, "trans_mm": [3, 4, 0]}},
        ],
        "takes": [
            {"schedule_index": 0, "result": "discard", "dataset_episode": None},
            {"schedule_index": 1, "result": "save", "dataset_episode": 0},
            {"schedule_index": 0, "result": "save", "dataset_episode": 1},
        ],
    }
    off = vp.episode_offsets(pert)
    assert off[0]["schedule_index"] == 1 and off[0]["trans_norm_mm"] == pytest.approx(5.0)
    assert off[0]["rot_deg"] == 1.0 and off[0]["nominal"] is False
    assert off[1]["nominal"] is True and off[1]["trans_norm_mm"] == 0.0
    del pert["takes"]
    assert vp.episode_offsets(pert)[1]["schedule_index"] == 1


def test_spearman():
    assert vp.spearman([1, 2, 3, 4], [10, 20, 30, 40]) == pytest.approx(1.0)
    assert vp.spearman([1, 2, 3, 4], [4, 3, 2, 1]) == pytest.approx(-1.0)
    assert vp.spearman([1, 2], [1, 2]) is None
    assert vp.spearman([1, 1, 1], [1, 2, 3]) is None


def _rec(gt, ans_moves, position, seated_ans, nominal=False, trans=0.0, offset=None):
    answer = None if ans_moves is None else {
        "seated": seated_ans, "offset_mm_estimate": offset,
        "next_move": dict(zip(vp.JOINT_NAMES, ans_moves))}
    return {"gt_next_move": gt, "gt_seated": vp.seated_label(position), "position": position,
            "nominal": nominal, "trans_norm_mm": trans, "answer": answer}


def test_compute_metrics_agreement_baseline_seated_and_offset():
    recs = [
        _rec(list("+0000"), list("+0000"), "start", False, trans=5.0, offset=4.0),
        _rec(list("+0000"), list("-0000"), "start", True, trans=10.0, offset=9.0),
        _rec(list("-0000"), list("-0000"), "start", False, trans=15.0, offset=20.0),
        _rec(list("00000"), list("00000"), "end", True),
        _rec(list("00000"), None, "middle", None),  # parse failure counts as wrong
    ]
    m = vp.compute_metrics(recs)
    pan = m["next_move"]["per_joint"]["shoulder_pan"]
    assert pan["model_agreement"] == pytest.approx(3 / 5)
    assert pan["majority_baseline"] == pytest.approx(2 / 5)
    assert m["next_move"]["per_joint"]["wrist_roll"]["model_agreement"] == pytest.approx(4 / 5)
    assert m["n_unparsed"] == 1
    assert m["seated"]["n_labeled"] == 4 and m["seated"]["accuracy"] == pytest.approx(3 / 4)
    assert m["offset"]["n_perturbed_start_frames"] == 3
    assert m["offset"]["spearman_vs_trans_norm"] == pytest.approx(1.0)


def test_parse_answer_strips_fences_and_prose():
    good = {"seated": False, "offset_mm_estimate": 3, "next_move": {"shoulder_pan": "+"}}
    assert vp.parse_answer("```json\n" + json.dumps(good) + "\n```") == good
    assert vp.parse_answer("Here: " + json.dumps(good) + " done") == good
    assert vp.parse_answer("not json") is None
    assert vp.parse_answer(None) is None


def test_cost_tracker_stops_before_exceeding_budget():
    ct = vp.CostTracker(max_usd=0.05, usd_per_mtok_in=3.0, usd_per_mtok_out=15.0)
    usage = {"prompt_tokens": 2000, "completion_tokens": 200}  # 0.006 + 0.003 = 0.009 USD
    assert vp.call_cost_usd(usage, 3.0, 15.0) == pytest.approx(0.009)
    # Parley/Bedrock: image tokens are cache writes outside prompt_tokens; total counts them
    parley = {"prompt_tokens": 4, "completion_tokens": 185, "total_tokens": 1086,
              "prompt_tokens_details": {"cache_write_input_tokens": 897}}
    assert vp.input_tokens(parley) == 901
    assert vp.call_cost_usd(parley, 3.0, 15.0) == pytest.approx((901 * 3 + 185 * 15) / 1e6)
    n = 0
    while ct.try_reserve():
        ct.record(usage)
        n += 1
        assert n < 100
    assert ct.spent_usd <= 0.05
    assert n == 5 and ct.calls == 5


def test_build_prompt_names_joints_and_requests_json():
    p = vp.build_prompt("left", [1, 2, 3, 4, 5])
    for name in vp.JOINT_NAMES:
        assert name in p
    assert "strict JSON" in p and "seated" in p and "wrist camera" in p


def test_load_samples_on_synthetic_dataset(tmp_path):
    pd = pytest.importorskip("pandas")
    lengths = [40, 50]
    rows, eps, start = [], [], 0
    for e, n in enumerate(lengths):
        for t in range(n):
            rows.append({"observation.state": np.array([t * 0.1 * (e + 1), 0, 0, 0, 0], float),
                         "episode_index": e, "frame_index": t, "index": start + t})
        eps.append({"episode_index": e, "length": n, "dataset_from_index": start,
                    "dataset_to_index": start + n,
                    f"videos/{vp.VIDEO_KEY}/from_timestamp": start / vp.FPS})
        start += n
    (tmp_path / "data" / "chunk-000").mkdir(parents=True)
    (tmp_path / "meta" / "episodes" / "chunk-000").mkdir(parents=True)
    pd.DataFrame(rows).to_parquet(tmp_path / "data" / "chunk-000" / "file-000.parquet")
    pd.DataFrame(eps).to_parquet(tmp_path / "meta" / "episodes" / "chunk-000" / "file-000.parquet")
    (tmp_path / "perturbations.json").write_text(json.dumps({
        "episodes": [{"index": 0, "nominal": True, "achieved": {"rot_deg": 0, "trans_mm": [0, 0, 0]}},
                     {"index": 1, "nominal": False, "achieved": {"rot_deg": 1, "trans_mm": [0, 6, 8]}}],
        "takes": [{"schedule_index": 0, "result": "save", "dataset_episode": 0},
                  {"schedule_index": 1, "result": "save", "dataset_episode": 1}]}))
    s = vp.load_samples("left", tmp_path)
    assert len(s) == 10
    ep1_end = [x for x in s if x.episode == 1 and x.position == "end"][0]
    assert ep1_end.frame_index == 49 and ep1_end.dataset_index == 89
    assert ep1_end.timestamp == pytest.approx(89 / vp.FPS)
    assert ep1_end.gt_seated is True and ep1_end.trans_norm_mm == pytest.approx(10.0)
    ep0_start = [x for x in s if x.episode == 0 and x.position == "start"][0]
    assert ep0_start.gt_next_move[0] == "+" and ep0_start.nominal is True
    assert ep0_start.gt_seated is False
