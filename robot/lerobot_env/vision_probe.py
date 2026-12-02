"""AA-62 offline vision probe: can a vision model judge key-to-slot alignment from wrist frames?

Samples wrist-camera frames from the AA-54 v2 insertion datasets, sends each frame plus its
joint state to a vision model via the MIT Parley API (OpenAI-compatible chat/completions),
and scores the answers against ground truth from the recordings:

* next move: sign(state[t+30] - state[t]) per joint, 0.5 deg deadband (~1 s at 30 fps),
  compared with a majority-sign baseline over the same sampled frames;
* seated: episode end frames are seated, episode start frames are not;
* offset: model offset estimate at episode start vs. achieved tube offset (perturbations.json),
  Spearman correlation over the perturbed episodes.

Offline only: reads recorded datasets, no hardware access. The API key comes from the
PARLEY_API_KEY environment variable and is never logged or written.

Usage (from robot/lerobot_env):
    uv run python vision_probe.py --dry-run --limit 8
    PARLEY_API_KEY=... uv run python vision_probe.py --limit 10 --max-usd 1
"""
from __future__ import annotations

import argparse
import base64
import json
import math
import os
import random
import re
import sys
import threading
import time
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

ROBOT_DIR = Path(__file__).resolve().parents[1]
DATASETS = {
    "left": ROBOT_DIR / "datasets" / "insert_left_v2_20261121T050907Z",
    "right": ROBOT_DIR / "datasets" / "insert_right_v2_20261121T055710Z",
}
DEFAULT_OUT = ROBOT_DIR / "out" / "vision_probe"
JOINT_NAMES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
VIDEO_KEY = "observation.images.wrist"
FPS = 30
HORIZON_FRAMES = 30  # ~1 s at 30 fps
DEADBAND_DEG = 0.5
# Fractions of the episode sampled per episode: start, two intermediate, middle, end.
SAMPLE_FRACTIONS = (0.0, 0.25, 0.5, 0.75, 1.0)
DEFAULT_BASE_URL = "https://parley.api.mit.edu/v1"
DEFAULT_MODEL = "claude-sonnet-5-5"
# Conservative per-call cost reserve used for the budget check before the first measured call.
INITIAL_CALL_USD_ESTIMATE = 0.02


# ---------------------------------------------------------------- pure functions

def sample_frame_positions(length: int, fractions=SAMPLE_FRACTIONS) -> list[tuple[int, str]]:
    """Episode-local frame indices with a position tag: start = 0, end = length - 1."""
    if length <= 0:
        return []
    out: dict[int, str] = {}
    last = length - 1
    for f in fractions:
        idx = int(round(f * last))
        if f == 0.0:
            tag = "start"
        elif f == 1.0:
            tag = "end"
        elif f == 0.5:
            tag = "middle"
        else:
            tag = f"mid{int(round(f * 100)):02d}"
        out.setdefault(idx, tag)  # very short episodes: keep the first tag per index
    return sorted(out.items())


def next_move_signs(states: np.ndarray, t: int, horizon: int = HORIZON_FRAMES,
                    deadband: float = DEADBAND_DEG) -> list[str]:
    """Per-joint sign of state[min(t+horizon, last)] - state[t] as '+', '-' or '0'."""
    states = np.asarray(states, dtype=float)
    t2 = min(t + horizon, len(states) - 1)
    delta = states[t2] - states[t]
    return ["+" if d > deadband else "-" if d < -deadband else "0" for d in delta]


def seated_label(position: str) -> bool | None:
    """Ground-truth seated label: end frames seated, start frames not, others unlabeled."""
    return True if position == "end" else False if position == "start" else None


def episode_offsets(perturbations: dict) -> dict[int, dict]:
    """Dataset episode index -> {nominal, trans_norm_mm, rot_deg, schedule_index}.

    Uses takes[*].dataset_episode (saved takes) to map the schedule entry to the dataset
    episode; falls back to the schedule index when the file has no takes.
    """
    schedule = {int(e["index"]): e for e in perturbations["episodes"]}
    mapping: dict[int, int] = {}
    takes = perturbations.get("takes") or []
    if takes:
        for take in takes:
            if take.get("result") == "save" and take.get("dataset_episode") is not None:
                mapping[int(take["dataset_episode"])] = int(take["schedule_index"])
    else:
        mapping = {k: k for k in schedule}
    out = {}
    for ds_ep, sched_idx in mapping.items():
        e = schedule[sched_idx]
        ach = e.get("achieved") or {}
        trans = ach.get("trans_mm") or [0.0, 0.0, 0.0]
        out[ds_ep] = {
            "schedule_index": sched_idx,
            "nominal": bool(e.get("nominal")),
            "trans_norm_mm": float(np.linalg.norm(np.asarray(trans, dtype=float))),
            "rot_deg": float(ach.get("rot_deg", 0.0)),
        }
    return out


def _ranks(x) -> np.ndarray:
    """Average ranks (ties share the mean rank)."""
    x = np.asarray(x, dtype=float)
    order = np.argsort(x, kind="mergesort")
    ranks = np.empty(len(x))
    i = 0
    while i < len(x):
        j = i
        while j + 1 < len(x) and x[order[j + 1]] == x[order[i]]:
            j += 1
        ranks[order[i:j + 1]] = (i + j) / 2.0 + 1.0
        i = j + 1
    return ranks


def spearman(x, y) -> float | None:
    """Spearman rank correlation; None if fewer than 3 pairs or a constant input."""
    if len(x) < 3 or len(x) != len(y):
        return None
    rx, ry = _ranks(x), _ranks(y)
    if rx.std() == 0 or ry.std() == 0:
        return None
    return float(np.corrcoef(rx, ry)[0, 1])


def compute_metrics(records: list[dict]) -> dict:
    """Score records ({gt_next_move, gt_seated, position, nominal, trans_norm_mm, answer}).

    Frames whose answer failed to parse count as wrong for the model in the next-move and
    seated tests (they are part of the denominator) and are reported in `n_unparsed`.
    """
    n = len(records)
    parsed = [r for r in records if r.get("answer") is not None]
    per_joint = {}
    for j, name in enumerate(JOINT_NAMES):
        gts = [r["gt_next_move"][j] for r in records]
        if not gts:
            per_joint[name] = {"n": 0}
            continue
        majority = max(("+", "-", "0"), key=lambda s: (gts.count(s), s == "0"))
        model_hits = 0
        for r in records:
            ans = r.get("answer") or {}
            pred = (ans.get("next_move") or {}).get(name)
            model_hits += int(pred == r["gt_next_move"][j])
        per_joint[name] = {
            "n": len(gts),
            "model_agreement": model_hits / len(gts),
            "majority_sign": majority,
            "majority_baseline": gts.count(majority) / len(gts),
            "gt_counts": {s: gts.count(s) for s in ("+", "-", "0")},
        }
    mean_model = [v["model_agreement"] for v in per_joint.values() if v.get("n")]
    mean_base = [v["majority_baseline"] for v in per_joint.values() if v.get("n")]

    labeled = [r for r in records if r.get("gt_seated") is not None]
    seated_hits = sum(
        int((r.get("answer") or {}).get("seated") is r["gt_seated"]) for r in labeled)
    seated_majority = (max(sum(r["gt_seated"] for r in labeled),
                           sum(not r["gt_seated"] for r in labeled)) / len(labeled)
                       if labeled else None)

    starts = [r for r in parsed if r.get("position") == "start" and not r.get("nominal")
              and isinstance((r["answer"] or {}).get("offset_mm_estimate"), (int, float))]
    est = [float(r["answer"]["offset_mm_estimate"]) for r in starts]
    ach = [float(r["trans_norm_mm"]) for r in starts]
    return {
        "n_frames": n,
        "n_parsed": len(parsed),
        "n_unparsed": n - len(parsed),
        "next_move": {
            "per_joint": per_joint,
            "mean_model_agreement": float(np.mean(mean_model)) if mean_model else None,
            "mean_majority_baseline": float(np.mean(mean_base)) if mean_base else None,
        },
        "seated": {
            "n_labeled": len(labeled),
            "accuracy": seated_hits / len(labeled) if labeled else None,
            "majority_baseline": seated_majority,
        },
        "offset": {
            "n_perturbed_start_frames": len(starts),
            "spearman_vs_trans_norm": spearman(est, ach),
            "pairs": [[e, a] for e, a in zip(est, ach)],
        },
    }


def input_tokens(usage: dict | None) -> int:
    """All billed input tokens. Parley/Bedrock reports most of the prompt (the image) as
    cache-write tokens outside ``prompt_tokens``; total - completion counts all of them."""
    usage = usage or {}
    total = int(usage.get("total_tokens", 0) or 0)
    completion = int(usage.get("completion_tokens", 0) or 0)
    return max(total - completion, int(usage.get("prompt_tokens", 0) or 0))


def call_cost_usd(usage: dict | None, usd_per_mtok_in: float, usd_per_mtok_out: float) -> float:
    usage = usage or {}
    return (float(input_tokens(usage)) * usd_per_mtok_in
            + float(usage.get("completion_tokens", 0)) * usd_per_mtok_out) / 1e6


@dataclass
class CostTracker:
    """Running API cost with a hard cap checked before each call (thread safe)."""
    max_usd: float
    usd_per_mtok_in: float
    usd_per_mtok_out: float
    spent_usd: float = 0.0
    prompt_tokens: int = 0
    completion_tokens: int = 0
    calls: int = 0
    in_flight: int = 0
    max_observed_call_usd: float = 0.0
    _lock: threading.Lock = field(default_factory=threading.Lock, repr=False)

    def try_reserve(self) -> bool:
        """Reserve one call if spent + in-flight reserves + this call stay within max_usd."""
        with self._lock:
            per_call = self.max_observed_call_usd or INITIAL_CALL_USD_ESTIMATE
            projected = self.spent_usd + (self.in_flight + 1) * per_call
            if projected > self.max_usd:
                return False
            self.in_flight += 1
            return True

    def record(self, usage: dict | None) -> float:
        cost = call_cost_usd(usage, self.usd_per_mtok_in, self.usd_per_mtok_out)
        with self._lock:
            self.in_flight = max(0, self.in_flight - 1)
            self.calls += 1
            self.spent_usd += cost
            self.prompt_tokens += input_tokens(usage)
            self.completion_tokens += int((usage or {}).get("completion_tokens", 0))
            self.max_observed_call_usd = max(self.max_observed_call_usd, cost)
        return cost

    def summary(self) -> dict:
        return {"spent_usd": round(self.spent_usd, 6), "calls": self.calls,
                "prompt_tokens": self.prompt_tokens,
                "completion_tokens": self.completion_tokens, "max_usd": self.max_usd,
                "usd_per_mtok_in": self.usd_per_mtok_in,
                "usd_per_mtok_out": self.usd_per_mtok_out}


def parse_answer(text: str | None) -> dict | None:
    """Parse the model's JSON answer; strips ``` fences and surrounding prose. None on failure."""
    if not text:
        return None
    s = text.strip()
    fence = re.search(r"```(?:json)?\s*(.*?)```", s, re.DOTALL)
    if fence:
        s = fence.group(1).strip()
    try:
        obj = json.loads(s)
    except json.JSONDecodeError:
        start, end = s.find("{"), s.rfind("}")
        if start < 0 or end <= start:
            return None
        try:
            obj = json.loads(s[start:end + 1])
        except json.JSONDecodeError:
            return None
    if not isinstance(obj, dict):
        return None
    nm = obj.get("next_move")
    if isinstance(nm, dict):
        obj["next_move"] = {k: str(v).strip() for k, v in nm.items()}
    if isinstance(obj.get("offset_mm_estimate"), str):
        try:
            obj["offset_mm_estimate"] = float(obj["offset_mm_estimate"])
        except ValueError:
            pass
    return obj


def build_prompt(arm: str, state_deg) -> str:
    joints = "\n".join(f"  {n}: {float(v):.1f}" for n, v in zip(JOINT_NAMES, state_deg))
    keys = ", ".join(f'"{n}": "+"|"-"|"0"' for n in JOINT_NAMES)
    return (
        f"This image is from the wrist camera of the {arm} SO-101 robot arm (monochrome, "
        "640x480; the camera is mounted on the wrist, looking along the gripper). A 3D-printed "
        "tube carries attachment points, each with a protruding key. The gripper must be moved "
        "so the tube's key enters the gripper's socket fully (seated); code then locks it. The tube may be shifted by up to ~20 mm and rotated by up to ~2 deg from its "
        "nominal pose.\n"
        "Current joint positions (servo degrees):\n"
        f"{joints}\n"
        "Judge from the image: is the key fully seated in the gripper's socket? How far (mm) is the key "
        "from the seated pose? For each joint, should it move in the + direction, the - "
        "direction, or stay (0) over the next second to progress the insertion?\n"
        "Answer with strict JSON only, no other text:\n"
        '{"seated": true|false, "offset_mm_estimate": <number>, '
        f'"next_move": {{{keys}}}, "confidence": <0..1>, "reason": "<short>"}}'
    )


# ---------------------------------------------------------------- dataset / video

@dataclass
class FrameSample:
    arm: str
    episode: int
    frame_index: int  # episode-local
    dataset_index: int  # global = video frame number
    timestamp: float  # video timestamp (s)
    position: str
    state: list
    gt_next_move: list
    gt_seated: bool | None
    nominal: bool
    trans_norm_mm: float
    rot_deg: float

    @property
    def frame_id(self) -> str:
        return f"{self.arm}_ep{self.episode:03d}_f{self.frame_index:04d}_{self.position}"


def load_samples(arm: str, root: Path, fractions=SAMPLE_FRACTIONS) -> list[FrameSample]:
    import pandas as pd

    data = pd.read_parquet(root / "data" / "chunk-000" / "file-000.parquet",
                           columns=["observation.state", "episode_index", "frame_index", "index"])
    eps = pd.read_parquet(root / "meta" / "episodes" / "chunk-000" / "file-000.parquet")
    offsets = episode_offsets(json.loads((root / "perturbations.json").read_text()))
    ts_col = f"videos/{VIDEO_KEY}/from_timestamp"
    samples = []
    for _, ep in eps.iterrows():
        e = int(ep["episode_index"])
        rows = data[data["episode_index"] == e].sort_values("frame_index")
        states = np.stack(rows["observation.state"].to_numpy())
        idx = rows["index"].to_numpy()
        if int(idx[0]) != int(ep["dataset_from_index"]) or len(rows) != int(ep["length"]):
            raise ValueError(f"{arm} episode {e}: data rows do not match episode metadata")
        off = offsets.get(e, {"nominal": False, "trans_norm_mm": float("nan"), "rot_deg": float("nan")})
        for t, pos in sample_frame_positions(len(rows), fractions):
            samples.append(FrameSample(
                arm=arm, episode=e, frame_index=t, dataset_index=int(idx[t]),
                timestamp=float(ep[ts_col]) + t / FPS, position=pos,
                state=[round(float(v), 3) for v in states[t]],
                gt_next_move=next_move_signs(states, t), gt_seated=seated_label(pos),
                nominal=bool(off["nominal"]), trans_norm_mm=float(off["trans_norm_mm"]),
                rot_deg=float(off["rot_deg"])))
    return samples


def video_path(root: Path) -> Path:
    return root / "videos" / VIDEO_KEY / "chunk-000" / "file-000.mp4"


def decode_frames(video: Path, samples: list[FrameSample], frames_dir: Path) -> dict[str, Path]:
    """Decode each sample's frame (seek to nearest keyframe before, decode forward), save PNG."""
    import av

    frames_dir.mkdir(parents=True, exist_ok=True)
    out = {}
    with av.open(str(video)) as container:
        stream = container.streams.video[0]
        half = 0.5 / FPS
        for s in sorted(samples, key=lambda s: s.timestamp):
            container.seek(int(s.timestamp / stream.time_base), stream=stream, backward=True)
            frame = None
            for f in container.decode(stream):
                if f.time is not None and f.time >= s.timestamp - half:
                    frame = f
                    break
            if frame is None or abs(frame.time - s.timestamp) > half:
                raise RuntimeError(f"{s.frame_id}: no frame at t={s.timestamp:.3f}s")
            path = frames_dir / f"{s.frame_id}.png"
            frame.to_image().save(path)
            out[s.frame_id] = path
    return out


# ---------------------------------------------------------------- model call

def call_model(base_url: str, api_key: str, model: str, prompt: str, png: Path,
               timeout: float = 120.0, retries: int = 2) -> dict:
    """POST chat/completions; returns the parsed JSON response. Never logs the key."""
    b64 = base64.b64encode(png.read_bytes()).decode("ascii")
    body = {
        "model": model,
        "max_tokens": 400,
        "temperature": 0,
        "messages": [{"role": "user", "content": [
            {"type": "text", "text": prompt},
            {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{b64}"}},
        ]}],
    }
    req = urllib.request.Request(
        base_url.rstrip("/") + "/chat/completions", data=json.dumps(body).encode(),
        headers={"Content-Type": "application/json", "Authorization": f"Bearer {api_key}"})
    last_err = None
    for attempt in range(retries + 1):
        try:
            with urllib.request.urlopen(req, timeout=timeout) as resp:
                return json.loads(resp.read().decode())
        except urllib.error.HTTPError as e:
            last_err = f"HTTP {e.code}: {e.read().decode(errors='replace')[:500]}"
            if e.code < 500 and e.code != 429:
                break
        except (urllib.error.URLError, TimeoutError) as e:
            last_err = f"{type(e).__name__}: {e}"
        time.sleep(2 * (attempt + 1))
    raise RuntimeError(last_err)


# ---------------------------------------------------------------- main

def _parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--model", default=DEFAULT_MODEL)
    p.add_argument("--arms", default="left,right")
    p.add_argument("--limit", type=int, default=None, help="max frames in total (random subset)")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--out", type=Path, default=DEFAULT_OUT)
    p.add_argument("--dry-run", action="store_true", help="decode frames, write prompts, no API calls")
    p.add_argument("--workers", type=int, default=4)
    p.add_argument("--max-usd", type=float, default=10.0)
    p.add_argument("--usd-per-mtok-in", type=float, default=3.0)
    p.add_argument("--usd-per-mtok-out", type=float, default=15.0)
    return p.parse_args(argv)


def main(argv=None) -> int:
    args = _parse_args(argv)
    arms = [a.strip() for a in args.arms.split(",") if a.strip()]
    for a in arms:
        if a not in DATASETS:
            sys.exit(f"unknown arm {a!r}; choose from {sorted(DATASETS)}")
    api_key = os.environ.get("PARLEY_API_KEY")
    if not args.dry_run and not api_key:
        sys.exit("PARLEY_API_KEY is not set (use --dry-run for an offline run)")
    base_url = os.environ.get("PARLEY_BASE_URL", DEFAULT_BASE_URL)

    run = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + ("_dry" if args.dry_run else "")
    run_dir = args.out / run
    frames_dir = run_dir / "frames"
    run_dir.mkdir(parents=True, exist_ok=True)

    samples = []
    for a in arms:
        arm_samples = load_samples(a, DATASETS[a])
        print(f"{a}: {len(arm_samples)} candidate frames from {DATASETS[a].name}")
        samples += arm_samples
    if args.limit is not None and args.limit < len(samples):
        samples = random.Random(args.seed).sample(samples, args.limit)
    samples.sort(key=lambda s: (s.arm, s.episode, s.frame_index))
    pngs = {}
    for a in arms:
        arm_samples = [s for s in samples if s.arm == a]
        if arm_samples:
            pngs.update(decode_frames(video_path(DATASETS[a]), arm_samples, frames_dir))
    print(f"decoded {len(pngs)} frames to {frames_dir}")

    cost = CostTracker(args.max_usd, args.usd_per_mtok_in, args.usd_per_mtok_out)
    log_path = run_dir / "calls.jsonl"
    log_lock = threading.Lock()
    records: list[dict] = []
    stopped_for_budget = threading.Event()

    def process(s: FrameSample) -> dict:
        prompt = build_prompt(s.arm, s.state)
        rec = {**asdict(s), "frame_id": s.frame_id, "png": str(pngs[s.frame_id]),
               "model": args.model, "prompt": prompt, "raw_response": None, "text": None,
               "answer": None, "usage": None, "cost_usd": 0.0, "error": None}
        if args.dry_run:
            rec["skipped"] = "dry_run"
        elif not cost.try_reserve():
            stopped_for_budget.set()
            rec["skipped"] = "budget"
        else:
            usage = None
            try:
                resp = call_model(base_url, api_key, args.model, prompt, pngs[s.frame_id])
                usage = resp.get("usage")
                rec["raw_response"] = resp
                rec["usage"] = usage
                text = (resp.get("choices") or [{}])[0].get("message", {}).get("content")
                rec["text"] = text
                rec["answer"] = parse_answer(text)
                if rec["answer"] is None:
                    rec["error"] = "parse_failure"
                    print(f"parse failure {s.frame_id}: {str(text)[:200]!r}", file=sys.stderr)
            except Exception as e:  # noqa: BLE001 - logged per frame, run continues
                rec["error"] = f"call_failure: {e}"
                print(f"call failure {s.frame_id}: {e}", file=sys.stderr)
            finally:
                rec["cost_usd"] = cost.record(usage)
        with log_lock:
            with log_path.open("a") as fh:
                fh.write(json.dumps(rec) + "\n")
        return rec

    with ThreadPoolExecutor(max_workers=max(1, args.workers)) as pool:
        futures = [pool.submit(process, s) for s in samples]
        for i, fut in enumerate(as_completed(futures), 1):
            records.append(fut.result())
            if i % 20 == 0 or i == len(futures):
                print(f"{i}/{len(futures)} frames, spent {cost.spent_usd:.4f} USD")

    called = [r for r in records if not r.get("skipped")]
    summary = {
        "run": run, "model": args.model, "base_url": base_url, "arms": arms,
        "dry_run": args.dry_run, "seed": args.seed, "limit": args.limit,
        "n_samples": len(samples), "n_called": len(called),
        "n_skipped_budget": sum(r.get("skipped") == "budget" for r in records),
        "stopped_for_budget": stopped_for_budget.is_set(),
        "sample_fractions": list(SAMPLE_FRACTIONS), "horizon_frames": HORIZON_FRAMES,
        "deadband_deg": DEADBAND_DEG, "cost": cost.summary(),
        "metrics": {"all": compute_metrics(called)} if called else {},
    }
    for a in arms:
        arm_recs = [r for r in called if r["arm"] == a]
        if arm_recs:
            summary["metrics"][a] = compute_metrics(arm_recs)
    (run_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    print(f"wrote {log_path} and {run_dir / 'summary.json'}")
    print(json.dumps({k: summary[k] for k in ("n_samples", "n_called", "n_skipped_budget",
                                               "stopped_for_budget", "cost")}, indent=2))
    if "all" in summary["metrics"]:
        m = summary["metrics"]["all"]
        print(json.dumps({"next_move": {k: v for k, v in m["next_move"].items() if k != "per_joint"},
                          "seated": m["seated"],
                          "offset_spearman": m["offset"]["spearman_vs_trans_norm"]}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
