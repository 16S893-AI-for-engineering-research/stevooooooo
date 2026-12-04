"""AA-63: the commit-gate test selector (tools/affected_tests.py) on the real repository graph."""
from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location("affected_tests", REPO / "tools" / "affected_tests.py")
at = importlib.util.module_from_spec(_spec)
sys.modules["affected_tests"] = at
_spec.loader.exec_module(at)

SAFETY = set(at.safety_tests())


def _sel(*changed: str, deleted: tuple[str, ...] = ()):
    return at.select(set(changed), set(deleted))


def _non_safety(sel, project="robot"):
    return {Path(t).name for t in sel.tests[project] if t not in SAFETY}


def test_safety_tests_always_selected_even_for_docs_only_changes():
    sel = _sel("robot/README.md", "robot/docs/calibration_procedure.md")
    assert SAFETY and SAFETY <= set(sel.tests["robot"])
    assert not sel.full and not _non_safety(sel) and not sel.tests["lerobot"]


def test_every_safety_test_file_exists():
    assert all((REPO / t).exists() for t in SAFETY)


@pytest.mark.parametrize("trigger,projects", [
    ("robot/pyproject.toml", {"robot", "lerobot"}),
    ("robot/uv.lock", {"robot"}),
    ("robot/tests/conftest.py", {"robot"}),
    ("robot/lerobot_env/uv.lock", {"lerobot"}),
    ("tools/affected_tests.py", {"robot", "lerobot"}),
])
def test_environment_changes_select_the_full_suite(trigger, projects):
    assert set(_sel(trigger).full) == projects


def test_subprocess_script_tests_follow_the_script_and_the_code_it_calls():
    # test_kinematics runs scripts/jog.py in a subprocess; jog.py imports inchworm.kinematics.
    assert "test_kinematics.py" in _non_safety(_sel("robot/scripts/jog.py"))
    # scripts/replay_sim.py is launched by lerobot crawl tests through their .py/.sh launchers.
    sel = _sel("robot/scripts/replay_sim.py")
    assert {"test_crawl_two_policy.py", "test_policy_test_sh.py"} <= {Path(t).name for t in sel.tests["lerobot"]}
    # A package module a script imports reaches the script's smoke tests.
    assert "test_script_imports.py" in _non_safety(_sel("robot/src/inchworm/laser_line.py"))


def test_a_local_change_selects_a_small_set():
    sel = _sel("robot/lerobot_env/vision_probe.py")
    assert {Path(t).name for t in sel.tests["lerobot"]} == {"test_vision_probe.py"}
    assert not _non_safety(sel)
    assert _non_safety(_sel("robot/tests/data/simple_segment.gcode")) == {"test_gcode_intake.py"}


def test_data_files_named_in_code_reach_their_tests():
    assert "test_training_poses.py" in _non_safety(_sel("robot/config/training_poses.json"))
    assert "test_leader_mapping.py" in _non_safety(_sel("robot/calibration_data/leader_map_right.json"))
    urdf = _sel("CAD/robot_urdf_new/three_arm_cell.urdf")
    assert "robot/tests/test_cell_collision.py" in urdf.tests["robot"]
    assert urdf.tests["robot"]["robot/tests/test_cell_collision.py"].startswith("reaches")


def test_unreferenced_owner_record_selects_nothing_extra():
    sel = _sel("robot/calibration_data/servo_census_2026-11-08T20-15-27.json")
    assert not sel.full and not _non_safety(sel)


def test_selector_tests_follow_only_the_selector():
    sel = _sel("robot/calibration_data/leader_map_right.json")
    assert "robot/tests/test_affected_tests.py" not in sel.tests["robot"]


def test_deleted_package_module_runs_everything():
    assert set(_sel(deleted=("robot/src/inchworm/laser_line.py",)).full) == {"robot", "lerobot"}
