"""The bringup supervisor reads its process logs incrementally."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scaffold" / "sim_bringup"))

from sim_bringup.startup import LogFollower, logged_parameter  # noqa: E402


def test_log_follower_returns_only_new_complete_lines(tmp_path: Path) -> None:
    log = tmp_path / "px4.log"
    follower = LogFollower(log)
    assert follower.new_lines() == []
    log.write_bytes(b"first\nsec")
    assert follower.new_lines() == ["first"]
    with log.open("ab") as stream:
        stream.write(b"ond\nthird\n")
    assert follower.new_lines() == ["second", "third"]
    assert follower.new_lines() == []


def test_logged_parameter_reads_param_set_and_param_show_lines() -> None:
    assert logged_parameter("  MPC_THR_HOVER: curr: 0.5000 -> new: 0.3200", "MPC_THR_HOVER") == 0.32
    assert logged_parameter("x   NAV_DLL_ACT [12,34] : 0", "NAV_DLL_ACT") == 0
    assert logged_parameter("x   NAV_DLL_ACT [12,34] : 0", "NAV_DLL") is None
    assert logged_parameter("INFO  [commander] Ready for takeoff!", "NAV_DLL_ACT") is None
