"""The bringup supervisor reads its process logs incrementally."""

import sys
from argparse import Namespace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scaffold" / "sim_bringup"))

from sim_bringup.startup import LogFollower, Supervisor, logged_parameter  # noqa: E402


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


def test_logged_parameter_reads_only_explicit_parameter_readback() -> None:
    assert logged_parameter("  MPC_THR_HOVER: curr: 0.5000 -> new: 0.3200", "MPC_THR_HOVER") is None
    assert logged_parameter("x   NAV_DLL_ACT [12,34] : 0", "NAV_DLL_ACT") == 0
    assert logged_parameter("x + MPC_THR_HOVER [12,34] : 0.3200", "MPC_THR_HOVER") == 0.32
    assert logged_parameter("x   NAV_DLL_ACT [12,34] : 0", "NAV_DLL") is None
    assert logged_parameter("INFO  [commander] Ready for takeoff!", "NAV_DLL_ACT") is None


def test_parameter_verification_reports_missing_and_mismatched_values(tmp_path: Path) -> None:
    supervisor = Supervisor(Namespace(
        log_dir=tmp_path,
        status_file=tmp_path / "startup_status.json",
        px4_parameters='{"CA_ROTOR0_PX": 0.092049}',
    ))
    log = tmp_path / "px4.log"
    log.write_text("x   NAV_DLL_ACT [12,34] : 2\nx + CA_ROTOR0_PX [56,78] : 0.0920\n")
    assert supervisor._parameters_probe() == (
        False, "NAV_DLL_ACT requested 0, observed 2, UXRCE_DDS_SYNCT requested 0, no readback"
    )
    with log.open("a") as stream:
        stream.write("x + NAV_DLL_ACT [12,34] : 0\nx + UXRCE_DDS_SYNCT [90,12] : 0\n")
    assert supervisor._parameters_probe() == (True, "")
