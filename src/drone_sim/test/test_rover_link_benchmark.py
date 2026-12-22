"""Verify RTF is measured against the simulated motion interval."""

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from rover_link_benchmark import read_stats, rtf_metrics  # noqa: E402


def test_rtf_excludes_startup_and_repeated_timestamps(tmp_path):
    path = tmp_path / "stats.jsonl"
    path.write_text(
        '{"simTime": {"sec": "1"}, "realTime": {"sec": "1"}}\n'
        '{"simTime": {"sec": "2"}, "realTime": {"sec": "2"}}\n'
        '{"simTime": {"sec": "3"}, "realTime": {"sec": "2"}}\n'
        '{"simTime": {"sec": "4"}, "realTime": {"sec": "6"}}\n'
        '{"simTime": {"sec": "5"}, "realTime": {"sec": "8"}}\n'
        'truncated record\n'
    )
    stats = read_stats(path)
    assert len(stats) == 4
    motion = [{"sim_time_ns": str(t * 10**9)} for t in (2, 4)]
    metrics = rtf_metrics(stats, motion)
    assert metrics["rtf_motion"] == pytest.approx(0.5)
    assert metrics["rtf_observed"] == pytest.approx(4/7)
    assert not rtf_metrics(stats[:1], motion)
