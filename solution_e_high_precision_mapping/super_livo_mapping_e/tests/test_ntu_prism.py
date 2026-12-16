#!/usr/bin/env python3
import importlib.util
import sys
from pathlib import Path
from unittest import mock

import numpy as np

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "evaluate_ntu_prism.py"
SPEC = importlib.util.spec_from_file_location("evaluate_ntu_prism", SCRIPT)
prism = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = prism
SPEC.loader.exec_module(prism)


def make_tum():
    rows = []
    for t in (100.0, 100.1, 100.2):
        rows.append([t, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
    return np.asarray(rows)


def test_gt_query_shift_changes_only_gt_lookup():
    calls = []

    def fake_interp(gt, query_times, allow_endpoint_extrapolation):
        calls.append(np.array(query_times, copy=True))
        return np.zeros((len(query_times), 3)), np.ones(len(query_times), dtype=bool)

    gt = np.zeros((3, 8))
    with mock.patch.object(prism.ntu, "interp_gt_at", side_effect=fake_interp):
        result = prism.evaluate_arm(
            make_tum(), gt, 99.0, 101.0, gt_time_shift_s=-0.08,
            shared_R=np.eye(3), shared_t=np.zeros(3))

    np.testing.assert_allclose(calls[0], [99.92, 100.02, 100.12])
    assert result["gt_query_shift_s"] == -0.08
    assert result["associated_count"] == 3


def test_zero_shift_preserves_official_query_times():
    calls = []

    def fake_interp(gt, query_times, allow_endpoint_extrapolation):
        calls.append(np.array(query_times, copy=True))
        return np.zeros((len(query_times), 3)), np.ones(len(query_times), dtype=bool)

    with mock.patch.object(prism.ntu, "interp_gt_at", side_effect=fake_interp):
        prism.evaluate_arm(make_tum(), np.zeros((3, 8)), 99.0, 101.0,
                           shared_R=np.eye(3), shared_t=np.zeros(3))
    np.testing.assert_allclose(calls[0], [100.0, 100.1, 100.2])


if __name__ == "__main__":
    test_gt_query_shift_changes_only_gt_lookup()
    test_zero_shift_preserves_official_query_times()
    print("test_ntu_prism: 2 tests passed")
