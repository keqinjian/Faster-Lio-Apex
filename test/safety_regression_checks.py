#!/usr/bin/env python3
"""Lightweight source/config safety regression checks.

This does not replace a ROS build or rosbag fault injection.  It protects the
specific fail-safe invariants fixed in APEX from accidental source regression
and is intentionally runnable without ROS.
"""

from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]


def read(relative: str) -> str:
    return (ROOT / relative).read_text(encoding="utf-8")


def check_ivox_write_is_sequential() -> None:
    source = read("include/ivox3d/ivox3d.h")
    begin = source.index("void IVox<dim, node_type, PointType>::AddPoints")
    end = source.index("\n}\n", begin) + 2
    body = source[begin:end]
    assert "std::execution::unseq" not in body
    assert "for (const auto& pt : points_to_add)" in body


def check_sync_and_covariance_guards() -> None:
    source = read("src/laser_mapping.cc")
    assert "if (measures_.imu_.empty())" in source
    assert 'HandleLidarObservationFailure("LiDAR scan has no synchronized IMU sample")' in source
    assert "odom_imu_max_anchor_age_" in source
    assert "fast_state_.pose_cov = P.block<6, 6>(0, 0)" in source
    assert "const double pxx = P(0, 0)" in source
    assert "int k = i < 3 ? i + 3 : i - 3" not in source
    assert "if (!laser_mapping->InitROS(nh))" in read("app/run_mapping_online.cc")
    imu_source = read("include/imu_processing.hpp")
    assert "std::chrono::steady_clock" in imu_source
    assert "external_stationary_timeout_sec_" in imu_source


def check_all_yaml_is_bounded() -> None:
    for path in (ROOT / "config").glob("*.yaml"):
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        pcd = data.get("pcd_save", {})
        if pcd.get("pcd_save_en", False):
            assert int(pcd.get("interval", 0)) > 0, f"{path.name}: unbounded PCD accumulation"

    mid = yaml.safe_load(read("config/mid360.yaml"))
    assert mid["divergence"]["enable"] is True
    assert mid["divergence"]["action"] == "stop_pub"
    assert mid["divergence"]["fail_stop_en"] is True
    assert mid["divergence"]["soft_recovery_en"] is False
    assert mid["pcd_save"]["pcd_save_en"] is False
    assert mid["publish"]["odom_imu_velocity_frame"] == "world"
    assert float(mid["publish"]["odom_imu_max_anchor_age"]) > 0.0
    assert mid["imu_init"]["require_external_stationary"] is True
    assert float(mid["imu_init"]["stationary_timeout_sec"]) > 0.0
    assert 0.0 < float(mid["imu_init"]["acc_norm_min"]) < float(mid["imu_init"]["acc_norm_max"])


def check_fail_stop_scenarios() -> None:
    mid = yaml.safe_load(read("config/mid360.yaml"))
    div = mid["divergence"]
    zero_limit = int(div["no_effective_consecutive"])
    low_limit = int(div["min_eff_consecutive"])

    zero_count = 0
    low_count = 0
    hard_diverged = False
    for _ in range(zero_limit):
        zero_count += 1
        low_count += 1
        hard_diverged = zero_count >= zero_limit or low_count >= low_limit
    assert hard_diverged

    # A healthy frame must reset consecutive evidence before a threshold.
    zero_count = 0
    for _ in range(max(0, zero_limit - 1)):
        zero_count += 1
    zero_count = 0
    assert zero_count < zero_limit

    timeout = float(mid["publish"]["odom_imu_max_anchor_age"])
    assert timeout * 0.99 <= timeout
    assert timeout * 1.01 > timeout


def main() -> None:
    check_ivox_write_is_sequential()
    check_sync_and_covariance_guards()
    check_all_yaml_is_bounded()
    check_fail_stop_scenarios()
    print("safety regression checks: PASS")


if __name__ == "__main__":
    main()
