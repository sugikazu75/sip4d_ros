# -*- coding: utf-8 -*-
"""収集器のうち ROS メッセージに依存しない部分を検証する。

モジュールの import に rospy が要るので、ROS の無い環境では skip する。
"""
import math

import pytest

pytest.importorskip("rospy", reason="ROS が無い環境では収集器を検証しない")

from sip4d_ros.collectors.base import (  # noqa: E402
    SamplingGate,
    TimeSeries,
    heading_from_quaternion,
)


class Quaternion(object):
    def __init__(self, x, y, z, w):
        self.x, self.y, self.z, self.w = x, y, z, w


def yaw_quaternion(yaw_rad):
    return Quaternion(0.0, 0.0, math.sin(yaw_rad / 2.0), math.cos(yaw_rad / 2.0))


# --- TimeSeries ------------------------------------------------------------


def test_timeseries_nearest_picks_closest():
    series = TimeSeries()
    for t in (10.0, 20.0, 30.0):
        series.add(t, "v%d" % t)
    assert series.nearest(19.0, 5.0) == "v20"
    assert series.nearest(21.0, 5.0) == "v20"
    assert series.nearest(10.4, 5.0) == "v10"


def test_timeseries_returns_none_beyond_tolerance():
    """許容誤差を超えたら黙って遠い値を返さない。"""
    series = TimeSeries()
    series.add(10.0, "v")
    assert series.nearest(10.4, 0.5) == "v"
    assert series.nearest(10.6, 0.5) is None
    assert TimeSeries().nearest(1.0, 1.0) is None


def test_timeseries_keeps_order_on_out_of_order_insert():
    series = TimeSeries()
    for t in (30.0, 10.0, 20.0):
        series.add(t, t)
    assert series.nearest(11.0, 2.0) == 10.0
    assert series.nearest(29.0, 2.0) == 30.0
    assert len(series) == 3


def test_timeseries_drop_before():
    series = TimeSeries()
    for t in (10.0, 20.0, 30.0):
        series.add(t, t)
    series.drop_before(25.0)
    assert len(series) == 1
    assert series.nearest(30.0, 1.0) == 30.0


# --- heading ---------------------------------------------------------------


@pytest.mark.parametrize(
    "yaw_deg, expected",
    [(0.0, 90.0), (90.0, 0.0), (180.0, 270.0), (-90.0, 180.0)],
)
def test_heading_from_quaternion(yaw_deg, expected):
    """真北 0 度・時計回りに直っているか。"""
    heading = heading_from_quaternion(yaw_quaternion(math.radians(yaw_deg)))
    assert heading == pytest.approx(expected, abs=1e-6)


def test_heading_always_in_range():
    for yaw_deg in range(-360, 361, 17):
        heading = heading_from_quaternion(yaw_quaternion(math.radians(yaw_deg)))
        assert 0.0 <= heading < 360.0


# --- SamplingGate ----------------------------------------------------------


def test_gate_accepts_first_sample():
    gate = SamplingGate(20.0, 20.0)
    ok, distance, heading_diff = gate.accept(35.0, 139.0, 0.0)
    assert ok
    assert distance == float("inf")
    assert heading_diff == float("inf")


def test_gate_rejects_when_still():
    gate = SamplingGate(20.0, 20.0)
    gate.accept(35.0, 139.0, 0.0)
    ok, _, _ = gate.accept(35.0, 139.0, 0.0)
    assert not ok


def test_gate_accepts_on_distance():
    gate = SamplingGate(20.0, 999.0)
    gate.accept(35.0, 139.0, 0.0)
    # 緯度 0.0002 度 ~= 22m
    ok, distance, _ = gate.accept(35.0002, 139.0, 0.0)
    assert ok
    assert distance == pytest.approx(22.2, abs=0.5)


def test_gate_accepts_on_heading():
    gate = SamplingGate(999.0, 20.0)
    gate.accept(35.0, 139.0, 0.0)
    ok, _, heading_diff = gate.accept(35.0, 139.0, 25.0)
    assert ok
    assert heading_diff == pytest.approx(25.0)


def test_gate_heading_wraps_around_north():
    """359 度と 1 度の差は 2 度であって 358 度ではない。"""
    gate = SamplingGate(999.0, 20.0)
    gate.accept(35.0, 139.0, 359.0)
    ok, _, heading_diff = gate.accept(35.0, 139.0, 1.0)
    assert heading_diff == pytest.approx(2.0)
    assert not ok


def test_gate_does_not_advance_reference_when_rejecting():
    """通さなかったときに基準を進めてしまうと、少しずつ動く物体を取り逃す。"""
    gate = SamplingGate(20.0, 999.0)
    gate.accept(35.0, 139.0, 0.0)
    for i in range(1, 5):
        ok, _, _ = gate.accept(35.0 + 0.00005 * i, 139.0, 0.0)
        if ok:
            break
    assert ok, "少しずつ動いても累積で閾値を超えたら通るべき"


# --- IMU -------------------------------------------------------------------


def test_extract_acceleration_supports_both_message_types():
    from sip4d_ros.collectors.imu import extract_acceleration

    class Vec(object):
        x, y, z = 1.0, 2.0, 3.0

    class SensorMsgsImu(object):
        linear_acceleration = Vec()

    class SpinalImu(object):
        acc = [4.0, 5.0, 6.0]

    assert extract_acceleration(SensorMsgsImu()) == (1.0, 2.0, 3.0)
    assert extract_acceleration(SpinalImu()) == (4.0, 5.0, 6.0)
    with pytest.raises(TypeError):
        extract_acceleration(object())


def test_csv_timestamp_keeps_milliseconds():
    """20Hz のサンプルが同じ秒に落ちて区別できなくなるのを防ぐ。"""
    from sip4d_ros.collectors.imu import csv_timestamp

    # 1514557404.405 = 2017-12-29T23:23:24.405 (JST)
    assert csv_timestamp(1514557404.405) == "2017-12-29T23:23:24.405"
    assert csv_timestamp(1514557404.461) == "2017-12-29T23:23:24.461"
    assert csv_timestamp(1514557404.405) != csv_timestamp(1514557404.461)
