#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""収集ノードの共通部。

ROS に依存するのはこのパッケージだけ。収集器は capture を書き出すところまでが
責務で、SIP4D-ZIP の規約は一切知らない。
"""
import bisect
import math
import os
import threading

import rospy

from ..core.capture import CaptureWriter


class TimeSeries(object):
    """時刻でソートされた観測列。最近傍を二分探索で引く。

    元の実装は秒単位の線形探索で、同じ秒の中では最初に見つかったものを
    返していた。ここでは許容誤差を超えたら None を返して呼び出し側に
    「対応する観測が無い」ことを伝える。
    """

    def __init__(self):
        self._times = []
        self._values = []

    def __len__(self):
        return len(self._times)

    def add(self, t, value):
        index = bisect.bisect_right(self._times, t)
        self._times.insert(index, t)
        self._values.insert(index, value)

    def nearest(self, t, tolerance):
        if not self._times:
            return None
        index = bisect.bisect_left(self._times, t)
        candidates = []
        if index < len(self._times):
            candidates.append(index)
        if index > 0:
            candidates.append(index - 1)
        best = min(candidates, key=lambda i: abs(self._times[i] - t))
        if abs(self._times[best] - t) > tolerance:
            return None
        return self._values[best]

    def drop_before(self, t):
        index = bisect.bisect_left(self._times, t)
        if index:
            del self._times[:index]
            del self._values[:index]


class SamplingGate(object):
    """一定距離動くか一定角度向きが変わったときだけ通す。"""

    def __init__(self, distance_threshold, heading_threshold):
        self.distance_threshold = float(distance_threshold)
        self.heading_threshold = float(heading_threshold)
        self._last_position = None
        self._last_heading = None

    def distance_from_last(self, lat, lon):
        if self._last_position is None:
            return float("inf")
        lat1, lon1 = self._last_position
        lat_diff = (lat - lat1) * 111000.0
        lon_diff = (lon - lon1) * 111000.0 * math.cos(math.radians(lat))
        return math.sqrt(lat_diff**2 + lon_diff**2)

    def heading_diff_from_last(self, heading):
        if self._last_heading is None or heading is None:
            return float("inf")
        diff = abs(heading - self._last_heading)
        return 360.0 - diff if diff > 180.0 else diff

    def accept(self, lat, lon, heading):
        """通すべきか判定し、(可否, 距離, 方位差) を返す。"""
        distance = self.distance_from_last(lat, lon)
        heading_diff = self.heading_diff_from_last(heading)
        first = self._last_position is None or self._last_heading is None
        ok = first or (
            distance >= self.distance_threshold
            or heading_diff >= self.heading_threshold
        )
        if ok:
            self._last_position = (lat, lon)
            self._last_heading = heading
        return ok, distance, heading_diff


def heading_from_quaternion(q):
    """クォータニオンから真北を 0 度とする時計回りの方位角(度)を出す。"""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (90.0 - math.degrees(yaw)) % 360.0


class CollectorNode(object):
    """capture を書き出す収集ノードの土台。

    データが一定時間途絶えたら bag 再生が終わったとみなして自分で終了する。
    """

    task = "unknown"

    def __init__(self, output_dir, timeout=5.0, source=None):
        self.output_dir = output_dir
        self.source = dict(source or {})
        self._writer_lock = threading.Lock()
        self.writer = CaptureWriter(output_dir, task=self.task, source=self.source)
        self.timeout = float(timeout)
        self._last_data_time = None
        self._shutting_down = False
        self._closed = False
        self.record_num = 0
        rospy.Timer(rospy.Duration(1.0), self._check_timeout)
        rospy.loginfo("capture: %s", os.path.abspath(output_dir))

    def touch(self):
        self._last_data_time = rospy.get_time()

    def _check_timeout(self, _event):
        if self._last_data_time is None or self._shutting_down:
            return
        if rospy.get_time() - self._last_data_time > self.timeout:
            rospy.loginfo(
                "No data for %.1fs - playback finished, shutting down...", self.timeout
            )
            self._shutting_down = True
            rospy.signal_shutdown("collection complete")

    def emit(self, record):
        with self._writer_lock:
            self.writer.append(record)
            self.record_num += 1

    def flush_pending(self):
        """溜めている途中のデータを書き出す。必要な収集器が上書きする。"""

    def rotate(self, next_dir):
        """いまの capture を閉じて次を開き、閉じたディレクトリと件数を返す。

        常時運用で「一定時間ぶんを 1 つの capture にまとめて送る」ために使う。
        書き出し中にコールバックが来ても壊れないようロックで守る。
        """
        self.flush_pending()
        with self._writer_lock:
            self.writer.close()
            done_dir, done_num = self.output_dir, self.record_num
            self.output_dir = next_dir
            self.writer = CaptureWriter(next_dir, task=self.task, source=self.source)
            self.record_num = 0
        return done_dir, done_num

    def finish(self):
        """shutdown 時に必ず呼ぶ。派生クラスは残りを吐き出してから super()。"""
        with self._writer_lock:
            if self._closed:
                return
            self._closed = True
            self.writer.close()
        rospy.loginfo("collected %d records -> %s", self.record_num, self.output_dir)
