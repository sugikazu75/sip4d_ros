#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""IMU の加速度を一定時間ぶん貯めて CSV 1 本として capture に書き出す収集器。

配列を JSON にして属性へ直接埋めるのをやめ、テキストファイルとして
書き出すことで、画像とまったく同じ「files を base64 で埋める」経路に乗る。
CSV のヘッダ行がそのままペイロードの自己記述になる。
"""
import threading

import rospy
from roslib.message import get_message_class

from ..core.builder import jst_string, to_jst
from ..core.record import Record
from .base import CollectorNode

CSV_HEADER = "t,acc_x,acc_y,acc_z"


def csv_timestamp(t):
    """CSV 用の日本標準時。ミリ秒まで持たせる。

    規格が 'YYYY-MM-DDThh:mm:ss' を要求するのは地物の属性値 (表2 項番8) で、
    添付ファイルの中身には及ばない。20Hz のサンプルを秒精度で書くと
    同じ秒のサンプルが区別できなくなるため、ここでは切り捨てない。
    """
    return to_jst(t).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3]


def extract_acceleration(msg):
    """sensor_msgs/Imu と spinal/Imu の両方から加速度を取り出す。"""
    linear = getattr(msg, "linear_acceleration", None)
    if linear is not None:
        return float(linear.x), float(linear.y), float(linear.z)
    acc = getattr(msg, "acc", None)
    if acc is not None and len(acc) >= 3:
        return float(acc[0]), float(acc[1]), float(acc[2])
    raise TypeError("加速度を取り出せないメッセージ型: %s" % type(msg).__name__)


class ImuCollector(CollectorNode):
    task = "imu"

    def __init__(
        self,
        output_dir,
        topic="/imu",
        msg_type="sensor_msgs/Imu",
        interval_sec=0.05,
        window_sec=60.0,
        timeout=5.0,
    ):
        super(ImuCollector, self).__init__(
            output_dir,
            timeout=timeout,
            source={
                "topic": topic,
                "msg_type": msg_type,
                "interval_sec": interval_sec,
                "window_sec": window_sec,
            },
        )
        self.interval_sec = float(interval_sec)
        self.window_sec = float(window_sec)
        self._lock = threading.Lock()
        self._rows = []
        self._window_start = None
        self._last_sample = None
        self._flush_index = 0

        cls = get_message_class(msg_type)
        if cls is None:
            raise RuntimeError("Unknown message type: %s" % msg_type)
        rospy.Subscriber(topic, cls, self.imu_callback, queue_size=200)
        rospy.loginfo(
            "IMU: %s (%s) を %.0f 秒ぶんずつ %.2f 秒間隔で採る",
            topic,
            msg_type,
            self.window_sec,
            self.interval_sec,
        )

    def imu_callback(self, msg):
        try:
            self.touch()
            stamp = msg.header.stamp.to_sec()
            # 間引き。元の実装は wall clock で判定していたが、bag 再生でも
            # 同じ間隔になるようメッセージの時刻で判定する。
            if self._last_sample is not None and (
                stamp - self._last_sample < self.interval_sec
            ):
                return
            self._last_sample = stamp
            acc_x, acc_y, acc_z = extract_acceleration(msg)
            with self._lock:
                if self._window_start is None:
                    self._window_start = stamp
                self._rows.append(
                    "%s,%.4f,%.4f,%.4f" % (csv_timestamp(stamp), acc_x, acc_y, acc_z)
                )
                full = stamp - self._window_start >= self.window_sec
            if full:
                self.flush()
        except Exception as exc:  # noqa: BLE001 - bag 再生を止めない
            rospy.logerr("Error processing imu: %s", exc)

    def flush(self):
        """溜まったぶんを CSV 1 本にして 1 レコードとして書き出す。"""
        with self._lock:
            rows = self._rows
            start = self._window_start
            self._rows = []
            self._window_start = None
        if not rows:
            return
        end = self._last_sample if self._last_sample is not None else start
        self._flush_index += 1
        filename = "imu_%s_%03d.csv" % (
            jst_string(start).replace("-", "").replace(":", "").replace("T", "_"),
            self._flush_index,
        )
        body = CSV_HEADER + "\n" + "\n".join(rows) + "\n"
        rel = self.writer.add_file(filename, body.encode("utf-8"))
        self.emit(
            Record(
                t=end,
                attrs={"sample_num": len(rows)},
                files=[rel],
            )
        )
        rospy.loginfo("%s: %d サンプル", filename, len(rows))

    def flush_pending(self):
        self.flush()

    def finish(self):
        self.flush()
        super(ImuCollector, self).finish()
