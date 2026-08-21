#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""収集からアップロードまでを一定間隔で回し続ける常時運用ノード。

    rosrun sip4d_ros sip4d_pipeline.py _task:=imu _profile:=imu \
        _upload_interval_sec:=3600

一定時間ぶんを 1 つの capture にまとめ、pack -> validate -> upload する。
検証で ERROR が出たものはアップロードしない。
"""
import datetime
import os
import shutil
import sys
import threading

import rospy

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")
)

from sip4d_ros.core import profile as profile_mod  # noqa: E402
from sip4d_ros.core.pack import PackError, pack  # noqa: E402
from sip4d_ros.core.upload import upload_zip_to_sip4d  # noqa: E402
from sip4d_ros.core.validator import validate  # noqa: E402

from sip4d_collect import BUILDERS  # noqa: E402


def timestamped_dir(base):
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    return os.path.join(base, "capture_%s" % stamp)


class Pipeline(object):
    def __init__(self):
        self.task = rospy.get_param("~task", "imu")
        if self.task not in BUILDERS:
            raise ValueError(
                "~task は %s のいずれか: %r" % ("/".join(sorted(BUILDERS)), self.task)
            )
        self.profile = profile_mod.load(rospy.get_param("~profile", self.task))
        self.work_dir = rospy.get_param("~work_dir", "/tmp/sip4d_pipeline")
        self.interval = float(rospy.get_param("~upload_interval_sec", 3600.0))
        self.keep_captures = bool(rospy.get_param("~keep_captures", False))
        self.dry_run = bool(rospy.get_param("~dry_run", False))
        os.makedirs(self.work_dir, exist_ok=True)

        # 送信が長引いても収集を止めないよう、1 周ぶんずつ別スレッドで送る
        self._cycle_lock = threading.Lock()

        self.collector = BUILDERS[self.task](
            timestamped_dir(self.work_dir),
            # 常時運用なので途絶で勝手に終了させない
            timeout=float("inf"),
        )
        rospy.loginfo(
            "pipeline: task=%s profile=%s 間隔=%.0f秒 dry_run=%s",
            self.task,
            self.profile.name,
            self.interval,
            self.dry_run,
        )
        rospy.Timer(rospy.Duration(self.interval), self._on_cycle)

    def _on_cycle(self, _event):
        if not self._cycle_lock.acquire(False):
            rospy.logwarn("前回のアップロードがまだ終わっていない。今回は見送る")
            return
        try:
            done_dir, done_num = self.collector.rotate(timestamped_dir(self.work_dir))
        except Exception as exc:  # noqa: BLE001
            self._cycle_lock.release()
            rospy.logerr("capture の切り替えに失敗した: %s", exc)
            return
        threading.Thread(
            target=self._ship, args=(done_dir, done_num), daemon=True
        ).start()

    def _ship(self, capture_dir, record_num):
        try:
            if not record_num:
                rospy.logwarn("収集できたレコードが 0 件。送信を見送る")
                self._cleanup(capture_dir)
                return
            result = pack(capture_dir, self.profile, output_dir=self.work_dir)
            report = validate(result.path)
            if report.errors:
                rospy.logerr(
                    "規格違反のため送信しない (%d 件): %s",
                    len(report.errors),
                    report.errors[0],
                )
                return
            if self.dry_run:
                rospy.loginfo("dry_run: %s は送信しない", result.path)
                return
            if upload_zip_to_sip4d(result.path):
                rospy.loginfo("uploaded: %s (%d 地物)", result.path, result.feature_num)
                os.remove(result.path)
                self._cleanup(capture_dir)
            else:
                rospy.logerr("アップロードに失敗した。%s は残す", result.path)
        except (PackError, ValueError, OSError) as exc:
            rospy.logerr("送信処理に失敗した: %s", exc)
        finally:
            self._cycle_lock.release()

    def _cleanup(self, capture_dir):
        if self.keep_captures:
            return
        shutil.rmtree(capture_dir, ignore_errors=True)

    def finish(self):
        self.collector.finish()


def main():
    rospy.init_node("sip4d_pipeline", anonymous=True)
    try:
        pipeline = Pipeline()
    except (ValueError, profile_mod.ProfileError) as exc:
        rospy.logfatal("%s", exc)
        return 1
    try:
        rospy.spin()
    except (KeyboardInterrupt, rospy.ROSInterruptException):
        rospy.loginfo("Shutting down...")
    finally:
        pipeline.finish()
    return 0


if __name__ == "__main__":
    sys.exit(main())
