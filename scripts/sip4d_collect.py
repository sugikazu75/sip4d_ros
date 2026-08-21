#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS トピックから capture ディレクトリを作る収集ノード。

    rosrun sip4d_ros sip4d_collect.py _task:=drone_images _output:=/tmp/cap1

タスクごとに購読するトピックとサンプリング判定だけが違う。SIP4D-ZIP の
規約はここには無く、pack 側 (ROS 非依存) が持つ。
"""
import os
import sys

import rospy

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")
)

from sip4d_ros.collectors.image_gps import ImageGpsCollector  # noqa: E402
from sip4d_ros.collectors.imu import ImuCollector  # noqa: E402


def build_drone_images(output_dir, timeout):
    return ImageGpsCollector(
        output_dir,
        image_topic=rospy.get_param("~image_topic", "/stereo/right/image_raw"),
        gps_topic=rospy.get_param("~gps_topic", "/gps/fix"),
        odom_topic=rospy.get_param("~odom_topic", "/odom"),
        gps_distance_threshold=rospy.get_param("~gps_distance_threshold", 20.0),
        heading_threshold=rospy.get_param("~heading_threshold", 20.0),
        match_tolerance=rospy.get_param("~match_tolerance", 0.5),
        jpeg_quality=rospy.get_param("~jpeg_quality", 85),
        timeout=timeout,
    )


def build_imu(output_dir, timeout):
    return ImuCollector(
        output_dir,
        topic=rospy.get_param("~topic", "/imu"),
        msg_type=rospy.get_param("~msg_type", "sensor_msgs/Imu"),
        interval_sec=rospy.get_param("~interval_sec", 0.05),
        window_sec=rospy.get_param("~window_sec", 60.0),
        timeout=timeout,
    )


BUILDERS = {
    "drone_images": build_drone_images,
    "imu": build_imu,
}


def main():
    rospy.init_node("sip4d_collect", anonymous=True)
    task = rospy.get_param("~task", "drone_images")
    if task not in BUILDERS:
        rospy.logfatal("~task は %s のいずれか: %r", "/".join(sorted(BUILDERS)), task)
        return 1
    output_dir = rospy.get_param("~output", "/tmp/sip4d_capture")
    timeout = rospy.get_param("~timeout", 5.0)

    collector = BUILDERS[task](output_dir, timeout)
    try:
        rospy.spin()
    except (KeyboardInterrupt, rospy.ROSInterruptException):
        rospy.loginfo("Shutting down...")
    finally:
        try:
            collector.finish()
        except Exception as exc:  # noqa: BLE001
            rospy.logerr("capture の書き出しに失敗した: %s", exc)
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
