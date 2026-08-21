#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""カメラ画像と GPS を突き合わせて capture に書き出す収集器。

一定距離動くか一定角度向きが変わったときだけ 1 枚採る。測位できていない
フレームは捨てる — 既定座標で埋めると実在しない地点のデータを配信する
ことになるため。
"""
import cv2
import rospy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, NavSatFix

from ..core.record import Record
from .base import CollectorNode, SamplingGate, TimeSeries, heading_from_quaternion


class ImageGpsCollector(CollectorNode):
    task = "drone_images"

    def __init__(
        self,
        output_dir,
        image_topic="/stereo/right/image_raw",
        gps_topic="/gps/fix",
        odom_topic="/odom",
        gps_distance_threshold=20.0,
        heading_threshold=20.0,
        match_tolerance=0.5,
        jpeg_quality=85,
        timeout=5.0,
    ):
        super(ImageGpsCollector, self).__init__(
            output_dir,
            timeout=timeout,
            source={
                "image_topic": image_topic,
                "gps_topic": gps_topic,
                "odom_topic": odom_topic,
                "gps_distance_threshold": gps_distance_threshold,
                "heading_threshold": heading_threshold,
                "jpeg_quality": jpeg_quality,
            },
        )
        self.bridge = CvBridge()
        self.gps = TimeSeries()
        self.odom = TimeSeries()
        self.gate = SamplingGate(gps_distance_threshold, heading_threshold)
        self.match_tolerance = float(match_tolerance)
        self.jpeg_quality = int(jpeg_quality)

        self.skipped_no_gps = 0
        self.skipped_no_heading = 0

        rospy.Subscriber(image_topic, Image, self.image_callback, queue_size=10)
        rospy.Subscriber(gps_topic, NavSatFix, self.gps_callback, queue_size=50)
        rospy.Subscriber(odom_topic, Odometry, self.odom_callback, queue_size=50)
        rospy.loginfo(
            "sampling: %.1fm もしくは %.1f度ごとに 1 枚",
            gps_distance_threshold,
            heading_threshold,
        )

    def gps_callback(self, msg):
        # NavSatStatus.STATUS_NO_FIX == -1。測位できていない値は捨てる。
        if msg.status.status < 0:
            return
        if msg.latitude != msg.latitude or msg.longitude != msg.longitude:  # NaN
            return
        self.gps.add(msg.header.stamp.to_sec(), (msg.latitude, msg.longitude))

    def odom_callback(self, msg):
        self.odom.add(
            msg.header.stamp.to_sec(),
            heading_from_quaternion(msg.pose.pose.orientation),
        )

    def image_callback(self, msg):
        try:
            self.touch()
            stamp = msg.header.stamp.to_sec()

            fix = self.gps.nearest(stamp, self.match_tolerance)
            if fix is None:
                self.skipped_no_gps += 1
                return
            heading = self.odom.nearest(stamp, self.match_tolerance)
            if heading is None:
                self.skipped_no_heading += 1
                return

            lat, lon = float(fix[0]), float(fix[1])
            ok, distance, heading_diff = self.gate.accept(lat, lon, heading)
            if not ok:
                return

            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            encoded, buf = cv2.imencode(
                ".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality]
            )
            if not encoded:
                rospy.logwarn("JPEG エンコードに失敗した seq=%d", msg.header.seq)
                return

            filename = "image_%06d.jpg" % msg.header.seq
            rel = self.writer.add_file(filename, buf.tobytes())
            self.emit(
                Record(
                    t=stamp,
                    lat=lat,
                    lon=lon,
                    attrs={"filename": filename, "heading": round(heading, 6)},
                    files=[rel],
                )
            )
            rospy.loginfo(
                "%s (%.6f, %.6f) distance=%.1fm heading=%.1fdeg (diff %.1fdeg)",
                filename,
                lat,
                lon,
                distance,
                heading,
                heading_diff,
            )
        except Exception as exc:  # noqa: BLE001 - bag 再生を止めない
            rospy.logerr("Error processing image: %s", exc)

    def finish(self):
        if self.skipped_no_gps:
            rospy.logwarn(
                "%d 枚を測位なしで除外 (許容 %.2fs)",
                self.skipped_no_gps,
                self.match_tolerance,
            )
        if self.skipped_no_heading:
            rospy.logwarn(
                "%d 枚を姿勢なしで除外 (許容 %.2fs)",
                self.skipped_no_heading,
                self.match_tolerance,
            )
        super(ImageGpsCollector, self).finish()
