#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""bag ファイルのカメラ画像を SIP4D-ZIP (JSA-S1016:2023) に変換する。

ROS トピックから画像と GPS / オドメトリを受け取り、一定距離または方位変化
ごとに 1 枚サンプリングして、規格準拠の SIP4D-ZIP を出力する。

画像の格納方法は ~attachment_mode で選ぶ:
  embed  (既定) JPEG を base64 分割して地物の属性に埋め込む。
                imu_data_embed.py と同じ data_type / seg_num / encoded_data_segN 形式。
  icon        PNG に変換してアイコンファイル + 凡例ファイルとして格納する。
                規格 6.2 ④ / 6.6 に沿った唯一の「画像ファイルのまま入れる」方法。
  none        撮影地点の GeoJSON だけを出力する。
"""
import bisect
import math
import os
import shutil
import sys

import rospy
import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, NavSatFix
from nav_msgs.msg import Odometry

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")
)

from sip4d_ros.core.builder import Column, Sip4dZipBuilder, jst_string  # noqa: E402
from sip4d_ros.core.payload import (  # noqa: E402
    binary_columns,
    binary_properties,
    segments_needed,
)

ATTACHMENT_MODES = ("embed", "icon", "none")


class Bag2SIP4DConverter(object):
    def __init__(
        self,
        output_dir="/tmp/sip4d_output",
        gps_distance_threshold=20.0,
        heading_threshold=20.0,
        timeout=5.0,
        attachment_mode="embed",
        provider_code="082",
        info_code="99-999-99",
        train_flag=None,
        testflg="試験",
        disaster_name="-",
        match_tolerance=0.5,
        jpeg_quality=85,
        icon_size=64,
    ):
        if attachment_mode not in ATTACHMENT_MODES:
            raise ValueError(
                "~attachment_mode は %s のいずれか" % "/".join(ATTACHMENT_MODES)
            )
        self.output_dir = output_dir
        self.work_dir = os.path.join(output_dir, "work")
        os.makedirs(self.work_dir, exist_ok=True)

        self.attachment_mode = attachment_mode
        self.provider_code = provider_code
        self.info_code = info_code
        self.train_flag = train_flag
        self.testflg = testflg
        self.disaster_name = disaster_name
        self.match_tolerance = float(match_tolerance)
        self.jpeg_quality = int(jpeg_quality)
        self.icon_size = int(icon_size)

        self.bridge = CvBridge()
        self.images = []

        # 時刻でソート済みの観測列。二分探索で最近傍を引く。
        self.gps_times, self.gps_values = [], []
        self.odom_times, self.odom_values = [], []

        self.last_gps_position = None
        self.last_heading = None
        self.gps_distance_threshold = float(gps_distance_threshold)
        self.heading_threshold = float(heading_threshold)

        self.skipped_no_gps = 0
        self.skipped_no_heading = 0

        self.timeout = float(timeout)
        self.last_data_time = None
        self.shutdown_event = False

        rospy.Subscriber("/stereo/right/image_raw", Image, self.image_callback)
        rospy.Subscriber("/gps/fix", NavSatFix, self.gps_callback)
        rospy.Subscriber("/odom", Odometry, self.odom_callback)
        rospy.Timer(rospy.Duration(1.0), self._timeout_check)

        rospy.loginfo("Bag2SIP4DConverter initialized")
        rospy.loginfo("Output directory: %s", output_dir)
        rospy.loginfo("Attachment mode: %s", attachment_mode)
        rospy.loginfo(
            "Sampling threshold: distance %.1fm OR heading %.1fdeg",
            self.gps_distance_threshold,
            self.heading_threshold,
        )
        rospy.loginfo("Timeout (no data): %.1f seconds", self.timeout)

    # -- 近傍検索 ---------------------------------------------------------

    @staticmethod
    def _nearest(times, values, stamp, tolerance):
        """stamp に最も近い観測を返す。tolerance を超えていれば None。"""
        if not times:
            return None
        index = bisect.bisect_left(times, stamp)
        candidates = []
        if index < len(times):
            candidates.append(index)
        if index > 0:
            candidates.append(index - 1)
        best = min(candidates, key=lambda i: abs(times[i] - stamp))
        if abs(times[best] - stamp) > tolerance:
            return None
        return values[best]

    def _calculate_gps_distance(self, lat, lon):
        if self.last_gps_position is None:
            return float("inf")
        lat1, lon1 = self.last_gps_position
        lat_diff = (lat - lat1) * 111000.0
        lon_diff = (lon - lon1) * 111000.0 * math.cos(math.radians(lat))
        return math.sqrt(lat_diff**2 + lon_diff**2)

    def _calculate_heading_diff(self, heading):
        if self.last_heading is None or heading is None:
            return float("inf")
        diff = abs(heading - self.last_heading)
        return 360.0 - diff if diff > 180.0 else diff

    # -- コールバック -----------------------------------------------------

    def _timeout_check(self, event):
        if self.last_data_time is None:
            return
        if (
            rospy.get_time() - self.last_data_time > self.timeout
            and not self.shutdown_event
        ):
            rospy.loginfo(
                "No data for %.1fs - bag playback finished, shutting down...",
                self.timeout,
            )
            self.shutdown_event = True
            rospy.signal_shutdown("Bag playback complete, generating SIP4D-ZIP")

    def gps_callback(self, msg):
        stamp = msg.header.stamp.to_sec()
        # NavSatStatus.STATUS_NO_FIX == -1。測位できていない値は捨てる。
        if msg.status.status < 0:
            return
        if math.isnan(msg.latitude) or math.isnan(msg.longitude):
            return
        index = bisect.bisect_right(self.gps_times, stamp)
        self.gps_times.insert(index, stamp)
        self.gps_values.insert(index, (msg.latitude, msg.longitude, msg.altitude))

    def odom_callback(self, msg):
        stamp = msg.header.stamp.to_sec()
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        # 真北を 0 度とする時計回りの方位角に直す
        heading = (90.0 - math.degrees(yaw)) % 360.0
        index = bisect.bisect_right(self.odom_times, stamp)
        self.odom_times.insert(index, stamp)
        self.odom_values.insert(index, heading)

    def image_callback(self, msg):
        try:
            self.last_data_time = rospy.get_time()
            stamp = msg.header.stamp.to_sec()

            gps = self._nearest(
                self.gps_times, self.gps_values, stamp, self.match_tolerance
            )
            if gps is None:
                # 既定座標で埋めると実在しない地点のデータを配信することになる。
                self.skipped_no_gps += 1
                return
            lat, lon = float(gps[0]), float(gps[1])

            heading = self._nearest(
                self.odom_times, self.odom_values, stamp, self.match_tolerance
            )
            if heading is None:
                self.skipped_no_heading += 1
                return

            distance = self._calculate_gps_distance(lat, lon)
            heading_diff = self._calculate_heading_diff(heading)
            if self.last_gps_position is not None and self.last_heading is not None:
                if (
                    distance < self.gps_distance_threshold
                    and heading_diff < self.heading_threshold
                ):
                    return

            self.last_gps_position = (lat, lon)
            self.last_heading = heading

            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            seq = msg.header.seq
            self.images.append(
                {
                    "filename": "image_%06d.jpg" % seq,
                    "timestamp": jst_string(stamp),
                    "epoch": stamp,
                    "seq": seq,
                    "lat": lat,
                    "lon": lon,
                    "heading": heading,
                    "image": cv_image,
                }
            )
            rospy.loginfo(
                "Image %d at (%.6f, %.6f) distance=%.1fm "
                "heading=%.1fdeg (diff %.1fdeg)",
                seq,
                lat,
                lon,
                distance,
                heading,
                heading_diff,
            )
        except Exception as exc:  # noqa: BLE001 - bag 再生を止めないため
            rospy.logerr("Error processing image: %s", exc)

    # -- 出力 -------------------------------------------------------------

    def _encode_jpeg(self, cv_image):
        ok, buf = cv2.imencode(
            ".jpg", cv_image, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality]
        )
        if not ok:
            raise RuntimeError("JPEG エンコードに失敗した")
        return buf.tobytes()

    def _encode_png(self, cv_image):
        ok, buf = cv2.imencode(".png", cv_image)
        if not ok:
            raise RuntimeError("PNG エンコードに失敗した")
        return buf.tobytes()

    def _build_note(self):
        return (
            "(1) 目的: ドローン搭載カメラの斜め写真と撮影地点を災害対応機関で共有する。\n"
            "(2) 作成方法: ROS の /stereo/right/image_raw を /gps/fix および /odom と"
            "時刻同期し、GPS が %.0fm 移動するか方位が %.0f度変化するごとに 1 枚抽出した。\n"
            "(3) 更新頻度: 飛行 1 回につき 1 ファイル。\n"
            "(4) 用語: heading は真北を 0 度とする時計回りの方位角(度)。%s"
            % (
                self.gps_distance_threshold,
                self.heading_threshold,
                self._attachment_note(),
            )
        )

    def _attachment_note(self):
        if self.attachment_mode == "embed":
            return (
                "encoded_data_segN は JPEG 画像を base64 化し 2000 文字ごとに"
                "分割したもので、seg_num 個を順に連結して復号すると元の画像に戻る。"
            )
        if self.attachment_mode == "icon":
            return (
                "画像は凡例ファイルが参照するアイコンファイル(PNG)として"
                "同梱している。filename 属性が対応するアイコン名を示す。"
            )
        return "画像本体は含まず、撮影地点と方位のみを収録している。"

    def create_zip(self):
        if not self.images:
            rospy.logwarn("No images captured")
            return None

        self.images.sort(key=lambda item: item["epoch"])
        builder = Sip4dZipBuilder(
            title="ドローン斜め写真画像",
            note=self._build_note(),
            provider_code=self.provider_code,
            code=self.info_code,
            category="画像・動画",
            tags=["ドローン", "空撮", "斜め写真", "drone"],
            train_flag=self.train_flag,
            author_name="東京大学 情報システム工学研究室",
            author_email="k-okada@jsk.imi.i.u-tokyo.ac.jp",
            disaster_name=self.disaster_name,
            openflg="一般公開可能",
            testflg=self.testflg,
            license_id="cc-zero",
            credit=["東京大学 情報システム工学研究室"],
            # 観測データなので information_date は最後の撮影時刻
            information_date=self.images[-1]["epoch"],
        )

        columns = [
            Column("filename", "ファイル名", "画像ファイル名"),
            Column(
                "heading",
                "方位角",
                "カメラの方位角(0=北, 90=東, 180=南, 270=西)",
                type_="Double",
            ),
            Column("timestamp", "撮影日時", "撮影日時(日本標準時)", type_="Datetime"),
        ]

        payloads = {}
        if self.attachment_mode == "embed":
            for item in self.images:
                payloads[item["filename"]] = self._encode_jpeg(item["image"])
            max_seg = max(segments_needed(len(data)) for data in payloads.values())
            columns += binary_columns(max_seg)
            rospy.loginfo(
                "Embedding %d images as base64 (max %d segments)",
                len(payloads),
                max_seg,
            )
        elif self.attachment_mode == "icon":
            for item in self.images:
                name = os.path.splitext(item["filename"])[0] + ".png"
                payloads[name] = self._encode_png(item["image"])

        layer = builder.new_layer(
            "ドローン撮影地点", columns, updated=self.images[-1]["epoch"]
        )

        classes = []
        for item in self.images:
            props = {
                "filename": item["filename"],
                "heading": round(item["heading"], 6),
                "timestamp": item["timestamp"],
            }
            if self.attachment_mode == "embed":
                props.update(
                    binary_properties(
                        None,
                        data=payloads[item["filename"]],
                        name=item["filename"],
                        mime="image/jpeg",
                    )
                )
            elif self.attachment_mode == "icon":
                name = os.path.splitext(item["filename"])[0] + ".png"
                builder.add_icon(name, payloads[name])
                classes.append(
                    {
                        "title": item["timestamp"],
                        "value": item["filename"],
                        "point_type": "icon",
                        "icon": name,
                        "size": self.icon_size,
                    }
                )
            layer.add_point(item["lon"], item["lat"], props)

        if self.attachment_mode == "icon":
            layer.style = {
                "num_class": len(classes),
                "type": "point",
                "note": "撮影画像そのものをアイコンとして表示する",
                "column": "filename",
                "classes": classes,
            }

        zip_path = os.path.join(self.output_dir, builder.default_zip_name())
        builder.build(zip_path)
        rospy.loginfo("Created: %s (%d bytes)", zip_path, os.path.getsize(zip_path))
        rospy.loginfo("Total images: %d", len(self.images))
        if self.skipped_no_gps:
            rospy.logwarn(
                "Skipped %d images without a matching GPS fix " "(within %.2fs)",
                self.skipped_no_gps,
                self.match_tolerance,
            )
        if self.skipped_no_heading:
            rospy.logwarn(
                "Skipped %d images without matching odometry " "(within %.2fs)",
                self.skipped_no_heading,
                self.match_tolerance,
            )
        return zip_path

    def cleanup(self):
        if os.path.exists(self.work_dir):
            shutil.rmtree(self.work_dir)


def main():
    rospy.init_node("bag2sip4d_converter", anonymous=True)
    converter = Bag2SIP4DConverter(
        output_dir=rospy.get_param("~output_dir", "/tmp/sip4d_output"),
        gps_distance_threshold=rospy.get_param("~gps_distance_threshold", 20.0),
        heading_threshold=rospy.get_param("~heading_threshold", 20.0),
        timeout=rospy.get_param("~timeout", 5.0),
        attachment_mode=rospy.get_param("~attachment_mode", "embed"),
        provider_code=rospy.get_param("~provider_code", "082"),
        info_code=rospy.get_param("~info_code", "99-999-99"),
        train_flag=rospy.get_param("~train_flag", None) or None,
        testflg=rospy.get_param("~testflg", "試験"),
        disaster_name=rospy.get_param("~disaster_name", "-"),
        match_tolerance=rospy.get_param("~match_tolerance", 0.5),
        jpeg_quality=rospy.get_param("~jpeg_quality", 85),
        icon_size=rospy.get_param("~icon_size", 64),
    )
    try:
        rospy.spin()
    except (KeyboardInterrupt, rospy.ROSInterruptException):
        rospy.loginfo("Shutting down...")
    finally:
        try:
            if converter.create_zip():
                rospy.loginfo("SIP4D-ZIP creation succeeded")
            else:
                rospy.logwarn("No images captured, nothing to upload")
        except Exception as exc:  # noqa: BLE001
            rospy.logerr("SIP4D-ZIP creation failed: %s", exc)
        converter.cleanup()


if __name__ == "__main__":
    main()
