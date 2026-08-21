#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""capture とプロファイルから SIP4D-ZIP を生成する。"""
import argparse

import os
import sys

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")
)

from sip4d_ros.core import profile as profile_mod
from sip4d_ros.core.pack import pack


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", help="capture ディレクトリ")
    parser.add_argument(
        "--profile",
        "-p",
        required=True,
        help="プロファイル名またはYAMLパス (同梱: %s)"
        % ", ".join(profile_mod.available()),
    )
    parser.add_argument("--output", "-o", help="出力先の ZIP パス")
    parser.add_argument(
        "--output-dir",
        "-d",
        default=".",
        help="--output 未指定時の出力先ディレクトリ",
    )
    args = parser.parse_args()

    prof = profile_mod.load(args.profile)
    result = pack(args.capture, prof, args.output, args.output_dir)
    print("packed  : %s" % result.path)
    print("features: %d" % result.feature_num)
    if result.max_segments:
        print("segments: %d (最大)" % result.max_segments)
    if result.skipped_no_position:
        print("skipped : %d 件を測位なしで除外" % result.skipped_no_position)
    return 0


if __name__ == "__main__":
    sys.exit(main())
