#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SIP4D-ZIP に埋め込まれた実体を取り出す (受信側)。"""
import argparse

import os
import sys

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")
)

from sip4d_ros.core.unpack import unpack


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("zipfile", help="SIP4D-ZIP ファイル")
    parser.add_argument("output_dir", help="取り出し先ディレクトリ")
    args = parser.parse_args()

    results = unpack(args.zipfile, args.output_dir)
    if not results:
        print("埋め込まれた実体はありませんでした")
        return 0
    for item in results:
        print(
            "  %-28s %-26s %-20s %8d B"
            % (
                os.path.basename(item.path),
                item.mime or "-",
                item.schema or "-",
                item.size,
            )
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
