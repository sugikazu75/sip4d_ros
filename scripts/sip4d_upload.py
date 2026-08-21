#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SIP4D へ ZIP をアップロードする。"""
import argparse

import os
import sys

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")
)

from sip4d_ros.core.upload import upload_zip_to_sip4d


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--file", "-f", required=True, help="アップロードする ZIP")
    args = parser.parse_args()
    return 0 if upload_zip_to_sip4d(args.file) else 1


if __name__ == "__main__":
    sys.exit(main())
