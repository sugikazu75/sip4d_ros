#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""後方互換のための委譲。中身は sip4d_ros.core.upload にある。"""
import argparse

import os
import sys

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")
)

from sip4d_ros.core.upload import upload_zip_to_sip4d

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--file", "-f")
    args = parser.parse_args()
    sys.exit(0 if upload_zip_to_sip4d(args.file) else 1)
