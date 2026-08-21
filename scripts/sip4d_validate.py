#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SIP4D-ZIP が規格 (JSA-S1016:2023) を満たすか検査する。"""
import os
import sys

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")
)

from sip4d_ros.core.validator import main

if __name__ == "__main__":
    sys.exit(main())
