#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SIP4D への HTTPS アップロード。

認証情報は環境変数を優先し、無ければリポジトリ直下の userdata.json を見る。
"""
import json
import os

import requests

USERDATA_NAME = "userdata.json"


def _repo_root():
    # src/sip4d_ros/core/upload.py -> リポジトリ直下
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.normpath(os.path.join(here, "..", "..", ".."))


def userdata_from_file(path=None):
    path = path or os.path.join(_repo_root(), USERDATA_NAME)
    try:
        with open(path, encoding="utf-8") as fp:
            doc = json.load(fp)
        return doc["user"], doc["passwd"], doc["path"]
    except (IOError, OSError, ValueError, KeyError) as exc:
        print("Failed to load %s: %s" % (path, exc))
        return None, None, None


def userdata_from_env():
    return (
        os.environ.get("SIP4D_UPLOAD_USER"),
        os.environ.get("SIP4D_UPLOAD_PASSWD"),
        os.environ.get("SIP4D_UPLOAD_URL"),
    )


def resolve_userdata():
    user, passwd, path = userdata_from_env()
    if user:
        return user, passwd, path
    return userdata_from_file()


def upload_zip_to_sip4d(filename):
    """アップロードして成否を返す。"""
    user, passwd, path = resolve_userdata()
    if not user:
        print("No user data found. Set the environment variables or provide a file.")
        return False

    with requests.Session() as session:
        with open(filename, "rb") as fp:
            response = session.post(
                path,
                auth=(user, passwd),
                files={"zip_file": fp},
                headers={"Connection": "close"},
            )
    if response.status_code != 200:
        print("cannot establish the connection, {}".format(response.status_code))
        return False
    print("succeeded to upload")
    return True
