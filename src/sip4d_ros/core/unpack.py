#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SIP4D-ZIP から埋め込まれた実体を取り出す (受信側)。

encoded_data_segN による分割復元は規格には無いローカル規約なので、
データを渡す相手にはこのツールも一緒に渡す必要がある。
"""
import json
import os
import zipfile

from .payload import decode_feature

META_NAME = "sip4d_zip_meta.json"


class Extracted(object):
    def __init__(self, path, mime, schema, size):
        self.path = path
        self.mime = mime
        self.schema = schema
        self.size = size


def unpack(zip_path, output_dir):
    """ZIP 内の全地物から実体を復元して output_dir に書き出す。"""
    os.makedirs(output_dir, exist_ok=True)
    results = []
    with zipfile.ZipFile(zip_path) as zf:
        names = zf.namelist()
        if META_NAME not in names:
            raise ValueError("%s が無い: %s" % (META_NAME, zip_path))
        meta = json.loads(zf.read(META_NAME).decode("utf-8"))
        for entry in meta.get("entry", []):
            geo_name = entry.get("file")
            if geo_name not in names:
                raise ValueError("entry が指す %r が ZIP 内に無い" % geo_name)
            geojson = json.loads(zf.read(geo_name).decode("utf-8"))
            for feature in geojson.get("features", []):
                decoded = decode_feature(feature.get("properties") or {})
                if decoded is None:
                    continue
                name, mime, schema, data = decoded
                path = os.path.join(output_dir, name)
                with open(path, "wb") as fp:
                    fp.write(data)
                results.append(Extracted(path, mime, schema, len(data)))
    return results
