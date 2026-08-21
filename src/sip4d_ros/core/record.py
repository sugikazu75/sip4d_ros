#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""収集器と pack の間でやりとりする 1 件ぶんのデータ。

収集器はトピックの形を知っているが SIP4D-ZIP の規約を知らず、pack はその逆。
両者が合意する契約はこのクラスの 4 つのキーだけにしてある。
"""


class Record(object):
    """capture に 1 行として書き出される観測。

    t      絶対時刻 (epoch 秒)。JST 文字列への変換は pack の責務。
    lat    緯度。測位できなかった場合は None。
    lon    経度。同上。
    attrs  スカラ属性。そのまま地物の properties になる。
    files  capture ディレクトリからの相対パス。base64 で埋め込む実体。
    """

    __slots__ = ("t", "lat", "lon", "attrs", "files")

    def __init__(self, t, lat=None, lon=None, attrs=None, files=None):
        self.t = float(t)
        self.lat = None if lat is None else float(lat)
        self.lon = None if lon is None else float(lon)
        self.attrs = dict(attrs or {})
        self.files = list(files or [])

    def has_position(self):
        return self.lat is not None and self.lon is not None

    def to_dict(self):
        out = {"t": self.t}
        if self.has_position():
            out["lat"] = self.lat
            out["lon"] = self.lon
        if self.attrs:
            out["attrs"] = self.attrs
        if self.files:
            out["files"] = self.files
        return out

    @classmethod
    def from_dict(cls, doc):
        if "t" not in doc:
            raise ValueError("レコードに必須キー 't' が無い: %r" % (doc,))
        return cls(
            t=doc["t"],
            lat=doc.get("lat"),
            lon=doc.get("lon"),
            attrs=doc.get("attrs"),
            files=doc.get("files"),
        )

    def __repr__(self):
        return "Record(t=%r, lat=%r, lon=%r, attrs=%r, files=%r)" % (
            self.t,
            self.lat,
            self.lon,
            self.attrs,
            self.files,
        )
