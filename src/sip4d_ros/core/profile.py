#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""タスクごとの差分を宣言する YAML プロファイルの読み込み。

収集器のコードで書き分けるのはトピックの購読とサンプリング判定だけで、
それ以外 (メタデータの素性・列定義・位置の出所・ペイロードの運び方) は
すべてここで宣言する。
"""
import os
import re

import yaml

from .builder import Column

PROFILE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "profiles")

GEOMETRY_SOURCES = ("from_record", "fixed")
PAYLOAD_KINDS = ("embed_base64", "attributes", "icon")
TESTFLGS = ("通常", "訓練", "試験")
TTID_RE = re.compile(
    r"^[0-9a-fA-F]{8}-[0-9a-fA-F]{4}-[0-9a-fA-F]{4}-" r"[0-9a-fA-F]{4}-[0-9a-fA-F]{12}$"
)

REQUIRED = ("title", "code", "ttid", "category", "note", "author", "columns")


class ProfileError(ValueError):
    pass


class Payload(object):
    def __init__(self, doc):
        doc = dict(doc or {})
        self.kind = doc.get("kind", "embed_base64")
        if self.kind not in PAYLOAD_KINDS:
            raise ProfileError(
                "payload.kind は %s のいずれか: %r"
                % ("/".join(PAYLOAD_KINDS), self.kind)
            )
        self.data_schema = doc.get("data_schema", "")
        self.stride = int(doc.get("stride", 2000))
        self.icon_size = int(doc.get("icon_size", 64))
        if self.stride < 1 or self.stride > 4000:
            raise ProfileError("payload.stride は 1〜4000: %r" % self.stride)


class Profile(object):
    """プロファイル 1 枚ぶん。"""

    def __init__(self, doc, name="<inline>"):
        self.name = name
        missing = [k for k in REQUIRED if not doc.get(k)]
        if missing:
            raise ProfileError("%s: 必須キーが無い: %s" % (name, ", ".join(missing)))

        # --- メタデータの素性 (規格 6.7) ---
        self.title = doc["title"]
        self.code = str(doc["code"])
        self.ttid = str(doc["ttid"])
        if not TTID_RE.match(self.ttid):
            raise ProfileError(
                "%s: ttid が 8-4-4-4-12 の 16 進表記でない: %r" % (name, self.ttid)
            )
        self.category = doc["category"]
        self.tags = list(doc.get("tags") or [])
        self.note = doc["note"]
        self.author = dict(doc["author"])
        self.maintainer = dict(doc.get("maintainer") or self.author)
        self.openflg = doc.get("openflg", "一般公開可能")
        self.testflg = doc.get("testflg", "試験")
        if self.testflg not in TESTFLGS:
            raise ProfileError(
                "%s: testflg は %s のいずれか: %r"
                % (name, "/".join(TESTFLGS), self.testflg)
            )
        self.license_id = doc.get("license_id", "cc-zero")
        self.license_note = doc.get("license_note", "")
        self.credit = list(doc.get("credit") or [])
        self.remark = doc.get("remark", "")
        self.lgcode = list(doc.get("lgcode") or []) or None
        self.disaster_name = doc.get("disaster_name", "-")

        # --- ファイル名 (規格 6.2) ---
        self.provider_code = str(doc.get("provider_code", "082"))
        self.train_flag = doc.get("train_flag") or None

        # --- 軸 ---
        self.geometry = doc.get("geometry", "from_record")
        if self.geometry not in GEOMETRY_SOURCES:
            raise ProfileError(
                "%s: geometry は %s のいずれか: %r"
                % (name, "/".join(GEOMETRY_SOURCES), self.geometry)
            )
        self.fixed_point = doc.get("fixed_point")
        if self.geometry == "fixed":
            if not (
                isinstance(self.fixed_point, (list, tuple))
                and len(self.fixed_point) == 2
            ):
                raise ProfileError(
                    "%s: geometry が fixed のとき fixed_point: [経度, 緯度] が必須"
                    % name
                )
            self.fixed_point = [float(self.fixed_point[0]), float(self.fixed_point[1])]
        self.payload = Payload(doc.get("payload"))

        # --- 列定義 (規格 6.5) ---
        self.entry_title = doc.get("entry_title", self.title)
        self.columns_version = str(doc.get("columns_version", "1"))
        self.timestamp_column = doc.get("timestamp_column") or None
        self.columns = [self._column(c, name) for c in doc["columns"]]
        declared = [c.name for c in self.columns]
        if len(declared) != len(set(declared)):
            raise ProfileError("%s: columns に同じ name が複数ある" % name)
        if self.timestamp_column and self.timestamp_column not in declared:
            raise ProfileError(
                "%s: timestamp_column %r が columns に無い"
                % (name, self.timestamp_column)
            )

    @staticmethod
    def _column(doc, profile_name):
        try:
            return Column(
                name=doc["name"],
                jname=doc.get("jname"),
                description=doc.get("description", ""),
                type_=doc.get("type", "String"),
                show=doc.get("show", True),
                connid=doc.get("connid"),
            )
        except (KeyError, ValueError) as exc:
            raise ProfileError("%s: columns の要素が不正: %s" % (profile_name, exc))

    def column_names(self):
        return [c.name for c in self.columns]


def load(name_or_path):
    """プロファイル名かファイルパスから読み込む。"""
    path = name_or_path
    if not os.path.exists(path):
        path = os.path.join(PROFILE_DIR, "%s.yaml" % name_or_path)
    if not os.path.exists(path):
        raise ProfileError(
            "プロファイルが見つからない: %r (探した場所: %s)"
            % (name_or_path, os.path.normpath(PROFILE_DIR))
        )
    with open(path, encoding="utf-8") as fp:
        doc = yaml.safe_load(fp)
    if not isinstance(doc, dict):
        raise ProfileError("%s: トップレベルが YAML のマッピングでない" % path)
    return Profile(doc, name=os.path.basename(path))


def available():
    """同梱プロファイルの名前一覧。"""
    if not os.path.isdir(PROFILE_DIR):
        return []
    return sorted(
        os.path.splitext(f)[0] for f in os.listdir(PROFILE_DIR) if f.endswith(".yaml")
    )
