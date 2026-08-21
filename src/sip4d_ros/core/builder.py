#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SIP4D-ZIP (JSA-S1016:2023) 準拠の ZIP を組み立てるためのビルダ。

規格が要求する以下を自動的に満たす:
  * 6.2 命名規約  [訓練フラグ_]提供元コード_情報種別コード_YYYYMMDDhhmmss_連番
  * 6.4 地理空間データファイル (GeoJSON, 幾何形状型は 1 ファイル 1 種類)
  * 6.5 属性定義ファイル (*_columns.json, num_column と columns の整合)
  * 6.7 メタデータファイル (sip4d_zip_meta.json, version "1.1")
  * 日時はすべて日本標準時の 'YYYY-MM-DDThh:mm:ss'

任意のバイナリ (画像等) を属性に埋め込む処理は payload.py が持つ。
"""
import json
import os
import re
import uuid
import zipfile
from datetime import datetime, timedelta, timezone

JST = timezone(timedelta(hours=9))

# 6.4 e) 属性名は 100 文字以内の英数小文字と '_'
ATTR_NAME_RE = re.compile(r"^[a-z0-9_]{1,100}$")
# 表2 項番8 / 6.7 c) 値の上限
MAX_VALUE_LEN = 4000
GEOM_FAMILY = {
    "Point": "point",
    "MultiPoint": "point",
    "LineString": "line",
    "MultiLineString": "line",
    "Polygon": "polygon",
    "MultiPolygon": "polygon",
}


def jst_now():
    return datetime.now(tz=JST)


def to_jst(value):
    """epoch 秒 / datetime を JST の aware datetime にする。"""
    if isinstance(value, datetime):
        if value.tzinfo is None:
            # naive はローカル時刻ではなく JST とみなす
            return value.replace(tzinfo=JST)
        return value.astimezone(JST)
    return datetime.fromtimestamp(float(value), tz=timezone.utc).astimezone(JST)


def jst_string(value):
    """規格が要求する 'YYYY-MM-DDThh:mm:ss' (日本標準時) を返す。

    秒未満とタイムゾーン表記は規格が認めないので落とす (表2 項番8 / 表5)。
    """
    return to_jst(value).strftime("%Y-%m-%dT%H:%M:%S")


def stamp14(value):
    """ファイル名用の [YYYYMMDDhhmmss] (日本標準時)。"""
    return to_jst(value).strftime("%Y%m%d%H%M%S")


def stable_ttid(namespace_key):
    """同一情報種別・同一災害に対して常に同じ TTID を返す (6.8)。

    別時間の同じ情報は同じ TTID でなければならないので、実行ごとの
    uuid4() は使えない。キーから決定的に導出する。
    """
    return str(
        uuid.uuid5(uuid.NAMESPACE_URL, "urn:sip4d-ros:ttid:" + str(namespace_key))
    )


class Column(object):
    """属性定義ファイルの 1 カラム (表3)。"""

    def __init__(
        self,
        name,
        jname,
        description="",
        type_="String",
        show=True,
        connid=None,
        **extra
    ):
        if not ATTR_NAME_RE.match(name):
            raise ValueError("属性名 %r は 100 文字以内の英数小文字と '_' のみ" % name)
        if not jname:
            raise ValueError(
                "属性名が英語表記の場合 jname は必須 (表3 項番6): %r" % name
            )
        self.name = name
        self.jname = jname
        self.description = description
        self.type = type_
        self.show = show
        self.connid = connid
        self.extra = extra

    def to_dict(self):
        out = {"name": self.name, "jname": self.jname, "show": bool(self.show)}
        if self.connid:
            out["connid"] = self.connid
        if self.description:
            out["description"] = self.description
        if self.type:
            out["type"] = self.type
        out.update(self.extra)
        return out


class Layer(object):
    """1 つの地理空間データファイル = メタデータの 1 エントリ。"""

    def __init__(self, title, columns, features=None, updated=None, style=None):
        self.title = title
        self.columns = list(columns)
        self.features = list(features or [])
        self.updated = updated
        self.style = style

    def add_point(self, lon, lat, properties):
        self.features.append(
            {
                "type": "Feature",
                "geometry": {"type": "Point", "coordinates": [float(lon), float(lat)]},
                "properties": properties,
            }
        )

    def add_feature(self, geometry_type, coordinates, properties):
        self.features.append(
            {
                "type": "Feature",
                "geometry": {"type": geometry_type, "coordinates": coordinates},
                "properties": properties,
            }
        )

    # -- 検査 -------------------------------------------------------------

    def geometry_family(self):
        families = set()
        for feat in self.features:
            gtype = feat["geometry"]["type"]
            if gtype not in GEOM_FAMILY:
                raise ValueError("幾何形状型が不正: %r" % gtype)
            families.add(GEOM_FAMILY[gtype])
        if len(families) > 1:
            raise ValueError(
                "1 つの GeoJSON に複数の幾何形状型を含めてはならない "
                "(6.4 d)): %s" % sorted(families)
            )
        return families.pop() if families else None

    def normalize(self):
        """全地物の属性キーを columns に揃える (欠けは空文字で補う)。

        空文字列は表2 項番8 が明示的に認めている。
        """
        names = [col.name for col in self.columns]
        known = set(names)
        for index, feat in enumerate(self.features):
            props = feat.setdefault("properties", {})
            unknown = sorted(set(props) - known)
            if unknown:
                raise ValueError(
                    "features[%d] に属性定義に無い属性がある: %s"
                    % (index, ", ".join(unknown))
                )
            for name in names:
                if name not in props:
                    props[name] = ""
                value = props[name]
                if isinstance(value, str) and len(value) > MAX_VALUE_LEN:
                    raise ValueError(
                        "features[%d].%s が %d 文字。上限 %d 文字"
                        % (index, name, len(value), MAX_VALUE_LEN)
                    )
                if isinstance(value, (dict, list)):
                    raise ValueError(
                        "features[%d].%s が %s。属性値はスカラのみ"
                        % (index, name, type(value).__name__)
                    )
            feat["properties"] = {name: props[name] for name in names}
        self.geometry_family()

    def geojson(self):
        return {"type": "FeatureCollection", "features": self.features}

    def columns_json(self, code, version="1"):
        return {
            "version": version,
            "code": code,
            "num_column": len(self.columns),
            "columns": [col.to_dict() for col in self.columns],
        }


class Sip4dZipBuilder(object):
    """SIP4D-ZIP を組み立てる。

    provider_code / code / train_flag からファイル名を、
    それ以外の引数からメタデータを構成する。
    """

    def __init__(
        self,
        title,
        note,
        provider_code="082",
        code="99-999-99",
        category="その他",
        tags=None,
        ttid=None,
        train_flag=None,
        author_name="sip4d_ros",
        author_email="",
        maintainer_name=None,
        maintainer_email=None,
        disaster_name="-",
        disaster_id=None,
        disaster_report=None,
        openflg="一般公開可能",
        testflg="試験",
        license_id="cc-zero",
        license_note="",
        credit=None,
        remark="",
        lgcode=None,
        columns_version="1",
        updated=None,
        information_date=None,
    ):
        if testflg not in ("通常", "訓練", "試験"):
            raise ValueError("testflg は 通常/訓練/試験 のいずれか (表5 項番23)")
        if train_flag is not None and not re.match(r"^[a-z0-9]+$", train_flag):
            raise ValueError("[訓練フラグ] は英数小文字のみ (6.2)")
        if not note or not str(note).strip():
            raise ValueError(
                "note は必須要素。目的・収集方法・更新頻度等を記述する " "(表5 項番29)"
            )
        self.title = title
        self.note = note
        self.provider_code = provider_code
        self.code = code
        self.category = category
        self.tags = list(tags or [])
        self.train_flag = train_flag
        self.columns_version = columns_version
        # TTID は情報種別・災害が同じなら実行をまたいで同一でなければならない (6.8)
        self.ttid = ttid or stable_ttid(
            "%s/%s/%s" % (provider_code, code, disaster_name)
        )
        self.author = {"name": author_name, "e-mail": author_email}
        self.maintainer = {
            "name": maintainer_name or author_name,
            "e-mail": maintainer_email or author_email,
        }
        if not self.maintainer["e-mail"]:
            raise ValueError("maintainer.e-mail は必須 (表5 項番16)")
        self.disaster = {"name": disaster_name}
        if disaster_id:
            self.disaster["id"] = disaster_id
        if disaster_report is not None:
            self.disaster["report"] = int(disaster_report)
        self.openflg = openflg
        self.testflg = testflg
        self.license_id = license_id
        self.license_note = license_note
        self.credit = list(credit or [])
        self.remark = remark
        self.lgcode = list(lgcode) if lgcode else None
        self.updated = updated
        self.information_date = information_date
        self.layers = []
        # 6.2 ④ アイコンファイル。凡例ファイルから参照される PNG のみ置ける。
        self.assets = {}

    # -- レイヤ -----------------------------------------------------------

    def add_layer(self, layer):
        self.layers.append(layer)
        return layer

    def new_layer(self, title, columns, updated=None, style=None):
        return self.add_layer(Layer(title, columns, updated=updated, style=style))

    def add_icon(self, name, data):
        """アイコンファイル (6.2 ④) を追加する。

        規格が ZIP 内に置くことを認める画像はこれだけで、PNG 形式かつ
        凡例ファイル (*_style.json) の icon に書いた名前と一致させること。
        """
        if not name.lower().endswith(".png"):
            raise ValueError("アイコンファイルは PNG 形式 (6.6 d)): %r" % name)
        if "/" in name:
            raise ValueError("アイコンファイルは ZIP 直下に置くこと: %r" % name)
        self.assets[name] = data
        return name

    # -- ファイル名 (6.2) --------------------------------------------------

    def stem(self, stamp, seq):
        parts = []
        if self.train_flag:
            parts.append(self.train_flag)
        parts += [self.provider_code, self.code, stamp, str(seq)]
        return "_".join(parts)

    # -- メタデータ (6.7) --------------------------------------------------

    def metadata(self, stamp_dt, entries):
        meta = {
            "version": "1.1",  # 表5 項番1: "1.1" 固定
            "title": self.title,
            "ttid": self.ttid,
            "code": self.code,
            "category": self.category,
            "tags": self.tags or [self.title],
            "format": "SIP4D-ZIP",
            "payload_type": "VECTOR",
            "updated": jst_string(stamp_dt),
            "information_date": jst_string(self.information_date or stamp_dt),
            "author": self.author,
            "maintainer": self.maintainer,
            "disaster": self.disaster,
            "openflg": self.openflg,
            "testflg": self.testflg,
            "character": "UTF-8",
            "remark": self.remark,
            "license_id": self.license_id,
            "license_note": self.license_note,
            "credit": self.credit,
            "note": self.note,
            "entry_num": len(entries),
            "entry": entries,
        }
        if self.lgcode:
            meta["lgcode"] = self.lgcode
        for key, value in meta.items():
            if isinstance(value, str) and len(value) > MAX_VALUE_LEN:
                raise ValueError(
                    "メタデータ %s が %d 文字。上限 %d 文字 (6.7 c))"
                    % (key, len(value), MAX_VALUE_LEN)
                )
        return meta

    # -- 出力 -------------------------------------------------------------

    def build(self, output_path):
        if not self.layers:
            raise ValueError("地理空間データファイルが 1 つも無い (6.5 a) 必須)")
        stamp_dt = to_jst(self.updated or jst_now())
        stamp = stamp14(stamp_dt)

        payloads = {}
        entries = []
        for index, layer in enumerate(self.layers, start=1):
            layer.normalize()
            stem = self.stem(stamp, index)
            geo_name = stem + ".geojson"
            payloads[geo_name] = layer.geojson()
            payloads[stem + "_columns.json"] = layer.columns_json(
                self.code, self.columns_version
            )
            if layer.style:
                payloads[stem + "_style.json"] = layer.style
            entries.append(
                {
                    "type": "GeoJSON",
                    "title": layer.title,
                    "file": geo_name,
                    "updated": jst_string(layer.updated or stamp_dt),
                }
            )

        payloads["sip4d_zip_meta.json"] = self.metadata(stamp_dt, entries)

        referenced = set()
        for name, doc in payloads.items():
            if name.endswith("_style.json"):
                for cls in doc.get("classes", []):
                    if cls.get("icon"):
                        referenced.add(cls["icon"])
        missing = referenced - set(self.assets)
        if missing:
            raise ValueError(
                "凡例が参照するアイコンが登録されていない: %s"
                % ", ".join(sorted(missing))
            )
        unused = set(self.assets) - referenced
        if unused:
            raise ValueError(
                "凡例から参照されないアイコンは ZIP に入れられない "
                "(6.2 ④): %s" % ", ".join(sorted(unused))
            )

        directory = os.path.dirname(os.path.abspath(output_path))
        if directory:
            os.makedirs(directory, exist_ok=True)
        with zipfile.ZipFile(output_path, "w", zipfile.ZIP_DEFLATED) as zf:
            for name, doc in payloads.items():
                text = json.dumps(doc, ensure_ascii=False, indent=2)
                # BOM なし UTF-8 (表5 項番24)
                zf.writestr(name, text.encode("utf-8"))
            for name, data in self.assets.items():
                zf.writestr(name, data)
        return output_path

    def default_zip_name(self, stamp_dt=None):
        stamp = stamp14(stamp_dt or self.updated or jst_now())
        return self.stem(stamp, 1) + ".zip"
